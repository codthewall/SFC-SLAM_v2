#pragma once

/**
 * @file tracker.h
 * @brief 帧间跟踪：恒速模型给初值 → 投影匹配 → PnP RANSAC → motion-only BA。
 *
 * 本模块只做「给定参考关键帧与当前帧，求当前帧位姿」。关键帧插入判定（P6.3）
 * 与丢失状态机（P6.4）都在上层，所以这里不碰 Map 的结构，只在成功时把
 * 跟踪结果交回去。这么切的理由：跟踪失败是每帧都可能发生的正常分支，
 * 让它去改地图结构，一旦中途失败就会留下半成品（P6.1 的同一教训）。
 *
 * 两段式求解的理由（照 ORB-SLAM3）：
 * 1. `solvePnPRansac` 只用少量点就能出解，但对初值敏感、离群点只靠阈值挡；
 * 2. motion-only BA 用全部内点做一次最小二乘，把 PnP 的离散内点判定误差摊平。
 * 只做 PnP 会在角点稀疏区产生几像素的系统偏差；只做 BA 则无法从零点起步。
 *
 * 坐标系约定（全项目统一）：
 * - 位姿是 `T_world_camera`，米、弧度。
 * - 匹配用的像素是**原始图像坐标**（未去畸变），去畸变交给 Camera::unproject。
 * - 地图点位置是世界坐标。
 */

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "features/feature_extractor.h"
#include "features/line_extractor.h"
#include "features/world_line.h"
#include "map/key_frame.h"
#include "map/map_point.h"
#include "optimization/optimizer.h"
#include "utils/se3.h"

namespace cv {
class Mat;
}

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::map {
class Map;
}

namespace sfc_slam::tracking {

/**
 * @brief 跟踪失败的原因分类。
 *
 * 刻意把「点不够」与「内点不够」分开：前者是地图/视野问题（该插关键帧或转场），
 * 后者是匹配质量问题（该调阈值或怀疑运动过快）。混成一个码，日志里就只剩
 * 「跟踪失败」四个字，排查时无法区分该改哪里。
 */
enum class TrackingErrorCode {
  kInvalidInput,        ///< 输入自相矛盾（位姿非刚体、特征与描述子不匹配）
  kNoReferenceFrame,    ///< 参考关键帧为空或没有任何可投影的地图点
  kTooFewProjected,     ///< 投影落在图内且匹配成功的对应太少
  kPnpFailure,          ///< PnP RANSAC 无法求出解
  kTooFewInliers,       ///< 内点数低于 minInliers
  kOptimizationFailure  ///< motion-only BA 失败（保留 PnP 解，仅记 refined=false）
};

/// 跟踪失败时返回的错误（带原因，不抛异常；R-020）。
struct TrackingError {
  TrackingErrorCode code = TrackingErrorCode::kInvalidInput;
  std::string message;

  /// 拼成一句可读的错误文本。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 跟踪参数。
 *
 * 默认值与 config/tum_rgbd.yaml 的 Tracking 段一致，避免「代码默认值与
 * 配置默认值不同」这种只有跑真实数据才暴露的偏差。
 */
struct TrackerConfig {
  /// PnP RANSAC 重投影误差上限（像素）。
  double pnpReprojectionError = 4.0;
  /// PnP RANSAC 最大迭代次数。
  int pnpIterations = 200;
  /// PnP RANSAC 置信度。
  double pnpConfidence = 0.99;
  /// 判定跟踪成功所需的最少内点数。
  int minInliers = 30;
  /**
   * 投影匹配的搜索半径（像素）：以投影位置为中心，在该半径内找当前帧特征。
   *
   * 恒速模型预测准确时 20 像素足够；给太大则近邻搜索会跨过重复纹理，
   * 给太小则快速运动下直接匹配不到。
   */
  double searchRadiusPixels = 20.0;
  /// 投影匹配允许的最大描述子 Hamming 距离；0 表示不设上限。
  int maxHammingDistance = 64;
  /**
   * 投影匹配的 Lowe 比值检验阈值（最近邻 / 次近邻 的上限）；0 表示关闭。
   *
   * 重复纹理（桌沿、键盘、纸面文字）里两个候选的描述子距离常常只差几位，
   * 只取最近邻等于抛硬币；这类错配的重投影误差往往仍在 4 像素以内，PnP 的
   * RANSAC 筛不掉，会以内点身份把位姿拉偏。0.75 是 Lowe 的常用取值。
   */
  double matchRatioTest = 0.75;
  /**
   * @brief 分配阶段的「历史 tie-break」带宽，单位是描述子 Hamming 距离；0 表示关闭。
   *
   * 阶段二目前按距离升序贪心占用特征。两个候选只差几位时（重复纹理里极常见），
   * 谁先谁后由浮点排序的稳定性决定，而排序的稳定性只保证「距离相同」的情形——
   * 差 1 位就是另一个顺序。于是同一个特征在相邻帧可能一会儿配给点 A、一会儿配给
   * 点 B，位姿跟着抖，关键帧判定的输入也跟着抖。
   *
   * 打开后：距离相差不超过本值的候选被视为一组，组内**优先上一帧也配到的那个点**
   * （`TrackInput::previousMatchedPointIds`），组内其余仍按距离升序。这是一条
   * 「时间一致性」约束，不改任何单帧几何判据，只把歧义的裁决从「浮点顺序」换成
   * 「上一帧的选择」。
   *
   * 默认 0 = 关闭：分配顺序与不启用时逐位相同（R-034）。
   *
   * ## 实测（fr2_desk 全量，2026-12-02，交接 §26）
   * 三臂各 3 点邻域（depthScaleCorrection 0.9620/0.9625/0.9630，串行单次）：
   * 关闭 40.858 ± 7.777 mm；margin 2 → 43.662 ± 9.259；margin 8 → 55.735 ± 11.854。
   * 带宽越大越差，且分叉点落在**首个自适应关键帧**（KF2 早插一帧），不是毫米级的点
   * 位置偏移。所以这个参数在本项目上只作为实验开关保留，不要写进配置默认值。
   */
  std::uint32_t matchTieBreakMargin = 0;
  /**
   * @brief 参与匹配的地图点至少要有的观测条数（默认 1 = 不过滤）。
   *
   * 55.9% 的地图点只有一条观测：它们的位置在建点时刻就冻结，深度噪声一条都平不掉，
   * 却和多次观测的点一样进 PnP。抬高这个门槛就是「只拿多视核验过的点解位姿」。
   * 代价是候选数下降（点数少的帧可能掉到内点门限以下），所以要按序列实测。
   */
  int minPointObservationsForTracking = 1;
  /**
   * 金字塔两阶段匹配开关（默认关闭）。
   *
   * 关掉时行为与单层搜索完全一致：只在 `searchRadiusPixels` 半径内、不分层找。
   * 打开时，细匹配半径内没有候选的地图点会再在「`coarseSearchRadiusScale` 倍半径
   * + 只在 `coarseMinLevel` 层及以上」的范围里找一次。
   *
   * 为什么默认关：计划 P1-2 的假设在本项目唯一可评测的序列上是**反证**的——
   * fr1_desk2 全量 633 帧对照，单层 ATE 0.062528，粗匹配兜底 0.085540
   * （RPE 旋转 0.592→0.836），改「按距离择优」是 0.077853。高层特征的像素坐标
   * 由该层放大回来，位置精度差，补进来的对应会以「像但投不准」的形态进 PnP 与
   * 后续 BA，代价超过它补回的那点匹配数，wall 还从 38 s 涨到 51 s。
   * 保留开关是因为 fast motion 更强的序列（fr2/fr3）上结论可能不同，但必须先有
   * 数据集再谈默认值。
   */
  bool pyramidMatchEnabled = false;
  /// 粗匹配半径相对 `searchRadiusPixels` 的倍数。
  double coarseSearchRadiusScale = 2.0;
  /// 粗匹配只在这个金字塔层号及以上的特征里找候选（0 表示不筛层）。
  int coarseMinLevel = 2;
  /**
   * 深度一致性门：用当前帧实测深度否决「投影对、深度错」的对应（RGB-D 专有）。
   *
   * 2D 重投影只约束两个自由度，错配可以既像又投得准；实测深度是第三个自由度，
   * 能把它挡下来。关掉这条门（false）时行为与纯 RGB 跟踪一致。
   */
  bool depthGateEnabled = true;
  /// 深度门的绝对容差（米），吸收位姿初值误差。
  double depthGateAbsoluteMeters = 0.03;
  /// 深度门的相对容差（相对预测深度的比例），吸收深度噪声随距离增长。
  double depthGateRelative = 0.03;
  /// 取实测深度时的邻域半径（像素）。
  int depthGateRadiusPixels = 1;
  /**
   * @brief 参与解算的地图点最深深度（米，相机系）；0 表示不限。
   *
   * 前端残差诊断（GT 位姿下）：深度 ≥6 m 的观测只占 2.9%，却贡献 21.3% 的残差能量，
   * RMS 5.288 px、超 4 px 占 66.8%（1–2 m 的观测 RMS 1.797 px）。远离视锥的深度噪声
   * 大且常带跳变，它们是「投得准、位置错」的那一类，重投影筛不掉。
   */
  double maxMatchingDepthMeters = 0.0;
  /// 是否用 motion-only BA 精化 PnP 结果（关掉只剩 PnP，用于对拍）。
  bool refineWithBa = true;
  /**
   * @brief 是否给 motion-only BA 加「预测位姿」软先验（常速模型）。
   *
   * 实测依据（fr1_desk2 633 帧）：真值步长 < 3 mm 的静止帧里，无先验时系统报
   * 12.2 mm 位移，逐帧增量误差 RMS 12.8 mm、58% 能量在高频段。加先验后抖动
   * 明显下降而 ATE 不变差（先验只压高频，不动低频漂移）。
   * 只有调用方确认初值来自恒速预测（TrackInput::initialPoseIsPrediction）时才生效：
   * 初值来自「上一帧位姿 / 参考帧位姿」兜底时不是预测，拴上去只会拖慢跟随。
   */
  bool motionPriorEnabled = false;
  /// 先验的平移 1σ（米）。
  double motionPriorTranslationSigmaMeters = 0.03;
  /// 先验的旋转 1σ（度）。
  double motionPriorRotationSigmaDeg = 1.0;
  /**
   * @brief 是否在 motion-only BA 之后再用线段方向做一次位姿精化（LINE-1，默认关闭）。
   *
   * 为什么单独一条通道：点法在弱纹理面（白墙、桌面）上没有约束，而线段方向
   * 不受端点深度影响——端点深度错 5% 只让线缩短、方向不变——所以线方向残差
   * 本质是**纯旋转约束**，正好补在点法退化处。T1 分桶实测 `obs=1` 的点占
   * 残差能量 45.8%、RMS 8.32 px，那些点大多长在这种面上。
   *
   * 为什么默认关（R-034）：这是一条新增通道，必须先有本序列的 A/B 数字才谈默认值。
   * 前置条件由调用方保证——`TrackInput::referenceLines` 与 `currentSegments` 同时
   * 非空，且参考帧确实有世界系线段。
   */
  bool lineRefinementEnabled = false;
  /// 线精化后必须至少还有这么多条线参与，否则放弃精化（少于 4 条时 6 自由度无约束力）。
  std::size_t lineRefinementMinLines = 4;
  /// 线方向残差的 Huber 阈值（像素）。与 `pnpReprojectionError` 同量级取 3.0。
  double lineHuberDeltaPixels = 3.0;
  /**
   * @brief 线约束相对点约束的整体权重缩放（默认 0.25）。
   *
   * 为什么要缩放：线端点来自参考帧深度反投影，深度通道整体偏 3.8% 时 2 m 处
   * 端点偏 7.6 cm。实测不缩放（权重 1.0）时点法内点仍掉 8.3 个/帧、ATE 从
   * 32.46 恶化到 41.48 mm；线约束的信噪比确实低于点约束，就得在权重里承认。
   */
  double lineWeightScale = 0.25;
  /// 线精化最多迭代次数。
  int lineRefinementIterations = 10;
};

/// 一条被投影匹配上的对应：世界点 + 当前帧特征索引 + 当前帧像素。
struct TrackedCorrespondence {
  /// 该对应使用的**地图点编号**（`map::MapPoint::id()`，全局唯一）。
  ///
  /// 只用来跨帧认「上一帧也配到了同一个点」，不参与几何计算：`pointWorld` 是
  /// 当前位置的快照，地图点被优化后两者会不一致。
  std::uint64_t pointId = 0;
  Eigen::Vector3d pointWorld = Eigen::Vector3d::Zero();
  std::size_t featureIndex = 0;
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  /// 该特征在当前帧的实测深度（米）；<= 0 表示没有深度，不产生深度残差。
  double measuredDepthMeters = 0.0;
};

/**
 * @brief 跟踪的一次输入。
 *
 * 打包成结构体以满足 R-014（单函数参数不超过 5 个）。
 */
struct TrackInput {
  /// 当前帧时间戳，单位秒。
  double timestamp = 0.0;
  /// 当前帧特征（像素已填，bearing 不参与本步）。
  features::Features features;
  /// 位姿初值，通常来自 MotionModel::predict 或参考帧位姿。
  utils::Mat4 initialPose = utils::identityTransform();
  /**
   * @brief initialPose 是否真的是「恒速预测」，而不是兜底值。
   *
   * 只有为真时才会把 initialPose 当作 motion-only BA 的软先验（TrackerConfig::
   * motionPriorEnabled）。兜底值（上一帧位姿、参考帧位姿）在相机真的移动时是错的，
   * 拴上去会把位姿拖住。
   */
  bool initialPoseIsPrediction = false;
  /// 参考关键帧：它有位姿、特征与它观测到的地图点。
  const map::KeyFrame* reference = nullptr;
  /// 成像相机模型。
  const camera::Camera* camera = nullptr;
  /**
   * 局部地图来源。为空时只投影参考关键帧自己观测的点（单帧参考跟踪）。
   *
   * 必须给：单帧参考跟踪会让可用地图点随关键帧切换断崖式缩水——参考帧换成新
   * 关键帧后，只有它自己匹配成功的点还能用（实测 946 → 253 → 174 → 73），
   * 内点数随之单调下跌直到 LOST。接上局部地图后，参考帧的共视邻居仍在投影。
   */
  const map::Map* map = nullptr;
  /// 局部地图最多纳入多少个共视关键帧（含参考帧）；0 表示不扩到邻居。
  std::size_t localMapKeyFrames = 10;
  /**
   * 当前帧的米制深度图（CV_32FC1，0 表示无效）；为空指针时不启用深度一致门。
   *
   * 只借用不持有：帧由上层（System）持有，跟踪器是无状态纯函数。
   */
  const cv::Mat* depthMeters = nullptr;
  /**
   * @brief 参考关键帧的世界系线段（借用，可为空）。
   *
   * 为空或 `currentSegments` 为空时线通道整条跳过，行为与没有这条通道时逐位相同。
   */
  const std::vector<features::WorldLine>* referenceLines = nullptr;
  /**
   * @brief 当前帧提取到的图像线段（借用，可为空）。
   *
   * 与 `referenceLines` 配对使用：前者是世界系三维线段，后者是当前帧的二维线段，
   * 由 `matchLines` 按投影距离与方向配对后转成方向残差。
   */
  const std::vector<features::LineSegment>* currentSegments = nullptr;
  /**
   * @brief 上一帧成功配到的地图点编号（升序，借用；可为空指针）。
   *
   * 只给 `TrackerConfig::matchTieBreakMargin` 用：两条候选的描述子距离只差几位时，
   * 优先选「上一帧也配到的那个点」。历史由调用方保存——跟踪器本身无内部可变状态
   * （见 Tracker 类注释），跨帧记忆只能存在会话层。
   *
   * 空指针或空向量等价于「没有历史」，此时分配顺序与不启用 tie-break 逐位相同。
   * 必须升序：内部用 `std::binary_search` 查询，序乱了不会报错，只会静默查不到。
   */
  const std::vector<std::uint64_t>* previousMatchedPointIds = nullptr;
};

/// 跟踪成功后的产物。
/**
 * @brief 单帧跟踪内部三个子段的墙钟耗时（毫秒），由跟踪器自己测。
 *
 * ## 为什么由跟踪器产出
 * 上层只能测到「`Tracker::track` 整体花了多少」，量出 25 ms 之后仍然不知道该动
 * 匹配、求解还是精化：三者的优化手段完全不同（匹配靠索引与并行，求解靠降
 * RANSAC 迭代数，精化靠降观测数）。把计时放在这里，是因为只有这一层知道段边界。
 *
 * ## 口径
 * - `matchMillis` 覆盖 `collectCorrespondences` 里除地图收集外的部分：投影、半径
 *   匹配、比值检验、深度门、冲突丢弃。
 * - `solveMillis` 覆盖 `solvePnpPose` 与「用最终位姿重算内点」两步。
 * - `refineMillis` 覆盖 motion-only BA 与线精化；两条都未跑时为 0。
 * - 三段不含 `TrackResult` 里几张大向量（`correspondences` / `inlierMask`）的
 *   move 与上层拷贝，那部分由 `System` 的 `trackMillis` 兜住。
 *
 * 三个字段都是**诊断量**：它们不进任何验收判据（R-035），也不会影响位姿。
 */
struct TrackBreakdown {
  double mapMillis = 0.0;     ///< 局部地图收集（`collectCandidateMapPoints`）
  double matchMillis = 0.0;   ///< 投影匹配阶段（除地图收集外的部分）
  double solveMillis = 0.0;   ///< PnP 求解 + 重算内点
  double refineMillis = 0.0;  ///< motion-only BA 与线精化

  /// 四段之和（不含结果的 move/拷贝开销）。
  [[nodiscard]] double totalMillis() const noexcept {
    return mapMillis + matchMillis + solveMillis + refineMillis;
  }
};

struct TrackResult {
  /// 精化后的位姿，`T_world_camera`。
  utils::Mat4 pose = utils::identityTransform();
  /// 最终内点数（用最终位姿重算重投影，仍低于阈值的对应数）。
  std::size_t inlierCount = 0;
  /// 参与求解的对应总数（投影匹配之后的规模）。
  std::size_t correspondenceCount = 0;
  /**
   * 本次跟踪收集到的候选地图点总数（局部地图去重后的规模）。
   *
   * 关键帧判定要的「参考帧可见点数」= candidateCount - skippedProjection：分母
   * 必须是**这一帧真正能用的**点数，而不是参考关键帧建图时累计的观测总数
   * （desk2 上后者约 946，前者约 200–400，用总量做分母会让比例恒在 0.1–0.4，
   * 任何「跟踪变弱」的阈值都永远触发不了）。
   */
  std::size_t candidateCount = 0;
  /**
   * @brief 本帧**可见的参考关键帧地图点数**（投影落在图内且该帧有对应特征）。
   *
   * 关键帧判定要的分母就是它。为什么不能直接用 `candidateCount`：候选点来自
   * 「参考帧 + 共视邻居」的局部地图，规模随邻居数量浮动（desk2 上 700–1500），
   * 而内点数只统计当前参考帧视野里的成功对应（100–300）。用局部地图规模做分母，
   * 比例恒在 0.1–0.3，`maxTrackedRatio=0.9` 每次都判「变弱」，插帧节奏退化成
   * 只看 `maxFramesBetweenKeyFrames`——实测 KF 从 115 涨到 314。
   *
   * 也不能用 `reference->observationCount()`：那是参考帧建图时累计的观测总数
   * （约 946），与本帧看不看得见无关，正是上一版的病灶。
   */
  std::size_t referenceVisibleCount = 0;
  /// 投影阶段被跳过的地图点数（出图 / 在相机后方 / 参考帧无该特征）。
  std::size_t skippedProjection = 0;
  /// 匹配阶段被丢弃的地图点数（半径内无特征 / 距离超限）。
  std::size_t skippedMatch = 0;
  /// 被比值检验丢弃的地图点数（最近邻不够明显优于次近邻）。
  std::size_t rejectedByRatio = 0;
  /// 按距离统一分配时被丢弃的地图点数（该特征已被更近的那个地图点占用）。
  std::size_t droppedConflict = 0;
  /// 被深度一致性门丢弃的地图点数（实测深度与预测深度不符）。
  std::size_t rejectedByDepth = 0;
  /// 被观测数门槛挡掉的候选地图点数（`minPointObservationsForTracking > 1` 时才非零）。
  std::size_t skippedFewObservations = 0;
  /// 被最大深度门挡掉的候选地图点数（`maxMatchingDepthMeters > 0` 时才非零）。
  std::size_t skippedFarPoints = 0;
  /// 是否成功执行了 motion-only BA。false 表示关闭或 BA 失败后回退到 PnP。
  bool refined = false;
  /// 线通道参与精化的线段对数；0 表示线通道未启用或一条也没配上。
  std::size_t lineMatches = 0;
  /// 线通道里投影阶段被跳过的参考线段数（出图 / 在相机后方）。
  std::size_t lineSkippedProjection = 0;
  /// 线通道里被方向门否决的对数。
  std::size_t lineRejectedDirection = 0;
  /// 线通道里被端点距离门否决的对数。
  std::size_t lineRejectedDistance = 0;
  /// 是否真的采纳了线精化的结果（内点数没有下降）。
  bool lineRefined = false;
  /// 线精化的初始代价（线方向残差平方和，像素²）；未跑精化时 0。
  double lineInitialCost = 0.0;
  /// 线精化收敛后的代价；未跑精化时 0。
  double lineFinalCost = 0.0;
  /// 线精化后按同一阈值重算的点法内点数（采纳与否都记，用来判断「差多少」）。
  std::size_t lineRefinedInliers = 0;
  /**
   * 当前帧相对参考关键帧的中位视差（度）。
   *
   * 用全部对应点的「两条视线夹角」做中位数：纯旋转时视线夹角接近 0°，相机真的
   * 平移了才会有视差。视差不足时三角化不出可靠的新点，关键帧插进去只是把同一片
   * 观测再抄一遍——这是 P0-2 的视差闸门输入。
   */
  double medianParallaxDeg = 0.0;
  /// 本帧结果是否来自重定位（而非帧间跟踪）。
  bool relocalized = false;
  /// 重定位认回的关键帧编号；`relocalized` 为假时恒为 0。
  std::uint64_t relocalizedKeyFrameId = 0;
  /**
   * @brief 本帧配到的地图点编号（升序去重），供下一帧的 tie-break 历史使用。
   *
   * 只包含进入求解的那批对应（`correspondences`），不含被深度门 / 比值检验拒绝的
   * 候选。重定位得到的帧不填（整批几何都换了，旧历史不再可比）。
   */
  std::vector<std::uint64_t> matchedPointIds;
  /**
   * @brief 进入求解的那批对应（点 ↔ 特征 ↔ 像素 ↔ 实测深度）。
   *
   * 给「深度回灌」用（`mapping::foldTrackingDepths`）：它要的是「哪个点在该帧哪个
   * 像素、实测深度多少」，`matchedPointIds` 只有编号，拿不到逐条深度。重定位帧也填
   * （认回的对应同样是可信的），但调用方若只想要帧间跟踪的结果，按 `relocalized`
   * 判断即可。
   */
  std::vector<TrackedCorrespondence> correspondences;
  /**
   * @brief 逐条内点标记，与 `correspondences` 同序同长；非 0 表示该对应通过检验。
   *
   * 为什么必须由跟踪器产出、而不是让上层拿位姿自己重算：内点的口径是「用**最终**
   * 位姿重算重投影误差」，而 `solvePnPRansac` 给的 `pnpInliers` 是在候选模型上统计
   * 的另一批点，BA 精化与线精化之后两者差别更大。口径复制到第二个地方，就一定会
   * 在某次改动后不同步，届时屏幕上的红点与 `inlierCount` 对不上，且没有任何报错。
   *
   * 空向量表示「没有逐条标记」：只有 `correspondences` 为空时才会这样（例如重定位
   * 帧，它走描述子匹配，不产出 `correspondences`）。消费方必须按长度判断，不能默认
   * 长度等于对应数。
   */
  std::vector<std::uint8_t> inlierMask;
  /**
   * 本帧三个子段的耗时（诊断量，不影响任何判据）。
   *
   * 只统计走到「产出结果」的帧：提前返回 `TrackingError` 的那几帧不填（它们的
   * 位姿不可用，耗时也就没人会拿去调优），因此三段的均值分母是成功帧数。
   */
  TrackBreakdown timings;
};

using TrackOutcome = std::variant<TrackResult, TrackingError>;

/**
 * @brief 单帧跟踪器。
 *
 * 无内部可变状态：同一实例可反复调用，也可被多线程并发调用（所有方法 const）。
 * 优化后端通过构造注入，因此换一个 LM 实现不需要改本模块（ADR-0004）。
 */
class Tracker {
 public:
  /// 用默认的 g2o 后端构造。
  /// @throws std::invalid_argument 参数越界（阈值为负、minInliers <= 0 等）。
  explicit Tracker(TrackerConfig config = {});

  /// 用指定的优化后端构造（传空等价于不带后端，此时不做位姿精化）。
  /// @throws std::invalid_argument 参数越界。
  Tracker(TrackerConfig config, std::shared_ptr<const optimization::Optimizer> optimizer);

  [[nodiscard]] const TrackerConfig& config() const { return mConfig; }

  /**
   * @brief 求当前帧位姿。
   *
   * 流程：参考帧地图点按位姿初值投影 → 在投影位置附近按描述子匹配当前帧
   * 特征 → `solvePnPRansac` →（可选）motion-only BA → 用最终位姿重算内点。
   *
   * @param input 帧数据、位姿初值与参考关键帧。
   * @return 成功返回位姿与内点统计；失败返回带原因的错误。
   */
  [[nodiscard]] TrackOutcome track(const TrackInput& input) const;

  /**
   * @brief 用显式指定的位姿初值求当前帧位姿。
   *
   * 投影匹配对初值极度敏感：初值差 20 像素，半径内的候选就换了一批，对应数会从
   * 几百掉到个位数。会话层因此需要「换一个初值再试一次」的能力——本重载让它
   * 不必复制整帧特征（`TrackInput` 里的 `features` 是值成员，复制一次就是
   * 上千个关键点加 32 KB 描述子）。
   *
   * @param input 帧数据与参考关键帧；其 `initialPose` 字段被忽略。
   * @param initialPose 本次尝试使用的位姿初值，`T_world_camera`。
   * @return 成功返回位姿与内点统计；失败返回带原因的错误。
   */
  [[nodiscard]] TrackOutcome track(const TrackInput& input,
                                   const utils::Mat4& initialPose) const;

 private:
  TrackerConfig mConfig;
  std::shared_ptr<const optimization::Optimizer> mOptimizer;
};

}  // namespace sfc_slam::tracking
