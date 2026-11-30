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
  /// 是否用 motion-only BA 精化 PnP 结果（关掉只剩 PnP，用于对拍）。
  bool refineWithBa = true;
};

/// 一条被投影匹配上的对应：世界点 + 当前帧特征索引 + 当前帧像素。
struct TrackedCorrespondence {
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
};

/// 跟踪成功后的产物。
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
  /// 是否成功执行了 motion-only BA。false 表示关闭或 BA 失败后回退到 PnP。
  bool refined = false;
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
  /// 投影 + 匹配阶段的结果。
  struct MatchingResult {
    std::vector<TrackedCorrespondence> correspondences;
    std::size_t candidateCount = 0;
    std::size_t referenceVisibleCount = 0;
    std::size_t skippedProjection = 0;
    std::size_t skippedMatch = 0;
    std::size_t rejectedByRatio = 0;
    std::size_t droppedConflict = 0;
    std::size_t rejectedByDepth = 0;
  };
  /**
   * @brief 把候选地图点投影到当前帧，并在投影邻域内做描述子匹配。
   *
   * 候选点由 `tracking/local_map.h` 给出（参考帧 + 共视邻居，去重）。
   * PnP 求解本身在 `tracking/pnp_solver.h` 里，与这里分开：一个是「谁和谁配对」，
   * 一个是「给定配对解位姿」，分开后两边的失败原因不会互相掩盖。
   *
   * @param input 当前帧输入。
   * @param reference 参考关键帧。
   * @param camera 相机模型。
   */
  [[nodiscard]] MatchingResult collectCorrespondences(const TrackInput& input,
                                                      const map::KeyFrame& reference,
                                                      const camera::Camera& camera,
                                                      const utils::Mat4& initialPose) const;

  TrackerConfig mConfig;
  std::shared_ptr<const optimization::Optimizer> mOptimizer;
};

}  // namespace sfc_slam::tracking
