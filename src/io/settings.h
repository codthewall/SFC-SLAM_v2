#pragma once

/**
 * @file settings.h
 * @brief 从 YAML 读取系统全部配置，并做一次性的字段级校验。
 *
 * 设计取舍：
 * - 用**值对象**而不是 ORB-SLAM3 的 Settings 单例。单例让每个模块都隐式依赖
 *   全局状态，测试无法并行、也无法为不同用例配不同参数；这里把配置当参数往下传。
 * - 用 `SettingsResult = std::variant<Settings, SettingsErrors>` 而不是抛异常：
 *   配置错误是**可枚举的多条**问题，一次报全比逐条修快（R-020 要求返回带原因的
 *   错误，而不是裸 bool）。
 * - 字段一律必填。缺字段即报错，避免换了数据集却悄悄沿用上一份默认值。
 */

#include <string>
#include <variant>
#include <vector>

#include "camera/camera.h"
#include "features/feature_matcher.h"
#include "features/orb_extractor.h"
#include "io/diagnostics_settings.h"

namespace sfc_slam::io {

/**
 * @brief 配置错误分类。
 */
enum class SettingsErrorCode {
  /// 配置文件不存在或无法打开。
  kFileNotFound,
  /// YAML 语法错误。
  kParseError,
  /// 必填字段缺失。
  kMissingField,
  /// 字段类型或取值非法（越界、负焦距等）。
  kInvalidValue,
  /// 枚举型字段取到未支持的值（如相机类型、数据源类型、日志等级）。
  kUnsupportedValue,
};

/**
 * @brief 一条配置错误。
 */
struct SettingsError {
  /// 错误分类。
  SettingsErrorCode code = SettingsErrorCode::kParseError;
  /// 出错字段的点分路径，如 "Camera.fx"；文件级错误为空。
  std::string field;
  /// 人类可读的原因说明，含实际读到的值。
  std::string message;

  /**
   * @brief 拼成一行日志文本，格式：`[字段] 原因`。
   */
  [[nodiscard]] std::string describe() const;
};

/// 一次加载产生的全部错误。
using SettingsErrors = std::vector<SettingsError>;

/**
 * @brief 相机段配置。
 */
struct CameraSettings {
  /// 相机模型类型，首版只支持 `PinholeRGBD`。
  std::string type = "PinholeRGBD";
  /// 内参与畸变系数。
  camera::CameraIntrinsics intrinsics;
  /// 深度原始值到米制的换算系数（TUM 为 5000）。
  double depthScale = 0.0;
  /**
   * @brief 深度通道标定系数，乘在换算后的米制深度上（默认 1.0）。
   *
   * 与 `depthScale` 的语义必须分开：`depthScale` 是数据集规范里的换算常数，
   * 这个系数回答的是「这台相机实测的米制深度与真实米制差多少」。它只在有外部
   * 度量基准（MoCap、标定板）时才有意义，默认 1.0 表示不做二次修正。
   *
   * 依据（交接 §14.20）：fr2_desk 上把系数设成 0.9625（等价于把 depthScale 从
   * 5000 抬到 5195）后 ATE 79.020 → 33.934 mm，且 RPE 同步下降——误差是整体尺度，
   * 不是局部几何。fr1_desk2 的同类扫描（4830/5000/5100/5200 → 102.2/61.7/81.3/
   * 83.8 mm）说明它**不是全局常数**，必须逐序列标定。
   */
  double depthScaleCorrection = 1.0;
  /// 深度有效下限（米）。
  double depthMin = 0.0;
  /// 深度有效上限（米）。
  double depthMax = 0.0;
  /// 相机帧率（Hz），用于离线播放节流。
  double fps = 0.0;
};

/**
 * @brief 跟踪段配置。
 */
struct TrackingSettings {
  /// 恒速运动模型使用的历史帧数。
  int motionModelWindow = 2;
  /// PnP 重投影误差上限（像素）。
  double pnpReprojectionError = 4.0;
  /// PnP RANSAC 最大迭代次数。
  int pnpIterations = 200;
  /// PnP RANSAC 置信度。
  double pnpConfidence = 0.99;
  /// 判定跟踪成功所需的最少内点数。
  int minInliers = 30;
  /// 投影匹配的搜索半径（像素）。
  ///
  /// 恒速模型预测准时 20 像素足够；给太大，近邻搜索会跨过重复纹理选到别的特征，
  /// 给太小，快速运动下直接匹配不到。
  double matchSearchRadius = 20.0;
  /// 投影匹配的 Lowe 比值检验阈值（最近邻 / 次近邻 上限）；0 表示关闭。
  ///
  /// 重复纹理里两个候选的描述子距离常常只差几位，只取最近邻等于抛硬币；这类
  /// 错配的重投影误差往往仍在 4 像素内，RANSAC 筛不掉，会以内点身份把位姿拉偏。
  double matchRatioTest = 0.75;
  /// 分配阶段的历史 tie-break 带宽（Hamming 距离）；0 表示关闭（行为与旧版一致）。
  ///
  /// 两条候选只差几位时，按「上一帧也配到这个地图点」优先占位——把歧义的裁决
  /// 从浮点排序顺序换成时间一致性。见 `TrackerConfig::matchTieBreakMargin`。
  int matchTieBreakMargin = 0;
  /// 参与匹配的地图点至少要有的观测条数；1 = 不过滤（旧行为）。
  ///
  /// 55.9% 的点只有一条观测、位置在建点时刻冻结，深度噪声一条都平不掉，却和多次
  /// 观测的点一样进 PnP。抬高它等于「只拿多视核验过的点解位姿」，代价是候选数下降。
  int minPointObservationsForTracking = 1;
  /// 参与解算的地图点最深深度（米，相机系）；0 表示不限。
  ///
  /// GT 位姿下的前端残差：深度 ≥6 m 的观测占 2.9%、却贡献 21.3% 残差能量（RMS 5.288 px）。
  double maxMatchingDepthMeters = 0.0;
  /// 插入关键帧的最小间隔帧数。
  int minFramesBetweenKeyFrames = 20;
  /// 强制插入关键帧的最大间隔帧数：跟踪再健康，隔这么久也要插一个。
  ///
  /// 少了这一条，跟踪一直顺畅的序列（贴桌面慢移、匀速直线）会永远不插帧，
  /// 参考帧恒为同一张、视差恒为零，一旦滑出它的视野就再也对不上。
  int maxFramesBetweenKeyFrames = 30;
  /// 跟踪同一批地图点的比例低于该值时才插入关键帧。
  double keyFrameMaxTrackedRatio = 0.9;
  /// 内点比例下限。
  double keyFrameMinInlierRatio = 0.25;
  /// 紧急插帧：跟踪点掉到参考帧可见点的这个比例以下时，跳过最小间隔立刻插帧。
  ///
  /// 没有这条通道时，跟踪崩塌只会在 `framesSinceLastKeyFrame < minFrames` 那几帧里
  /// 被记成 kTooSoon，等间隔够了跟踪点早已掉到 minTrackedPoints 以下，判定器连
  /// 「变弱」都不再认为成立，于是十帧内内点归零、整段丢失。
  double keyFrameEmergencyTrackedRatio = 0.25;
  /// 内点的绝对数量下限：位姿可信与否看「有几个内点」，而不是「占对应数的比例」。
  ///
  /// 比例在崩塌时天然很低（例如 29/166 = 0.17），拿比例当闸门等于在最需要插帧时
  /// 否决插帧。原版 ORB-SLAM 用的是 `mnMatchesInliers > 15` 这种绝对下限。
  int keyFrameMinInlierCount = 20;
  /**
   * 插帧所需的最小中位视差（度）。低于它时否决插入，强制上限那条除外。
   *
   * 跟踪变弱只说明「该换参考帧了」，不等于「插进去有用」。相机原地转头时跟踪点
   * 同样会掉，但基线几乎没张开——基线与深度同量级时深度不确定度正比于
   * `z²/(f·b)`，b 趋零则三角化出的点深度发散，插进去只是污染地图。
   *
   * 可选字段：缺失时取默认 2.0，因此旧配置文件不需要同步修改。
   */
  double keyFrameMinParallaxDeg = 2.0;
  /**
   * 视差闸门的滞回带宽（度，可选字段，缺省 0 = 关闭）。
   *
   * 2026-12-02 实测（交接文档 §21）：fr2_desk 的 ATE 对浮点扰动是确定性混沌，
   * `depthScaleCorrection` 只改 ±0.05% 就能让 ATE 从 32.46 mm 跳到 52.73 mm，
   * 13 个相邻取值构成 45.30 ± 4.34 mm 的分布。分叉点定位在关键帧判定：
   * KF19 在两个深度系数下相差 0.036 秒才被判定为关键帧，此后 236 个关键帧的
   * 时序整体错开。
   *
   * 加滞回把 `[min - h, min + h]` 带内的判定交给上一帧的结论，让 1.99°/2.01°
   * 这类物理上无差别的抖动不再翻转判定。0.4° 覆盖实测抖动量级。
   *
   * 默认 0（关闭）：旧配置行为逐位不变，符合 R-034「代码默认取不改变既有
   * 序列行为的一侧」。要启用就在配置里显式写 `keyFrameParallaxHysteresisDeg: 0.4`。
   */
  double keyFrameParallaxHysteresisDeg = 0.0;
  /**
   * c2（跟踪变弱）的滞回带宽（比例，可选字段，缺省 0 = 关闭）。
   *
   * 只软化视差闸门实测只能把邻域 σ 从 5.40 压到 3.76 mm（−30%），关键帧时间轴
   * 仍在 slot 8–16 分叉——因为 c2 的 `keyFrameMaxTrackedRatio` 同样是硬比较。
   * 带宽 0.02 覆盖实测的比例抖动。
   */
  double keyFrameTrackedRatioHysteresis = 0.0;
  /**
   * c3（内点比例）的滞回带宽（比例，可选字段，缺省 0 = 关闭）。
   *
   * 最坏情况放进来的帧内点比例是 `keyFrameMinInlierRatio - h`（0.23），
   * 仍在「能定住位姿」的范围；内点绝对数那条硬底线不软化。
   */
  double keyFrameInlierRatioHysteresis = 0.0;
  /// 是否给 motion-only BA 加常速软先验（可选字段，缺省 true）。
  /// 默认关闭：BA 内先验实测压不住抖动（见 tracker.h 的说明），交付方案是轨迹级平滑。
  bool motionPriorEnabled = false;
  /// 先验平移 1σ（米，可选字段）。
  double motionPriorTranslationSigmaMeters = 0.03;
  /// 先验旋转 1σ（度，可选字段）。
  double motionPriorRotationSigmaDeg = 1.0;
  /**
   * 跟踪时纳入局部地图的共视关键帧数量（不含参考帧自己）。
   *
   * 参考帧只提供「跟踪比例」的分母，候选点则来自参考帧 + 若干个共视邻居。
   * 取大了抗遮挡、转过弯时不容易丢点，代价是每帧匹配开销线性增长；取小了
   * 只在参考帧视野内做匹配，一旦转头就只剩几十个点。
   *
   * 可选字段：缺失时取默认 10，因此旧配置文件不需要同步修改。
   */
  int localMapKeyFrames = 10;
  /**
   * 线段通道开关（可选字段，缺省 false = 关闭）。
   *
   * 打开后每帧额外跑一次 LSD 线段提取，并把参考关键帧的世界系线段与当前帧
   * 线段配对，用**线方向残差**（点到线法向距离，单位像素）在点法位姿之后做一次
   * 旋转精化。为什么值得开：线段方向不受端点深度影响（端点深度错 5% 只让线
   * 缩短、方向不变），本质是纯旋转约束，正好补在弱纹理面上点法退化的地方。
   *
   * 代价实测（fr2_desk 40 帧采样，`sfc_probe_lines`）：LSD 28.9 ms/帧，是点法
   * 提取（16 ms）的 1.8 倍；跨帧匹配率 58–65%、匹配距离 p50 1.15–1.50 cm。
   *
   * 默认关（R-034）：新通道必须先有本序列的 A/B 数字才谈默认值。
   */
  bool lineChannelEnabled = false;
  /// 线段最短长度（像素，可选字段，缺省 30）。短线段方向噪声大。
  double lineMinLengthPixels = 30.0;
  /// 每帧最多保留的线段数（可选字段，缺省 80）。
  int lineMaxSegments = 80;
  /**
   * 线精化所需的最少配对线段数（可选字段，缺省 4）。
   *
   * 少于 4 条时 6 自由度正规方程沿「线方向张成的子空间」之外几乎奇异，
   * LM 解出来的位姿会在无约束方向上漂。
   */
  int lineRefinementMinLines = 4;
  /// 线方向残差的 Huber 阈值（像素，可选字段，缺省 3.0）。
  double lineHuberDeltaPixels = 3.0;
  /// 线约束相对点约束的整体权重缩放（默认 0.25，见 TrackerConfig::lineWeightScale）。
  double lineWeightScale = 0.25;
};

/**
 * @brief 局部建图段配置。
 */
struct LocalMappingSettings {
  /// 三角化所需的最小视差（度）。
  double minParallaxDeg = 1.0;
  /// 三角化后重投影误差上限（像素）。
  double maxReprojectionError = 4.0;
  /// 地图点被判为劣质的最小观测次数。
  ///
  /// RGB-D 下取 1：深度反投影建出的点天生只有一条观测（位置由实测深度钉住，
  /// 不需要第二视角三角化来约束），取 2 会在第一次局部建图时把整批合法点剔除。
  /// 局部 BA 另有 2 次观测的独立下限（`module_configs` 的 kMinimumBaObservations）。
  int minObservations = 1;
  /// 冗余关键帧判定的观测比例阈值。
  double redundantKeyFrameRatio = 0.9;
  /**
   * 局部窗口的共视邻居上限（局部 BA、局部建图、局部融合三处共用）。
   *
   * 窗口越大，每次 BA 见到的跨帧约束越多、窗口间重叠越高，尺度与竖直方向的漂移
   * 越容易被摊平；代价是每次求解的正规方程规模线性增长。fr2_desk 上 10 是历史默认，
   * 这个值此前是编译期常量（R-034 不允许），改成配置后才测得动。
   */
  std::size_t maxCovisibleKeyFrames = 10;
  /**
   * RGB-D：新关键帧的未建点特征有实测深度时，直接用深度反投影建点。
   *
   * 关掉就退回「一律两视角三角化」的旧行为，只用于对拍与回退，正常应为 true。
   */
  bool useMeasuredDepth = true;

  /**
   * 局部融合的搜索半径（像素）。
   *
   * 融合只靠几何、不比描述子，半径越大越容易把邻近的另一个点挂上来，而错挂之后
   * BA 也纠不回来。
   *
   * ## 实测（fr2_desk 全量，R-028 口径 ATE）
   * 4（默认）：ATE 32.463 mm，237 关键帧 / 86722 点 / 218412 观测，平均 2.52 观测/点，
   * 单观测点 55.9%，长程点（跨度 ≥20）0.6%。
   * 8：ATE **41.687 mm（恶化 28%）**，244 关键帧 / 68597 点 / 228648 观测，平均 3.33
   * 观测/点，单观测点 46.8%，长程点 1.4%。
   *
   * 连通性各项都变好了、精度却明显变差——这说明「地图形状不够密」不是瓶颈，
   * 观测**质量**才是。半径 8 多挂上的那些观测里混进了错挂：邻近但不是同一个物理点
   * 的特征被吸进同一个地图点，重投影残差被迫在几个不同表面之间折中。这条结论同时
   * 排除了「靠加粗共视图换精度」这一整类做法（详见交接文档 §17）。
   */
  double fuseSearchRadiusPixels = 4.0;

  /**
   * 深度直建的地图点，是否再到共视邻域补挂一条观测（让它们进得了 BA）。
   *
   * 只有一条观测的点被所有 BA 拒之门外（门槛都是 2 起），位置在建点那一刻冻结。
   * fr2 全量实测（T1 诊断）：这类点占 55.9%，却贡献 96.1% 的前端残差能量
   * （RMS 8.3 px，是 obs>=4 那批的 5.4 倍）。
   *
   * 实测（fr2_desk 全量，2026-12-02）：
   * - 无深度校验：ATE 32.463 → 51.331 mm（补挂进来 1.7% 的观测，错挂把点拖偏）；
   * - 深度校验 0.05 m（与 LocalFuse 同口径）：一条都挂不上，ATE 逐位等于基线
   *   ——30 px 搜索半径内找到的描述子匹配，深度几乎全部与地图点差 5 cm 以上。
   * 也就是说单靠「补挂」赚不回错挂的损失。默认关，行为与既有序列一致（R-034）。
   */
  bool attachDepthPointObservations = false;

  /**
   * 补挂观测时的深度一致性门槛（米），0 或负数表示不做深度校验。
   *
   * 详见 `mapping::LocalMapperConfig::attachDepthMismatchMeters`。
   */
  double attachDepthMismatchMeters = 0.05;

  /**
   * 建点时的实测深度取样半径（像素）。0 = 单像素最近格，即历史行为。
   *
   * 深度图在物体边缘是「深度被平均过的混像素」：ORB 角点正好落在边缘时，单像素
   * 取样拿到的是一个不属于任何表面的中间值，反投影出来的点会浮在两层表面之间，
   * 之后所有观测都围着这个错位置打转。
   *
   * 取奇数窗口（半径 1 = 3x3、半径 2 = 5x5）的中位数，可以在保留「最近格」精度的
   * 前提下把单点噪声和混像素一起压下去——中位数对边缘这类双峰分布是稳健的。
   * 详细实测见交接文档 §27。
   */
  int depthSampleRadiusPixels = 0;

  /**
   * 建点取样的邻域跳变门限（米）。0 = 不做剔除。
   *
   * 窗口内样本的极差超过此值时判为「边缘混像素」并放弃该特征（记进
   * `skippedWithoutDepth`）。只在 `depthSampleRadiusPixels > 0` 时有意义。
   */
  double depthSampleDiscontinuityMeters = 0.0;

  /**
   * 把跟踪阶段已确认对应上的实测深度折进地图点位置（见 `mapping/depth_fold.h`）。
   *
   * 与 `attachDepthPointObservations` 的区别：那条路自己按描述子半径找伙伴补挂，
   * 实测负收益；这条路只吃跟踪器已经给出、且通过 PnP 的对应，不新增观测条数，
   * 只把「建点时的单次深度量测」变成「多次量测的运行平均」。
   *
   * 默认关（R-034）：关掉时 `foldTrackingDepths` 立即返回，轨迹逐位不变。
   */
  bool foldTrackingDepth = false;

  /**
   * 深度回灌的位置一致性上限（米）。
   *
   * 超过就判为「这条对应挂错了物理点」，既不折平均也不记样本。
   */
  double foldTrackingDepthMaxDeltaMeters = 0.10;

  /**
   * 只回灌观测数**不超过**该值的地图点；0 表示不限。
   *
   * 默认 1 = 只折单观测点。多观测点的位置已被局部 BA 求解过，再拿单帧深度去拉
   * 它等于用噪声大的一方修正噪声小的一方（实测整批点都折时 ATE 均值略差）。
   */
  int foldTrackingDepthMaxObservations = 1;

  /**
   * 局部 BA 是否挪到后台线程求解（见 mapping/async_local_ba.h）。
   *
   * 打开后主线程只做「装配快照 + 写回」，求解在另一个线程跑：实测整段 wall 从 45 s 降到
   * 34 s（前端 43.2 s → 30.6 s），最大 ATE 从 0.185 m 降到 0.149 m；代价是写回比求解晚
   * 一两帧，全局 BA 接手前的图略不一致（RMSE 从 0.0712 m 涨到 0.0760 m）。
   *
   * 因此默认关：离线评测按精度口径跑；上实机要压延迟时再打开。
   */
  bool asyncLocalBa = false;
  /**
   * @brief 允许「只被观测到 1 次、但那一帧有实测深度」的地图点进入局部 BA（可选，缺省 false）。
   *
   * 局部 BA 的默认规则是「观测不足 2 次的点不进优化」，理由是重投影对点沿视线方向的
   * 偏移完全不敏感。但这条理由的前提是**只有重投影**：一旦 `depthSigmaMeters > 0`，
   * `DepthXyzEdge` 会把点沿视线钉在实测深度上，纵向自由度就有人管了。
   *
   * 为什么值得开：fr2_desk 实测 55.9% 的地图点只有一条观测，这批点的重投影残差
   * RMS 8.32 px、占全图残差能量 45.8%，而它们从来没进过任何 BA。把
   * `globalBaMinObservations` 从 4 降到 2 只让地图 RMS 从 5.79 掉到 3.95 px、
   * ATE 动 0.4 mm——因为那一步动的是「多观测点」，这 55.9% 始终不在优化范围里。
   *
   * 打开时 `LocalBaConfig::minObservationsPerPoint` 被强制成 1（两个字段必须自洽）。
   * 默认关：它改变「哪些点参与优化」这一根本约定，必须单独 A/B（R-034）。
   */
  bool baAllowSingleObservationPoints = false;
};

/**
 * @brief 闭环段配置（可选整段，缺失时用默认值；默认关闭）。
 *
 * 这一段以前是写死在 `module_configs.cpp` 里的常量，导致「闭环到底能不能用」只能
 * 改代码重编——而闭环恰恰是那种参数差一点结果天差地别的部件。现在整段可选：
 * 老配置文件不写这一段时行为与以前完全一致（关闭）。
 */
struct LoopClosureSettings {
  /**
   * 是否启用闭环。
   *
   * 默认关：闭环一旦误检会把整张地图拧歪，而漏检只是继续漂移，代价不对称。
   * 打开后请同时看 `minInlierRatio` 与 `minInliers` 两道闸门。
   */
  bool enabled = false;
  /// 候选帧与当前帧相机中心的最大距离（米）；「回到同一处」的判定半径。
  double candidateRadiusMeters = 0.8;
  /// 候选与当前帧的编号差下限；太近的帧本来就该由局部建图接上。
  int minKeyFrameGap = 15;
  /// 通过校验所需的最少对应数（进入 PnP 之前）。
  int minCorrespondences = 60;
  /// 通过校验所需的最少内点数。
  int minInliers = 40;
  /// 通过校验所需的最少内点比例。
  double minInlierRatio = 0.5;
  /// Lowe 比值检验上限。
  double ratioTest = 0.8;
  /// 描述子匹配的 Hamming 硬门。
  int maxHammingDistance = 64;
  /// 触发回写所需的最小漂移（米）：1 cm 的回路修不修都一样。
  double minDriftMeters = 0.03;
  /// PnP 位姿与里程计位姿的最大允许平移差（米）；超过即判为误匹配。
  double maxDriftMeters = 0.8;
  /// 是否在全部候选里挑内点最多的那条约束，而不是「第一个通过就返回」。
  ///
  /// fr2_desk 同一段回访有两种可接受解（KF6↔221 与 KF7↔218），ATE 相差 4.7 mm；
  /// 「先通过的」取决于候选排序，不一定重叠最多。
  bool selectBestCandidate = false;
  /// 同一处回路要连续被认回几次才接受；1 表示不确认。
  int confirmationAttempts = 1;
  /// 两次确认之间允许的候选编号差（关键帧数）。
  int confirmationGap = 15;
};

/**
 * @brief 优化后端段配置。
 */
struct OptimizationSettings {
  /// LM 最大迭代次数。
  int maxIterations = 20;
  /// 收敛判据：迭代间误差相对下降小于该值即认为收敛。
  double convergenceThreshold = 0.001;
  /// LM 阻尼初值。
  double lambdaInitial = 1e-5;
  /// 是否输出优化器详细日志。
  bool verbose = false;
  /// 深度残差的标准差（米）；0 表示 BA 里不使用深度边。
  ///
  /// 实测（TUM fr1_desk2 全量，全局 BA 装配的 24704 条深度观测）：残差中位
  /// 15 mm、RMS 116 mm、最大 2.1 m，是典型重尾。取 5 mm 等于把中位数当成了
  /// 1σ，深度边因此比重投影边重三个数量级——调这个值会直接改变 BA 把误差
  /// 分给谁。
  double depthSigmaMeters = 0.005;
  /// 深度残差标准差的随距离增长项（米/米）：`σ(z) = depthSigmaMeters + 本项·z`；0 = 旧行为。
  ///
  /// 存在理由：RGB-D 的深度噪声随距离增长（近似 `a + b·z²`），单个常数 σ 在 1~5 m 的
  /// 工作范围里必然「近处过松、远处过紧」。默认 0 保持所有既有序列的轨迹不变（R-034）。
  double depthSigmaRelativeMeters = 0.0;
  /// 深度残差标准差的平方项（米/米²）：`σ(z) = a + b·z + c·z²`；0 = 旧行为。
  ///
  /// 存在理由：结构光的 `σ_z ≈ z²·σ_d/(f·b)` 与 z² 成正比，线性项只是 1~5 m 上的一阶近似。
  double depthSigmaQuadraticMeters = 0.0;
  /// 深度边的 Huber 阈值（米）；0 表示深度边不使用鲁棒核。
  double depthHuberMeters = 0.05;
  /// 深度残差硬门（米）：|残差| 超过它的深度边整条摘掉；0 表示关闭。
  ///
  /// 默认关闭（0.0）。理由：它是**按序列**的量，两种序列方向相反——
  /// - fr2_desk（长序列、深度失效率高）：残差 RMS 0.154 m、最大 6.4 m，
  ///   加 0.3 m 门 ATE 90.54 → 84.93 mm（−6.2%），所以该序列配置显式打开；
  /// - fr1_desk2（近距离慢速桌面）：几乎没有失效读数，摘掉 0.3 m 以外的边等于
  ///   把有效约束（点位置偏差 + 沿视线漂移）一起丢掉，实测 ATE 0.061737 → 0.067435。
  /// 默认值必须是「不改变既有序列行为」的那一侧，需要收益的序列自己 opt-in。
  double depthOutlierMeters = 0.0;
  /**
   * @brief 全局 BA 是否把深度形变场（6 项多项式）当额外未知量与位姿、点一起解。
   *
   * P3' 阶段 1 的判决开关，默认关闭（R-034：关掉时装配路径完全不变，轨迹逐位一致）。
   * 打开后全局 BA 会多出 6 个系数，由 `s(u,v) = c0 + c1x + c2y + c3xy + c4x² + c5y²`
   * 描述「实测深度 × s = 真实深度」，求解完在日志里打印系数与图像内 s 的极差。
   *
   * 为什么只能在优化器里做：离线多视比方程对场零增益（2026-12-03 实测，见
   * `docs/aegis/analysis/2026-12-03-p2-depth-field-null-result.md`），场在方程两边精确抵消；
   * 优化器内地图点是公共未知量，场的系数才可辨识。
   */
  bool depthFieldEnabled = false;
  /// 全局 BA 是否装配重力/平面先验（倾斜漂移的唯一绝对参考）。
  ///
  /// 默认关闭。它在 fr2_desk 上有正收益（配合平面门槛下调，重力先验覆盖 39/237 帧，
  /// ATE 87.7 → 85.5 mm），但在 fr1_desk2 上实测**纯负**：重力先验吃掉重投影残差的
  /// 拟合自由度却只覆盖少数关键帧，ATE 0.061737 → 0.067435（+9.2%，中位数反而变好、
  /// 尾段最大误差 0.1347 → 0.1748 m）。同样交给序列配置 opt-in。
  bool gravityPriorEnabled = false;
  /// 平面法向与重力方向的允许偏差（1σ，度）。
  ///
  /// 收紧它可以压住倾斜漂移，但前提是先把簇里的偏斜法向剔干净（见
  /// `gravityRefineDegrees`）：fr2_desk 上不精修时 σ 2°→1° 是 0.0855→0.0879（负收益），
  /// 精修之后 σ 1° 是 0.0850（正收益）。
  double gravitySigmaDegrees = 2.0;
  /// 聚类后精修门（度）：只保留与簇内主群夹角不超过该值的帧，0 表示不精修。
  ///
  /// 20° 的聚类门只保证「大致是同一块面」，fr2_desk 上 34 帧的簇收紧到 2° 后
  /// 只剩 8 帧；正是这几帧之外的法向让收紧 σ 变成负收益。
  double gravityRefineDegrees = 2.0;
  /// 构建先验时的抽帧步长：1 表示逐帧投票，2 表示隔一帧。
  ///
  /// 局部窗口只有十来个关键帧，步长 2 抽样后剩 5–6 个样本，聚类常常两边各 2 帧
  /// （交接 §14.13.1 的 238 次局部 BA 里 182 次因此放弃）；步长 1 把样本翻倍是
  /// 最直接的办法，代价是每次 BA 都要多提取几帧平面（RANSAC，见 plane_extractor）。
  int gravityFrameStride = 2;
  /**
   * @brief 是否把重力先验挂到每次局部 BA 上（`globalBa` 之外的第二处）。
   *
   * 默认关闭。全局 BA 只在最后或闭环后跑一次，而 fr2_desk 的 roll/pitch 是 25 s 周期的
   * 振荡：两次全局 BA 之间倾斜已经写进地图并传给后续帧。开这个开关是让同一条先验在
   * 倾斜形成时就参与约束。σ 与精修门沿用 `gravitySigmaDegrees` / `gravityRefineDegrees`。
   */
  bool localBaGravityPriorEnabled = false;
  /**
   * @brief 局部 BA 钉住窗口最老的一帧（默认钉最新帧）。
   *
   * 默认关闭。钉最新帧时当前帧改不了，重力边只能作用在更早的帧上，结果是「每帧更稳
   * 但整段被拉开」：fr2_desk 上只开 `localBaGravityPriorEnabled` 时 ATE 0.0850→0.0921
   * （RPE 平移反而 0.00265→0.00240）。钉最老帧把 gauge 移到窗口起点、放出当前帧，
   * 才有机会让先验作用在真正要改的那一帧上——两者必须成对评估。
   */
  bool localBaPinOldestKeyFrame = false;
  /**
   * @brief 局部 BA 额外借多少张历史关键帧做重力方向投票（0 表示只用窗口内的帧）。
   *
   * 默认 0。窗口里能拿到平面的帧只有三到九张，样本量不足以在「桌面 vs 墙面」之间
   * 分出胜负（fr2_desk 上 238 次局部 BA 有 182 次卡在两簇势均力敌）。借历史帧只影响
   * 方向估计，不装边、不进 BA；缓存保证同一帧只提取一次平面。
   */
  int localBaGravityContextKeyFrames = 0;
  /**
   * @brief 是否在每次插入关键帧后跑局部 BA（默认开）。
   *
   * 关掉等于「纯视觉里程计」：三角化照做、关键帧照插，但窗口内不做重优化，
   * 后续帧直接吃上一帧的位姿。它只有一个用途——分层误差账本（交接 §14.20）：
   * 只有把后端逐层拔掉，才能知道每一层各自贡献了多少精度，而不是凭「应该有用」
   * 去猜。生产配置必须保持 true。
   */
  bool localBaEnabled = true;
  /**
   * @brief 是否在建图收尾时跑一次全局 BA（默认开）。
   *
   * 与 `localBaEnabled` 同属消融开关：全局 BA 是把各窗口之间的低频误差重新分配，
   * 关掉它能直接量出「窗口间漂移」这一块的量级（交接 §14.20 的分层账本）。
   */
  bool globalBaEnabled = true;
  /**
   * @brief 平面提取是否先按深度连通域切块、块内再 RANSAC。
   *
   * 不切块时 RANSAC 在整张深度图上找「近平面点最多」的一张，桌面边缘一旦落在
   * 容差带里就会把法向拉歪；切块后每块必须自己足够平、够大才能出候选。fr2_desk
   * 上（旧 RANSAC 精修 bug 已修，见 §14.19）关掉是 0.082558，打开是 0.080026。
   */
  bool gravityPlaneSegmentation = false;
  /**
   * @brief 全局 BA 收点的最低观测次数（默认 4，保持既有行为）。
   *
   * 由 T1 前端残差归因定量得到，见交接 §15：fr2_desk 全图 218412 条观测里
   * `obs<4` 的三个桶（1/2/3 次观测）合计占观测 46.6%，却占**重投影残差平方和的
   * 96.1%**（RMS 8.30–8.34 px，超 4 px 占比 71–73%）；`obs>=4` 的 116600 条
   * RMS 只有 1.550 px。而 116600 正好就是本参数取 4 时全局 BA 装配的观测数
   * （日志「已精化 237 帧 / 15200 点 / 116600 条观测」）——也就是说全图 86722
   * 个点里只有 15200 个进得了全局 BA，其余 71522 个从未被任何后端优化过。
   *
   * 下限必须是 2：只有 1 次观测的点没有重投影约束（`global_ba.cpp` 的校验会拒），
   * 把它放进全局问题只会让点沿深度边滑到「单帧看得见」的位置、反而污染位姿。
   *
   * 默认 4 = 不改变既有两条序列的行为（R-034）；降到 2/3 属于精度实验，
   * 必须两条序列都复跑后再决定是否把默认值改掉。
   */
  int globalBaMinObservations = 4;
};

/**
 * @brief 输入数据源段配置。
 */
struct DataSourceSettings {
  /// 数据源类型，首版只支持 `TUM_RGBD`。
  std::string type = "TUM_RGBD";
  /// 数据集根目录。
  std::string datasetPath;
  /// 时间戳关联文件路径，空表示自动配对。
  std::string associationsFile;
  /// 是否按相机帧率节流。
  bool throttle = false;
  /**
   * @brief 预读队列长度（帧）。0 表示关闭预读（逐帧同步解码）。
   *
   * 预读只改变「解码发生在哪里」，不改变帧的取值、顺序或时间戳，因此默认开启
   * 不属于行为变更（R-034 的「不改变既有行为」一侧）。实测 fr2_desk 的 io 段
   * 24.8 ms/帧里有绝大部分是同步 PNG 解码的等待，预读能把这段移出关键路径。
   */
  int prefetchFrames = 8;
};

/**
 * @brief 输出段配置。
 */
struct OutputSettings {
  /// 轨迹输出文件路径。
  std::string trajectoryPath = "results/trajectory.txt";
  /// 日志目录。
  std::string logPath = "results/logs";
  /// 日志等级字符串：trace / debug / info / warn / error。
  std::string logLevel = "info";
  /// 是否在落盘前做轨迹级常速 RTS 平滑（可选，缺省 true）。
  /// 只压逐帧位置抖动，不改旋转；实测 desk2 上逐帧增量误差 12.8→6.2 mm、ATE 不变差。
  bool smoothTrajectory = true;
  /// 平滑器的位置观测 σ（米，可选，缺省 0.05）。越大越平滑，越像低通。
  double smoothPositionSigmaMeters = 0.02;
  /// 平滑器的速度过程噪声 σ（米/帧，可选，缺省 0.004）。
  double smoothVelocitySigmaMeters = 0.008;
};

/**
 * @brief 全量系统配置。
 */
struct Settings {
  CameraSettings camera;
  features::OrbExtractorConfig orbExtractor;
  features::FeatureMatcherConfig featureMatcher;
  TrackingSettings tracking;
  LocalMappingSettings localMapping;
  LoopClosureSettings loopClosure;
  OptimizationSettings optimization;
  DataSourceSettings dataSource;
  OutputSettings output;
  /// 精度诊断开关（可选段，缺省全关）。
  DiagnosticsSettings diagnostics;
};

/// 加载结果：成功为 Settings，失败为一次性收集的全部错误。
using SettingsResult = std::variant<Settings, SettingsErrors>;

/**
 * @brief 从 YAML 文件加载配置。
 *
 * 不抛异常：所有问题（文件缺失、语法错误、缺字段、取值非法）都以
 * SettingsErrors 返回，调用方可一次性打印全部问题。
 *
 * @param path YAML 文件路径。
 * @return 成功的 Settings，或按字段路径排序的错误列表。
 */
[[nodiscard]] SettingsResult loadSettings(const std::string& path);

/**
 * @brief 把错误列表格式化成多行文本，便于日志输出。
 */
[[nodiscard]] std::string describeErrors(const SettingsErrors& errors);

}  // namespace sfc_slam::io
