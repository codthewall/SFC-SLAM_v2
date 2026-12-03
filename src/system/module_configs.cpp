/**
 * @file module_configs.cpp
 * @brief 配置投影的实现。只做数值搬运与跨模块一致性约束，不建任何运行时对象。
 */

#include "system/module_configs.h"

#include <algorithm>
#include <cstddef>

#include "optimization/g2o_optimizer.h"

namespace sfc_slam::system {

/// 把优化器段投影成 OptimizerConfig；位姿图与局部后端共用同一份参数。
[[nodiscard]] optimization::OptimizerConfig makeOptimizerConfig(const io::Settings& settings);

namespace {

/// 首帧初始化的最少地图点数（与 ORB 特征数、TUM 深度有效率相容）。
constexpr std::size_t kDefaultMinMapPoints = 100;
/// 连续多少帧失败判定丢失。
constexpr int kDefaultLostAfterFailures = 3;
/// 冗余关键帧判定里「该点被充分观测」的默认门槛。
constexpr std::size_t kMinimumRedundantObservations = 3;
/// 局部 BA 的最低观测次数下限：单目三角化的点只有 1 次观测时沿射线无约束，
/// BA 会把它推到任意远处。
constexpr int kMinimumBaObservations = 2;
/// 全局 BA 的最少关键帧数：少于此值时点云太稀，优化只会把噪声放大。
constexpr std::size_t kGlobalBaMinKeyFrames = 8;
/// 全局 BA 的最小迭代次数：离线一次，多迭代几轮换精度是划算的。
constexpr int kGlobalBaMinIterations = 100;
/// 全局 BA 的 Huber 阈值（像素）：离线精化时把离群观测压成线性。
///
/// 优化器配置里的 huberDelta 单位是**归一化坐标**下的残差范数（见 optimizer.h），
/// 而 config 文件里的 20 次迭代/1e-3 那套是给逐帧跟踪用的。整段数据里
/// 总有千分之几的观测是错配（点被别人占、遮挡后重复匹配），它们的残差能到
/// 上百像素；在归一化残差上 delta=1.0 相当于 525 px，等于根本没开鲁棒核，
/// 于是这些错配会以二次项主导整图的解。这里按「几个像素」换算成归一化值。
/// 全局 BA 只收「被足够多关键帧看到」的点：观测只有 2~3 次的点没有冗余，
/// 它们的位置基本由一两条观测决定，放进全局图只会把噪声顺着位姿传出去。
/// 默认值 4 已证明是本序列的上限取舍，见 io::OptimizationSettings::globalBaMinObservations；
/// 这里的常量只作下限保护（1 次观测的点没有重投影约束，全局 BA 会直接拒绝）。
constexpr std::size_t kMinimumGlobalBaObservations = 2;
constexpr double kGlobalBaHuberPixels = 0.0;  // 0 = 跟随配置文件
/// 全局 BA 的收敛阈值：离线一次，换精度不换实时性。
constexpr double kGlobalBaConvergenceThreshold = 1e-5;
/// 剔除段的最低观测次数下限。RGB-D 的深度点由实测深度钉住位置，只被一个关键帧
/// 观测也是合法的；只有观测数归零（唯一观测它的关键帧被剔除）才真的失去支撑。
/// 与 BA 的门槛分开，是因为两者关心的事不同：BA 要「可优化的约束」，剔除要「还活着」。
constexpr int kMinimumCullingObservations = 1;
// 融合半径已提为配置项 LocalMapping.fuseSearchRadiusPixels（R-034），这里不再留常量。
/// 融合时实测深度与地图点位置的允许偏差（米）。超过它就只挂观测、不折平均：
/// 最近邻可能落在相邻但不同的表面上（桌沿、屏幕边框这类深度断崖很常见）。
constexpr double kLocalFuseDepthMismatchMeters = 0.05;
/// P1-1 的深度融合开关（用实测深度按 1/n 平均去修正地图点位置）。**默认关闭**。
///
/// 633 帧全量 A/B 结论（R-028 口径）：
/// - 关：633/633 跟踪成功、98 关键帧、53182 点，ATE 0.104906 m / RPE 0.014237 m；
/// - 开：第 167 帧连续 3 帧跟踪失败转入 LOST（PnP 内点 17 -> 5），只走出 167 行轨迹。
/// 80 帧快检上它还「改善」了 11% RPE，这正是只看短序列会踩的坑：融合把单帧深度噪声
/// 平均进点位置，短期内更自洽，长期让点沿表面缓慢爬，地图越来越糊，最后崩在跟踪上。
/// 想再试这条路线，必须先把「1/n 平均带偏」换成带先验的联合估计（例如 BA 里的深度
/// 先验边），而不是在点位置上打平均。
constexpr bool kFoldMeasuredDepthIntoPointPosition = false;

io::TumRgbdSourceConfig makeSourceConfig(const io::Settings& settings) {
  io::TumRgbdSourceConfig config;
  config.datasetPath = settings.dataSource.datasetPath;
  config.associationsFile = settings.dataSource.associationsFile;
  config.depthScale = settings.camera.depthScale;
  config.depthScaleCorrection = settings.camera.depthScaleCorrection;
  config.depthMin = settings.camera.depthMin;
  config.depthMax = settings.camera.depthMax;
  config.throttle = settings.dataSource.throttle;
  return config;
}

/// 深度一致性门：绝对容差（米）+ 预测深度的相对容差。
///
/// 桌面场景的深度噪声约 2–5 mm，错配对应的深度差是分米级，但**地图点自身**带着
/// 1–3 cm 的里程计误差，门限必须容得下这部分：3 cm + 3% 的实测结果是第 167 帧
/// 内点从 17 掉到 5、直接丢跟踪（地图点漂移被当成错配杀掉）。
/// 10 cm + 10% 只杀「明显不在同一深度层次」的对应，不再裁决厘米级的点误差。
constexpr double kTrackerDepthGateMeters = 0.10;
constexpr double kTrackerDepthGateRelative = 0.10;
/// 取实测深度的邻域半径（像素）：特征点常落在深度洞或物体边缘，取单像素不稳。
constexpr int kTrackerDepthGateRadiusPixels = 1;

/// 跟踪侧的配置（初始化、运动模型、PnP、关键帧判定）。
void fillTrackingConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.initializer.depthMin = settings.camera.depthMin;
  configs.initializer.depthMax = settings.camera.depthMax;
  configs.initializer.minMapPoints = kDefaultMinMapPoints;

  configs.motionModel.window = settings.tracking.motionModelWindow;

  configs.tracker.pnpReprojectionError = settings.tracking.pnpReprojectionError;
  configs.tracker.pnpIterations = settings.tracking.pnpIterations;
  configs.tracker.pnpConfidence = settings.tracking.pnpConfidence;
  configs.tracker.minInliers = settings.tracking.minInliers;
  configs.tracker.maxHammingDistance = settings.featureMatcher.maxHammingDistance;
  configs.tracker.searchRadiusPixels = settings.tracking.matchSearchRadius;
  configs.tracker.matchRatioTest = settings.tracking.matchRatioTest;
  configs.tracker.maxMatchingDepthMeters = settings.tracking.maxMatchingDepthMeters;
  configs.tracker.minPointObservationsForTracking =
      settings.tracking.minPointObservationsForTracking;
  configs.tracker.matchTieBreakMargin =
      static_cast<std::uint32_t>(settings.tracking.matchTieBreakMargin);
  configs.tracker.depthGateEnabled = settings.localMapping.useMeasuredDepth;
  configs.tracker.depthGateAbsoluteMeters = kTrackerDepthGateMeters;
  configs.tracker.depthGateRelative = kTrackerDepthGateRelative;
  configs.tracker.depthGateRadiusPixels = kTrackerDepthGateRadiusPixels;

  configs.session.lostAfterConsecutiveFailures = kDefaultLostAfterFailures;

  configs.keyFrameDecision.minFramesBetweenKeyFrames =
      settings.tracking.minFramesBetweenKeyFrames;
  configs.keyFrameDecision.maxFramesBetweenKeyFrames =
      settings.tracking.maxFramesBetweenKeyFrames;
  configs.keyFrameDecision.maxTrackedRatio = settings.tracking.keyFrameMaxTrackedRatio;
  configs.keyFrameDecision.minInlierRatio = settings.tracking.keyFrameMinInlierRatio;
  configs.keyFrameDecision.emergencyTrackedRatio = settings.tracking.keyFrameEmergencyTrackedRatio;
  configs.keyFrameDecision.minInlierCount =
      static_cast<std::size_t>(settings.tracking.keyFrameMinInlierCount);
  configs.keyFrameDecision.minParallaxDeg = settings.tracking.keyFrameMinParallaxDeg;
  configs.keyFrameDecision.parallaxHysteresisDeg =
      settings.tracking.keyFrameParallaxHysteresisDeg;
  configs.keyFrameDecision.trackedRatioHysteresis =
      settings.tracking.keyFrameTrackedRatioHysteresis;
  configs.keyFrameDecision.inlierRatioHysteresis =
      settings.tracking.keyFrameInlierRatioHysteresis;
  configs.tracker.motionPriorEnabled = settings.tracking.motionPriorEnabled;
  configs.tracker.motionPriorTranslationSigmaMeters =
      settings.tracking.motionPriorTranslationSigmaMeters;
  configs.tracker.motionPriorRotationSigmaDeg = settings.tracking.motionPriorRotationSigmaDeg;
  // 线段通道：开关与四个判据一起搬过去，缺一个都会让通道行为与配置不符。
  configs.tracker.lineRefinementEnabled = settings.tracking.lineChannelEnabled;
  configs.tracker.lineRefinementMinLines =
      static_cast<std::size_t>(settings.tracking.lineRefinementMinLines);
  configs.tracker.lineHuberDeltaPixels = settings.tracking.lineHuberDeltaPixels;
  configs.tracker.lineWeightScale = settings.tracking.lineWeightScale;
}

/// 建图侧的配置（三角化、局部 BA、剔除）。
void fillMappingConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.localMapper.maxCovisibleKeyFrames = settings.localMapping.maxCovisibleKeyFrames;
  configs.localMapper.maxHammingDistance = settings.featureMatcher.maxHammingDistance;
  configs.localMapper.useMeasuredDepth = settings.localMapping.useMeasuredDepth;
  configs.localMapper.attachDepthPointObservations =
      settings.localMapping.attachDepthPointObservations;
  configs.localMapper.attachDepthMismatchMeters = settings.localMapping.attachDepthMismatchMeters;
  configs.localMapper.depthSampleRadiusPixels = settings.localMapping.depthSampleRadiusPixels;
  configs.localMapper.depthSampleDiscontinuityMeters =
      settings.localMapping.depthSampleDiscontinuityMeters;
  configs.depthFold.enabled = settings.localMapping.foldTrackingDepth;
  configs.depthFold.maxPositionDeltaMeters = settings.localMapping.foldTrackingDepthMaxDeltaMeters;
  configs.depthFold.maxObservationsToFold = static_cast<std::size_t>(
      settings.localMapping.foldTrackingDepthMaxObservations);
  // 重投影复核与 PnP 用同一个阈值：同一批对应、同一套判据，口径不该有两份。
  configs.depthFold.maxReprojectionPixels = settings.tracking.pnpReprojectionError;
  configs.localMapper.triangulation.minParallaxDegrees = settings.localMapping.minParallaxDeg;
  configs.localMapper.triangulation.maxReprojectionErrorPixels =
      settings.localMapping.maxReprojectionError;
  configs.localMapper.triangulation.minDepthMeters = settings.camera.depthMin;
  configs.localMapper.triangulation.maxDepthMeters = settings.camera.depthMax;

  // 剔除与 BA 用不同的下限：RGB-D 深度点可以只有 1 个观测，剔除它等于拆掉地图；
  // 但它进不了 BA 的窗口也无所谓，位置已由深度给定。
  const std::size_t cullingMinObservations = static_cast<std::size_t>(
      std::max(settings.localMapping.minObservations, kMinimumCullingObservations));
  const std::size_t baMinObservations =
      static_cast<std::size_t>(std::max(settings.localMapping.minObservations, kMinimumBaObservations));
  configs.localBa.maxCovisibleKeyFrames = settings.localMapping.maxCovisibleKeyFrames;
  configs.localBa.minObservationsPerPoint = baMinObservations;
  // 单观测点放行：打开时门槛必须降到 1（validateLocalBaConfig 会强制这一点）。
  configs.localBa.allowSingleObservationPoints = settings.localMapping.baAllowSingleObservationPoints;
  if (configs.localBa.allowSingleObservationPoints) {
    configs.localBa.minObservationsPerPoint = 1;
  }
  // 局部 BA 的重力先验与全局 BA 共用 σ 与精修门：它们是同一条先验的同一套统计量，
  // 分开配只会让两处的「一致性」判据悄悄分叉。
  configs.localBa.gravityPriorEnabled = settings.optimization.localBaGravityPriorEnabled;
  configs.localBa.gravitySigmaDegrees = settings.optimization.gravitySigmaDegrees;
  configs.localBa.gravityRefineDegrees = settings.optimization.gravityRefineDegrees;
  configs.localBa.gravityFrameStride = static_cast<std::size_t>(settings.optimization.gravityFrameStride);
  configs.localBa.pinOldestKeyFrame = settings.optimization.localBaPinOldestKeyFrame;
  configs.localBa.gravityContextKeyFrames =
      static_cast<std::size_t>(settings.optimization.localBaGravityContextKeyFrames);

  configs.localFuse.maxCovisibleKeyFrames = settings.localMapping.maxCovisibleKeyFrames;
  configs.localFuse.searchRadiusPixels = settings.localMapping.fuseSearchRadiusPixels;
  configs.localFuse.minDepthMeters = settings.camera.depthMin;
  configs.localFuse.maxDepthMismatchMeters = kLocalFuseDepthMismatchMeters;
  configs.localFuse.foldMeasuredDepthIntoPointPosition = kFoldMeasuredDepthIntoPointPosition;

  configs.culling.minObservationsPerPoint = cullingMinObservations;
  configs.culling.redundantKeyFrameRatio = settings.localMapping.redundantKeyFrameRatio;
  // 必须严格大于「一个点算合格」的门槛，否则每个被保留的点都算「充分观测」，
  // 冗余比例恒为 1，所有非当前帧都会被摘掉。
  configs.culling.redundantObservationThreshold =
      std::max(kMinimumRedundantObservations, cullingMinObservations + 1);
}

/// 闭环侧的配置（检测门槛 + 位姿图求解参数）。
///
/// 全部来自 `LoopClosure` 段：闭环是那种「参数差一点结果天差地别」的部件，
/// 写死在代码里只能改代码重编来试，实测调参成本比实现成本还高。
void fillLoopClosureConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  const io::LoopClosureSettings& loop = settings.loopClosure;
  configs.loopClosureEnabled = loop.enabled;
  configs.globalBaEnabled = settings.optimization.globalBaEnabled;
  configs.localBaEnabled = settings.optimization.localBaEnabled;
  configs.loopDetector.maxHammingDistance = loop.maxHammingDistance;
  configs.loopDetector.ratioTest = loop.ratioTest;
  configs.loopDetector.maxCandidateDistanceMeters = loop.candidateRadiusMeters;
  configs.loopDetector.minDriftMeters = loop.minDriftMeters;
  configs.loopDetector.maxDriftMeters = loop.maxDriftMeters;
  configs.loopDetector.minInliers = static_cast<std::size_t>(loop.minInliers);
  configs.loopDetector.minInlierRatio = loop.minInlierRatio;
  configs.loopDetector.minCorrespondences = static_cast<std::size_t>(loop.minCorrespondences);
  configs.loopDetector.minKeyFrameGap = static_cast<std::uint64_t>(loop.minKeyFrameGap);
  configs.loopDetector.selectBestCandidate = loop.selectBestCandidate;
  configs.loopDetector.confirmationAttempts = static_cast<std::size_t>(loop.confirmationAttempts);
  configs.loopDetector.confirmationGap = static_cast<std::uint64_t>(loop.confirmationGap);
  configs.poseGraph = makeOptimizerConfig(settings);
}

/// 全局 BA 侧的配置：只有 1 次观测的点没有重投影约束，必须排除在外。
void fillGlobalBaConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.globalBa.minKeyFrames = kGlobalBaMinKeyFrames;
  configs.globalBa.minObservationsPerPoint = static_cast<std::size_t>(
      std::max(settings.optimization.globalBaMinObservations,
               static_cast<int>(kMinimumGlobalBaObservations)));
  configs.globalBa.solver = makeOptimizerConfig(settings);
  configs.globalBa.gravityPriorEnabled = settings.optimization.gravityPriorEnabled;
  configs.globalBa.gravitySigmaDegrees = settings.optimization.gravitySigmaDegrees;
  configs.globalBa.gravityFrameStride = static_cast<std::size_t>(settings.optimization.gravityFrameStride);
  configs.globalBa.gravityRefineDegrees = settings.optimization.gravityRefineDegrees;
  // 迭代次数取「配置值」与「离线下限」的较大者：优化段的 20 次是为逐帧实时性
  // 调的，全局一次跑完没必要跟着省。
  configs.globalBa.solver.maxIterations =
      std::max(configs.globalBa.solver.maxIterations, kGlobalBaMinIterations);
  // 收敛阈值也跟着收紧：整段只跑一次的离线优化，把 1e-3 的「够用了」换成
  // 1e-5 能让 chi2 继续往下走几轮，代价只是几秒。
  configs.globalBa.solver.convergenceThreshold =
      std::min(configs.globalBa.solver.convergenceThreshold, kGlobalBaConvergenceThreshold);
  const double focal = settings.camera.intrinsics.fx;
  if (kGlobalBaHuberPixels > 0.0 && focal > 0.0) {
    configs.globalBa.solver.huberDelta = kGlobalBaHuberPixels / focal;
  }
  // P3' 阶段 1：形变场只在全局 BA 里解（那里地图点是公共未知量，场才可辨识）。
  // 归一化用「主点两倍」近似图像尺寸（内参里没有宽高；TUM 为 640x480，
  // 2·cx = 650.2 的误差只让归一化坐标差 1.6%，对 6 项多项式是常数级的重标定）。
  configs.globalBa.solver.depthFieldEnabled = settings.optimization.depthFieldEnabled;
  configs.globalBa.solver.depthFieldImageWidth =
      settings.camera.intrinsics.fx > 0.0 ? 2.0 * settings.camera.intrinsics.cx : 640.0;
  configs.globalBa.solver.depthFieldImageHeight =
      settings.camera.intrinsics.fy > 0.0 ? 2.0 * settings.camera.intrinsics.cy : 480.0;
}

}  // namespace

ModuleConfigs makeModuleConfigs(const io::Settings& settings) {
  ModuleConfigs configs;
  configs.intrinsics = settings.camera.intrinsics;
  fillTrackingConfigs(configs, settings);
  fillMappingConfigs(configs, settings);
  fillLoopClosureConfigs(configs, settings);
  fillGlobalBaConfigs(configs, settings);
  configs.asyncLocalBaEnabled = settings.localMapping.asyncLocalBa;
  configs.source = makeSourceConfig(settings);
  configs.prefetchFrames = settings.dataSource.prefetchFrames;
  return configs;
}

mapping::PlaneExtractorConfig makePlaneExtractorConfig(const io::Settings& settings) {
  mapping::PlaneExtractorConfig config;
  config.segmentFirst = settings.optimization.gravityPlaneSegmentation;
  return config;
}

spdlog::level::level_enum parseLogLevel(const std::string& text) {
  if (text == "trace") {
    return spdlog::level::trace;
  }
  if (text == "debug") {
    return spdlog::level::debug;
  }
  if (text == "warn") {
    return spdlog::level::warn;
  }
  if (text == "error") {
    return spdlog::level::err;
  }
  return spdlog::level::info;
}

std::shared_ptr<const features::FeatureExtractor> makeExtractor(
    const std::shared_ptr<const features::FeatureExtractor>& injected,
    const camera::Camera& camera, const features::OrbExtractorConfig& config) {
  if (injected != nullptr) {
    return injected;
  }
  return std::make_shared<features::OrbExtractor>(camera, config);
}

std::unique_ptr<features::LineExtractor> makeLineExtractor(const io::Settings& settings,
                                                           const camera::Camera& camera) {
  if (!settings.tracking.lineChannelEnabled) {
    return nullptr;
  }
  features::LineExtractorConfig config;
  config.enabled = true;
  config.minLengthPixels = settings.tracking.lineMinLengthPixels;
  config.maxSegments = static_cast<std::size_t>(settings.tracking.lineMaxSegments);
  return std::make_unique<features::LineExtractor>(camera, config);
}

optimization::OptimizerConfig makeOptimizerConfig(const io::Settings& settings) {
  optimization::OptimizerConfig config;
  config.maxIterations = settings.optimization.maxIterations;
  config.convergenceThreshold = settings.optimization.convergenceThreshold;
  config.lambdaInitial = settings.optimization.lambdaInitial;
  config.verbose = settings.optimization.verbose;
  config.depthSigmaMeters = settings.optimization.depthSigmaMeters;
  config.depthSigmaRelativeMeters = settings.optimization.depthSigmaRelativeMeters;
  config.depthSigmaQuadraticMeters = settings.optimization.depthSigmaQuadraticMeters;
  config.depthHuberDeltaMeters = settings.optimization.depthHuberMeters;
  config.depthOutlierMeters = settings.optimization.depthOutlierMeters;
  return config;
}

std::shared_ptr<const optimization::Optimizer> makeOptimizer(
    const std::shared_ptr<const optimization::Optimizer>& injected,
    const io::Settings& settings) {
  if (injected != nullptr) {
    return injected;
  }
  return std::make_shared<optimization::G2oOptimizer>(makeOptimizerConfig(settings));
}

}  // namespace sfc_slam::system
