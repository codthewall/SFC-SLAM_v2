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
/// 局部优化与三角化共同使用的共视邻域上限。
constexpr std::size_t kDefaultMaxCovisibleKeyFrames = 10;
/// 连续多少帧失败判定丢失。
constexpr int kDefaultLostAfterFailures = 3;
/// 冗余关键帧判定里「该点被充分观测」的默认门槛。
constexpr std::size_t kMinimumRedundantObservations = 3;
/// 局部 BA 的最低观测次数下限：单目三角化的点只有 1 次观测时沿射线无约束，
/// BA 会把它推到任意远处。
constexpr int kMinimumBaObservations = 2;
/// 剔除段的最低观测次数下限。RGB-D 的深度点由实测深度钉住位置，只被一个关键帧
/// 观测也是合法的；只有观测数归零（唯一观测它的关键帧被剔除）才真的失去支撑。
/// 与 BA 的门槛分开，是因为两者关心的事不同：BA 要「可优化的约束」，剔除要「还活着」。
constexpr int kMinimumCullingObservations = 1;
/// 局部融合的搜索半径（像素）。
///
/// 融合只靠几何、不比描述子，半径越大越容易把邻近的另一个点挂上来，而错挂之后
/// BA 也纠不回来。80 帧快检取 4 与 8 对比过：RPE 平移 RMSE 0.011737 -> 0.011404
/// （-2.8%）且旋转变差（0.5509° -> 0.5853°），半径不是杠杆，保守地留在 4。
constexpr double kLocalFuseRadiusPixels = 4.0;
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

/// 闭环检测的默认参数。数值集中在配置层，不在检测器里藏魔法数。
///
/// 保守取向：minInliers 与 minInlierRatio 都比跟踪的门槛高，因为一次误闭环
/// 会把整张地图拧向错误方向，而漏检只是继续漂移（还能靠下一帧再试）。
constexpr std::size_t kLoopMinInliers = 15;
constexpr double kLoopMinInlierRatio = 0.20;
constexpr std::size_t kLoopMinCorrespondences = 15;
constexpr std::uint64_t kLoopMinKeyFrameGap = 15;
constexpr double kLoopRatioTest = 0.90;
constexpr int kLoopMaxHammingDistance = 80;
constexpr double kLoopCandidateRadiusMeters = 1.0;
constexpr double kLoopMinDriftMeters = 0.03;

io::TumRgbdSourceConfig makeSourceConfig(const io::Settings& settings) {
  io::TumRgbdSourceConfig config;
  config.datasetPath = settings.dataSource.datasetPath;
  config.associationsFile = settings.dataSource.associationsFile;
  config.depthScale = settings.camera.depthScale;
  config.depthMin = settings.camera.depthMin;
  config.depthMax = settings.camera.depthMax;
  config.throttle = settings.dataSource.throttle;
  return config;
}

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
}

/// 建图侧的配置（三角化、局部 BA、剔除）。
void fillMappingConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.localMapper.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localMapper.maxHammingDistance = settings.featureMatcher.maxHammingDistance;
  configs.localMapper.useMeasuredDepth = settings.localMapping.useMeasuredDepth;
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
  configs.localBa.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localBa.minObservationsPerPoint = baMinObservations;

  configs.localFuse.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localFuse.searchRadiusPixels = kLocalFuseRadiusPixels;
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
void fillLoopClosureConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.loopDetector.maxHammingDistance = kLoopMaxHammingDistance;
  configs.loopDetector.ratioTest = kLoopRatioTest;
  configs.loopDetector.maxCandidateDistanceMeters = kLoopCandidateRadiusMeters;
  configs.loopDetector.minDriftMeters = kLoopMinDriftMeters;
  configs.loopDetector.minInliers = kLoopMinInliers;
  configs.loopDetector.minInlierRatio = kLoopMinInlierRatio;
  configs.loopDetector.minCorrespondences = kLoopMinCorrespondences;
  configs.loopDetector.minKeyFrameGap = kLoopMinKeyFrameGap;
  configs.poseGraph = makeOptimizerConfig(settings);
}

}  // namespace

ModuleConfigs makeModuleConfigs(const io::Settings& settings) {
  ModuleConfigs configs;
  configs.intrinsics = settings.camera.intrinsics;
  fillTrackingConfigs(configs, settings);
  fillMappingConfigs(configs, settings);
  fillLoopClosureConfigs(configs, settings);
  configs.source = makeSourceConfig(settings);
  return configs;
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

optimization::OptimizerConfig makeOptimizerConfig(const io::Settings& settings) {
  optimization::OptimizerConfig config;
  config.maxIterations = settings.optimization.maxIterations;
  config.convergenceThreshold = settings.optimization.convergenceThreshold;
  config.lambdaInitial = settings.optimization.lambdaInitial;
  config.verbose = settings.optimization.verbose;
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
