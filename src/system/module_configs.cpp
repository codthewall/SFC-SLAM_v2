/**
 * @file module_configs.cpp
 * @brief 配置投影的实现。只做数值搬运与跨模块一致性约束，不建任何运行时对象。
 */

#include "system/module_configs.h"

#include <algorithm>
#include <cstddef>

#include "optimization/g2o_optimizer.h"

namespace sfc_slam::system {

namespace {

/// 首帧初始化的最少地图点数（与 ORB 特征数、TUM 深度有效率相容）。
constexpr std::size_t kDefaultMinMapPoints = 100;
/// 局部优化与三角化共同使用的共视邻域上限。
constexpr std::size_t kDefaultMaxCovisibleKeyFrames = 10;
/// 连续多少帧失败判定丢失。
constexpr int kDefaultLostAfterFailures = 3;
/// 冗余关键帧判定里「该点被充分观测」的默认门槛。
constexpr std::size_t kMinimumRedundantObservations = 3;
/// 一个地图点算「合格」的最低观测次数：1 次观测沿射线无约束。
constexpr int kMinimumPointObservations = 2;
/// 局部融合的搜索半径（像素）。取得很小是刻意的：融合只靠几何、不比描述子，
/// 半径一大就会把邻近的另一个点挂上来，BA 之后位置再也纠不回来。
constexpr double kLocalFuseRadiusPixels = 4.0;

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
}

/// 建图侧的配置（三角化、局部 BA、剔除）。
void fillMappingConfigs(ModuleConfigs& configs, const io::Settings& settings) {
  configs.localMapper.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localMapper.maxHammingDistance = settings.featureMatcher.maxHammingDistance;
  configs.localMapper.triangulation.minParallaxDegrees = settings.localMapping.minParallaxDeg;
  configs.localMapper.triangulation.maxReprojectionErrorPixels =
      settings.localMapping.maxReprojectionError;
  configs.localMapper.triangulation.minDepthMeters = settings.camera.depthMin;
  configs.localMapper.triangulation.maxDepthMeters = settings.camera.depthMax;

  // 一次观测的点沿射线没有约束，BA 会把它推到任意远处；这里与剔除保持同一门槛。
  const std::size_t minObservations = static_cast<std::size_t>(
      std::max(settings.localMapping.minObservations, kMinimumPointObservations));
  configs.localBa.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localBa.minObservationsPerPoint = minObservations;

  configs.localFuse.maxCovisibleKeyFrames = kDefaultMaxCovisibleKeyFrames;
  configs.localFuse.searchRadiusPixels = kLocalFuseRadiusPixels;
  configs.localFuse.minDepthMeters = settings.camera.depthMin;

  configs.culling.minObservationsPerPoint = minObservations;
  configs.culling.redundantKeyFrameRatio = settings.localMapping.redundantKeyFrameRatio;
  // 必须严格大于「一个点算合格」的门槛，否则每个被保留的点都算「充分观测」，
  // 冗余比例恒为 1，所有非当前帧都会被摘掉。
  configs.culling.redundantObservationThreshold =
      std::max(kMinimumRedundantObservations, minObservations + 1);
}

}  // namespace

ModuleConfigs makeModuleConfigs(const io::Settings& settings) {
  ModuleConfigs configs;
  configs.intrinsics = settings.camera.intrinsics;
  fillTrackingConfigs(configs, settings);
  fillMappingConfigs(configs, settings);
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

std::shared_ptr<const optimization::Optimizer> makeOptimizer(
    const std::shared_ptr<const optimization::Optimizer>& injected,
    const io::Settings& settings) {
  if (injected != nullptr) {
    return injected;
  }
  optimization::OptimizerConfig config;
  config.maxIterations = settings.optimization.maxIterations;
  config.convergenceThreshold = settings.optimization.convergenceThreshold;
  config.lambdaInitial = settings.optimization.lambdaInitial;
  config.verbose = settings.optimization.verbose;
  return std::make_shared<optimization::G2oOptimizer>(config);
}

}  // namespace sfc_slam::system
