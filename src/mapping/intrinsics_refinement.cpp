/**
 * @file intrinsics_refinement.cpp
 * @brief 焦距缩放的 Gauss-Newton 估计。
 *
 * 观测模型（只放焦距时）：`u = s·fx·(X/Z) + cx`，待估量是标量 s。
 * 雅可比 `du/ds = fx·(X/Z)`，正规方程是 1×1 的标量方程：
 * `Σ w J² · Δs = Σ w J · r`，Δs 直接由除法得到，不需要矩阵分解。
 *
 * 为什么用归一化坐标而不是完整投影：去畸变后的归一化坐标与焦距无关，
 * 于是「焦距错多少」被干净地隔离成一个线性比例问题，不会被畸变参数串扰。
 */
#include "mapping/intrinsics_refinement.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "mapping/local_match.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {
namespace {

/// 焦距缩放比的合理范围：超出这个区间说明估计被离群观测带跑了，直接拒绝。
constexpr double kMinimumScale = 0.5;
constexpr double kMaximumScale = 2.0;
/// 归一化坐标绝对值上限，防除零与病态点。
constexpr double kMinimumNormalizedDepth = 1e-6;

struct Sample {
  double normalizedX = 0.0;
  double normalizedY = 0.0;
  double observedX = 0.0;
  double observedY = 0.0;
  double weight = 1.0;
};

[[nodiscard]] double huberWeight(double residualMagnitude, double delta) {
  if (!(delta > 0.0) || residualMagnitude <= delta) {
    return 1.0;
  }
  return delta / residualMagnitude;
}

/// 收集所有「关键帧能看到、且有像素坐标」的点观测。
[[nodiscard]] std::vector<Sample> collectSamples(const map::Map& map,
                                                 const camera::Camera& camera) {
  std::vector<Sample> samples;
  for (const map::KeyFrame* frame : map.keyFrames()) {
    if (frame == nullptr || frame->isBad()) {
      continue;
    }
    const features::Features& features = frame->features();
    const utils::Mat4& pose = frame->pose();
    const Eigen::Matrix3d rotation = utils::rotationOf(pose);
    const Eigen::Vector3d translation = utils::translationOf(pose);
    for (const map::MapPoint* point : frame->observedMapPoints()) {
      if (point == nullptr || point->isBad()) {
        continue;
      }
      const std::optional<std::size_t> featureIndex = frame->featureIndexOf(point);
      if (!featureIndex.has_value() || *featureIndex >= features.keyPoints.size()) {
        continue;
      }
      const Eigen::Vector3d cameraPoint = rotation.transpose() * (point->position() - translation);
      if (!(cameraPoint.z() > kMinimumNormalizedDepth)) {
        continue;
      }
      Sample sample;
      sample.normalizedX = cameraPoint.x() / cameraPoint.z();
      sample.normalizedY = cameraPoint.y() / cameraPoint.z();
      const Eigen::Vector2d pixel = features.keyPoints[*featureIndex].pixel;
      sample.observedX = pixel.x();
      sample.observedY = pixel.y();
      samples.push_back(sample);
    }
  }
  (void)camera;  // 主点与焦距从结果里取，这里不需要相机对象本身
  return samples;
}

/// 给定缩放比，算加权 Huber 代价与 RMSE。
[[nodiscard]] double evaluate(const std::vector<Sample>& samples,
                              const camera::CameraIntrinsics& intrinsics, double focalScale,
                              double aspectScale, double huberDelta, double* rmseOut) {
  double cost = 0.0;
  double squared = 0.0;
  std::size_t counted = 0;
  for (const Sample& sample : samples) {
    const double predictedX = aspectScale * intrinsics.fx * sample.normalizedX + intrinsics.cx;
    const double predictedY = aspectScale * intrinsics.fy * sample.normalizedY + intrinsics.cy;
    const double residualX = predictedX - sample.observedX;
    const double residualY = predictedY - sample.observedY;
    const double magnitude = std::hypot(residualX, residualY);
    cost += sample.weight * (magnitude <= huberDelta
                                 ? 0.5 * magnitude * magnitude
                                 : huberDelta * (magnitude - 0.5 * huberDelta));
    squared += magnitude * magnitude;
    ++counted;
  }
  if (rmseOut != nullptr) {
    *rmseOut = counted == 0 ? 0.0 : std::sqrt(squared / static_cast<double>(counted));
  }
  return cost;
}

}  // namespace

std::optional<FocalRefinement> refineFocalLength(const camera::Camera& camera, const map::Map& map,
                                                 const FocalRefinementConfig& config) {
  if (config.iterations < 1 || !(config.huberDeltaPixels > 0.0) || config.minObservations == 0) {
    return std::nullopt;
  }
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  const std::vector<Sample> samples = collectSamples(map, camera);
  if (samples.size() < config.minObservations) {
    return std::nullopt;
  }

  FocalRefinement result;
  result.intrinsics = intrinsics;
  result.observations = samples.size();
  double cost = evaluate(samples, intrinsics, 1.0, 1.0, config.huberDeltaPixels,
                         &result.initialRmsePixels);
  result.finalRmsePixels = result.initialRmsePixels;
  if (!(cost > 0.0)) {
    return std::nullopt;  // 残差全零：说明地图是用这组内参精确生成的，无可估
  }

  double focalScale = 1.0;
  double aspectScale = 1.0;
  for (int iteration = 0; iteration < config.iterations; ++iteration) {
    // 一次 Gauss-Newton：按当前残差算加权正规方程，解出缩放比的增量。
    double information = 0.0;
    double gradient = 0.0;
    for (const Sample& sample : samples) {
      const double predictedX = aspectScale * intrinsics.fx * sample.normalizedX + intrinsics.cx;
      const double predictedY = aspectScale * intrinsics.fy * sample.normalizedY + intrinsics.cy;
      const double residualX = sample.observedX - predictedX;
      const double residualY = sample.observedY - predictedY;
      const double magnitude = std::hypot(residualX, residualY);
      const double weight = sample.weight * huberWeight(magnitude, config.huberDeltaPixels);
      if (!(weight > 0.0)) {
        continue;
      }
      // 只沿「统一缩放」方向求导：Δf 同时作用于 fx 与 fy。
      const double jacobianX = intrinsics.fx * sample.normalizedX;
      const double jacobianY = intrinsics.fy * sample.normalizedY;
      information += weight * (jacobianX * jacobianX + jacobianY * jacobianY);
      gradient += weight * (jacobianX * residualX + jacobianY * residualY);
    }
    if (!(information > 0.0)) {
      break;
    }
    const double delta = gradient / information;
    if (!std::isfinite(delta)) {
      break;
    }
    // 阻尼步长：一次最多挪 2%，避免从初值一步跳到荒谬解。
    const double step = std::max(-0.02, std::min(0.02, delta));
    const double candidateScale = aspectScale + step;
    if (candidateScale < kMinimumScale || candidateScale > kMaximumScale) {
      break;
    }
    double candidateRmse = 0.0;
    const double candidateCost =
        evaluate(samples, intrinsics, focalScale, candidateScale, config.huberDeltaPixels,
                 &candidateRmse);
    ++result.iterations;
    if (!(candidateCost < cost)) {
      break;
    }
    cost = candidateCost;
    aspectScale = candidateScale;
    focalScale = candidateScale;
    result.finalRmsePixels = candidateRmse;
    if (std::abs(step) < 1e-7) {
      break;
    }
  }

  result.focalScale = focalScale;
  result.aspectScale = config.refineAspect ? aspectScale : focalScale;
  result.intrinsics.fx = intrinsics.fx * result.aspectScale;
  result.intrinsics.fy = intrinsics.fy * result.aspectScale;
  result.intrinsics.cx = intrinsics.cx;
  result.intrinsics.cy = intrinsics.cy;
  return result;
}

}  // namespace sfc_slam::mapping
