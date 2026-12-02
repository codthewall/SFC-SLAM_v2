/**
 * @file depth_gate.cpp
 * @brief 深度一致性判据的实现（邻域中位数取值 + 绝对/相对容差比较）。
 */

#include "tracking/depth_gate.h"

#include <cmath>

#include "features/depth_sampling.h"

namespace sfc_slam::tracking::detail {

std::optional<double> robustDepthAt(const cv::Mat& depthMeters, const Eigen::Vector2d& pixel,
                                    int radiusPixels) {
  // 取样语义统一在 features/depth_sampling；这里只把「意图」翻成参数：
  // 跟踪要的是「这个位置大概有多远」，所以给的是邻域半径而不是单像素。
  features::DepthSampleOptions options;
  options.radiusPixels = radiusPixels;
  return features::sampleDepthMeters(depthMeters, pixel, options);
}

bool depthAgrees(double measuredMeters, double predictedMeters, const DepthGateConfig& config) {
  if (!std::isfinite(measuredMeters) || !std::isfinite(predictedMeters)) {
    return false;
  }
  if (!(predictedMeters > 0.0) || !(measuredMeters > 0.0)) {
    return false;
  }
  const double tolerance =
      std::max(0.0, config.absoluteMeters) + std::max(0.0, config.relativeFraction) * predictedMeters;
  return std::abs(measuredMeters - predictedMeters) <= tolerance;
}

}  // namespace sfc_slam::tracking::detail
