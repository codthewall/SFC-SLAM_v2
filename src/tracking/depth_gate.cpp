/**
 * @file depth_gate.cpp
 * @brief 深度一致性判据的实现（邻域中位数取值 + 绝对/相对容差比较）。
 */

#include "tracking/depth_gate.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace sfc_slam::tracking::detail {
namespace {

/// 深度图必须是米制单通道浮点；与 io::convertDepthToMeters 的输出一致。
constexpr int kExpectedDepthType = CV_32F;

}  // namespace

std::optional<double> robustDepthAt(const cv::Mat& depthMeters, const Eigen::Vector2d& pixel,
                                    int radiusPixels) {
  if (depthMeters.empty() || depthMeters.type() != kExpectedDepthType) {
    return std::nullopt;
  }
  if (!std::isfinite(pixel.x()) || !std::isfinite(pixel.y())) {
    return std::nullopt;
  }
  const auto column = static_cast<int>(std::lround(pixel.x()));
  const auto row = static_cast<int>(std::lround(pixel.y()));
  const int radius = std::max(0, radiusPixels);

  std::vector<float> samples;
  samples.reserve(static_cast<std::size_t>((2 * radius + 1) * (2 * radius + 1)));
  for (int r = row - radius; r <= row + radius; ++r) {
    if (r < 0 || r >= depthMeters.rows) {
      continue;
    }
    for (int c = column - radius; c <= column + radius; ++c) {
      if (c < 0 || c >= depthMeters.cols) {
        continue;
      }
      const float value = depthMeters.at<float>(r, c);
      if (std::isfinite(value) && value > 0.0f) {
        samples.push_back(value);
      }
    }
  }
  if (samples.empty()) {
    return std::nullopt;
  }
  const auto middle = samples.begin() + static_cast<std::ptrdiff_t>(samples.size() / 2);
  std::nth_element(samples.begin(), middle, samples.end());
  return static_cast<double>(*middle);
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
