/**
 * @file depth_sampling.cpp
 * @brief 米制深度图单点取样的实现（窗口中位数 + 跳变门限）。
 */

#include "features/depth_sampling.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace sfc_slam::features {
namespace {

/// 深度图必须是米制单通道浮点；与 `io::convertDepthToMeters` 的输出一致。
constexpr int kExpectedDepthType = CV_32F;

}  // namespace

std::optional<double> sampleDepthMeters(const cv::Mat& depthMeters, const Eigen::Vector2d& pixel,
                                        const DepthSampleOptions& options) {
  if (depthMeters.empty() || depthMeters.type() != kExpectedDepthType) {
    return std::nullopt;
  }
  if (!std::isfinite(pixel.x()) || !std::isfinite(pixel.y())) {
    return std::nullopt;
  }
  const auto column = static_cast<int>(std::lround(pixel.x()));
  const auto row = static_cast<int>(std::lround(pixel.y()));
  const int radius = std::max(0, options.radiusPixels);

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

  // 中位数取「上中位」：偶数个样本时取第 n/2 个（0 基），与 2026-12-01 版
  // tracking::detail::robustDepthAt 逐位一致，避免重构本身改变既有轨迹。
  const auto middle = samples.begin() + static_cast<std::ptrdiff_t>(samples.size() / 2);
  std::nth_element(samples.begin(), middle, samples.end());
  const double median = static_cast<double>(*middle);

  if (options.discontinuityMeters > 0.0) {
    const auto [lowest, highest] = std::minmax_element(samples.begin(), samples.end());
    if (static_cast<double>(*highest - *lowest) > options.discontinuityMeters) {
      return std::nullopt;
    }
  }
  return median;
}

}  // namespace sfc_slam::features
