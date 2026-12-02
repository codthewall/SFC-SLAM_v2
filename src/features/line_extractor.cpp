/**
 * @file line_extractor.cpp
 * @brief LSD 线段提取的实现：检测 → 长度筛选 → 端点去畸变 → 截断。
 *
 * 顺序上的两个取舍：
 * 1. **先按长度筛再算射线**：去畸变是一次牛顿迭代，对每帧上百条线段各算两次
 *    是白白浪费；长度不够的线段本来就要丢。
 * 2. **端点先去畸变再判边界**：`Camera::unproject` 对落在畸变有效域外的像素返回
 *    nullopt，这比「按图像矩形判边界」严格得多——TUM fr1 的 k2 让有效域实际
 *    比图像小一圈，只看矩形会放进无法反投影的端点。
 */

#include "features/line_extractor.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace sfc_slam::features {

namespace {

/// 校验配置，非法参数抛 std::invalid_argument 并说明原因。
void validateConfig(const LineExtractorConfig& config) {
  if (!(config.minLengthPixels > 0.0)) {
    throw std::invalid_argument("LineExtractor: minLengthPixels 必须为正，当前 " +
                                std::to_string(config.minLengthPixels));
  }
  if (config.maxSegments == 0) {
    throw std::invalid_argument("LineExtractor: maxSegments 必须大于 0");
  }
  if (!(config.lsdScale > 0.0)) {
    throw std::invalid_argument("LineExtractor: lsdScale 必须为正，当前 " +
                                std::to_string(config.lsdScale));
  }
  if (!(config.lsdSigmaScale > 0.0)) {
    throw std::invalid_argument("LineExtractor: lsdSigmaScale 必须为正，当前 " +
                                std::to_string(config.lsdSigmaScale));
  }
  if (!(config.lsdAngleToleranceDeg > 0.0) || config.lsdAngleToleranceDeg >= 180.0) {
    throw std::invalid_argument("LineExtractor: lsdAngleToleranceDeg 必须落在 (0, 180) 度");
  }
  if (config.lsdQuantError <= 0.0) {
    throw std::invalid_argument("LineExtractor: lsdQuantError 必须为正，当前 " +
                                std::to_string(config.lsdQuantError));
  }
  if (config.edgeMarginPixels < 0) {
    throw std::invalid_argument("LineExtractor: edgeMarginPixels 不能为负");
  }
}

/// 三通道转灰度、单通道原样返回；其它通道数返回空矩阵。
cv::Mat toGray(const cv::Mat& image) {
  if (image.empty()) {
    return {};
  }
  if (image.channels() == 1) {
    return image;
  }
  if (image.channels() == 3) {
    cv::Mat gray;
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    return gray;
  }
  return {};
}

/**
 * @brief 端点是否可用：落在图像内且能去畸变。
 *
 * 两个条件都要：`unproject` 只管畸变有效域，不管图像矩形；
 * 图像矩形也不保证畸变可逆。
 */
bool usableEndpoint(const camera::Camera& camera, const Eigen::Vector2d& pixel,
                    const cv::Size& size, int margin) {
  if (pixel.x() < static_cast<double>(margin) ||
      pixel.y() < static_cast<double>(margin) ||
      pixel.x() > static_cast<double>(size.width - 1 - margin) ||
      pixel.y() > static_cast<double>(size.height - 1 - margin)) {
    return false;
  }
  return camera.unproject(pixel).has_value();
}

}  // namespace

Eigen::Vector2d LineSegment::direction() const {
  const Pixel delta = endPixel - startPixel;
  const double norm = delta.norm();
  if (!(norm > 1e-12)) {
    return Pixel(1.0, 0.0);
  }
  return delta / norm;
}

LineExtractor::LineExtractor(const camera::Camera& camera, LineExtractorConfig config)
    : mCamera(camera), mConfig(config) {
  validateConfig(mConfig);
}

LineFeatures LineExtractor::extract(const cv::Mat& image) const {
  if (!mConfig.enabled) {
    // 关闭时不构造 LSD、不碰图像：关掉这条通道的开销必须是零，
    // 否则「默认关」就等于给所有既有探针加了一笔不明不白的耗时。
    return {};
  }

  const cv::Mat gray = toGray(image);
  if (gray.empty() || gray.type() != CV_8UC1) {
    return {};
  }

  // 参数顺序必须按 OpenCV 的签名：
  //   createLineSegmentDetector(refine, scale, sigma_scale, quant, ang_th, log_eps, density_th, n_bins)
  // 第 4 个是 quant（量化误差，像素），第 5 个才是 ang_th（角度容差，度）。
  // 这两个传反会让 ang_th 变成 2°，LSD 一条线都检不出来。
  cv::Ptr<cv::LineSegmentDetector> detector = cv::createLineSegmentDetector(
      cv::LSD_REFINE_STD, mConfig.lsdScale, mConfig.lsdSigmaScale, mConfig.lsdQuantError,
      mConfig.lsdAngleToleranceDeg);
  if (!detector) {
    return {};
  }

  std::vector<cv::Vec4f> detected;
  detector->detect(gray, detected);

  std::vector<std::pair<double, std::size_t>> byLength;
  byLength.reserve(detected.size());
  for (std::size_t index = 0; index < detected.size(); ++index) {
    const cv::Vec4f& line = detected[index];
    const Eigen::Vector2d start(line[0], line[1]);
    const Eigen::Vector2d end(line[2], line[3]);
    const double length = (end - start).norm();
    if (length < mConfig.minLengthPixels) {
      continue;
    }
    byLength.emplace_back(length, index);
  }

  // 长度降序：长线段的方向估计更稳、端点的深度也更可信，先留它们。
  // 相等长度时按检测顺序，保证同一帧两跑结果一致（确定性）。
  std::stable_sort(byLength.begin(), byLength.end(),
                   [](const auto& lhs, const auto& rhs) { return lhs.first > rhs.first; });

  LineFeatures result;
  result.segments.reserve(std::min(byLength.size(), mConfig.maxSegments));
  for (const auto& [length, index] : byLength) {
    if (result.segments.size() >= mConfig.maxSegments) {
      break;
    }
    const cv::Vec4f& line = detected[index];
    const Eigen::Vector2d startPixel(line[0], line[1]);
    const Eigen::Vector2d endPixel(line[2], line[3]);
    if (!usableEndpoint(mCamera, startPixel, gray.size(), mConfig.edgeMarginPixels) ||
        !usableEndpoint(mCamera, endPixel, gray.size(), mConfig.edgeMarginPixels)) {
      continue;
    }
    const std::optional<camera::Point3> startBearing = mCamera.unproject(startPixel);
    const std::optional<camera::Point3> endBearing = mCamera.unproject(endPixel);
    if (!startBearing.has_value() || !endBearing.has_value()) {
      continue;
    }
    LineSegment segment;
    segment.startPixel = startPixel;
    segment.endPixel = endPixel;
    segment.startBearing = startBearing.value();
    segment.endBearing = endBearing.value();
    segment.lengthPixels = length;
    result.segments.push_back(segment);
  }
  return result;
}

}  // namespace sfc_slam::features
