#include "io/frame.h"

#include <opencv2/imgproc.hpp>

#include <stdexcept>
#include <string>

namespace sfc_slam::io {

namespace {

/// 把任意单通道类型统一成 CV_32F，但保持「原始量化值」语义，不做尺度换算。
cv::Mat toFloatSingleChannel(const cv::Mat& source) {
  cv::Mat converted;
  source.convertTo(converted, CV_32F);
  return converted;
}

}  // namespace

cv::Mat convertDepthToMeters(const cv::Mat& rawDepth, double depthScale, double depthMin,
                             double depthMax, double scaleCorrection) {
  if (!(depthScale > 0.0)) {
    throw std::invalid_argument("convertDepthToMeters: depthScale 必须为正，实际为 " +
                                std::to_string(depthScale));
  }
  if (!(scaleCorrection > 0.0)) {
    throw std::invalid_argument("convertDepthToMeters: scaleCorrection 必须为正，实际为 " +
                                std::to_string(scaleCorrection));
  }
  if (!(depthMax > depthMin)) {
    throw std::invalid_argument("convertDepthToMeters: depthMax (" + std::to_string(depthMax) +
                                ") 必须大于 depthMin (" + std::to_string(depthMin) + ")");
  }
  if (rawDepth.empty()) {
    return cv::Mat();
  }
  if (rawDepth.channels() != 1) {
    throw std::invalid_argument("convertDepthToMeters: 深度图必须是单通道，实际通道数为 " +
                                std::to_string(rawDepth.channels()));
  }

  cv::Mat meters = toFloatSingleChannel(rawDepth);
  // 浮点输入按约定已是米制；整型输入才是量化值，需要除以 depthScale。
  const bool alreadyMeters = rawDepth.depth() == CV_32F || rawDepth.depth() == CV_64F;

  // 一次性扫完：换算、判范围、无效值置 0。
  //
  // 刻意在 double 里做除法和范围比较，而不是 `meters /= scale` 加 float 比较：
  // OpenCV 的 `operator/=(double)` 内部可能换算成「乘倒数」，500/5000 那样恰好落在
  // 边界上的值会因倒数不精确而掉到 float(0.1) 之下，于是量程下限的那一圈像素
  // 被静默裁成无效——这类误差在轨迹上只表现为「边缘特征莫名变少」。
  const double scale = alreadyMeters ? 1.0 : depthScale;
  for (int row = 0; row < meters.rows; ++row) {
    float* line = meters.ptr<float>(row);
    for (int column = 0; column < meters.cols; ++column) {
      const double value = static_cast<double>(line[column]) / scale * scaleCorrection;
      const bool valid = value >= depthMin && value <= depthMax;
      line[column] = valid ? static_cast<float>(value) : 0.0F;
    }
  }

  return meters;
}

}  // namespace sfc_slam::io
