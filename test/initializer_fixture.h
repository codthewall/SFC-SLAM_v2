#pragma once

/**
 * @file initializer_fixture.h
 * @brief 初始化测试共用的合成帧构造与结果取值工具。
 *
 * 为什么抽出来：反投影正确性（test_initializer.cpp）与跳过/失败策略
 * （test_initializer_errors.cpp）必须用同一套「像素 → 深度 → 期望坐标」的构造，
 * 否则两边对「一个可用点」的定义不同，跳过计数就没法互相印证。
 *
 * 关于 `bearing`：它是提取阶段填好的去畸变归一化射线。测试里直接向相机要
 * （`camera.unproject`），而不是手抄 (u-cx)/fx —— 后者会把「生产代码算错」
 * 和「测试自己算错」混在一起，而这种耦合是测试最容易失效的地方。
 * 期望坐标另用解析式独立算（`expectedCameraPoint`），两条路径互不依赖。
 */

#include <cmath>
#include <cstddef>
#include <optional>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "tracking/initializer.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// 一帧可控输入：像素位置与深度值都能精确指定。
struct InitializerRig {
  cv::Mat depth;
  features::Features features;
  utils::Mat4 pose = utils::identityTransform();
};

/**
 * @brief 按 (像素, 深度米制值) 列表造一帧。
 *
 * 前景像素写深度，其余保持 0（等价于传感器无回波）——这正是「深度缺失区域」
 * 要验证的输入形态。
 */
inline InitializerRig makeInitializerRig(const camera::Camera& camera,
                                         const std::vector<Eigen::Vector2d>& pixels,
                                         const std::vector<double>& depths) {
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  InitializerRig rig;
  rig.depth = cv::Mat::zeros(intrinsics.height, intrinsics.width, CV_32FC1);

  for (std::size_t index = 0; index < pixels.size(); ++index) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = pixels[index];
    const std::optional<camera::Point3> ray = camera.unproject(pixels[index]);
    if (ray.has_value()) {
      keyPoint.bearing = *ray;
    }
    rig.features.keyPoints.push_back(keyPoint);

    const int column = static_cast<int>(std::lround(pixels[index].x()));
    const int row = static_cast<int>(std::lround(pixels[index].y()));
    if (column >= 0 && row >= 0 && column < intrinsics.width && row < intrinsics.height) {
      rig.depth.at<float>(row, column) = static_cast<float>(depths[index]);
    }
  }
  rig.features.descriptors =
      cv::Mat(static_cast<int>(rig.features.keyPoints.size()), 32, CV_8U, cv::Scalar(0));
  return rig;
}

/// 零畸变下像素 + 深度 Z 的解析相机系坐标（与生产代码的实现路径独立）。
inline Eigen::Vector3d expectedCameraPoint(const camera::CameraIntrinsics& intrinsics,
                                           const Eigen::Vector2d& pixel, double depth) {
  return Eigen::Vector3d((pixel.x() - intrinsics.cx) / intrinsics.fx * depth,
                         (pixel.y() - intrinsics.cy) / intrinsics.fy * depth, depth);
}

/// 把 variant 结果转成 optional；命名带 initialization 前缀以区别于优化器那组的同名工具。
inline std::optional<tracking::InitializationError> initializationErrorOf(
    const tracking::InitializationOutcome& outcome) {
  if (std::holds_alternative<tracking::InitializationError>(outcome)) {
    return std::get<tracking::InitializationError>(outcome);
  }
  return std::nullopt;
}

inline std::optional<tracking::InitializationResult> initializationResultOf(
    const tracking::InitializationOutcome& outcome) {
  if (std::holds_alternative<tracking::InitializationResult>(outcome)) {
    return std::get<tracking::InitializationResult>(outcome);
  }
  return std::nullopt;
}

/// 居中区域的一撮像素，全部落在 640x480 图像内。
inline std::vector<Eigen::Vector2d> centeredPixels(std::size_t count) {
  std::vector<Eigen::Vector2d> pixels;
  pixels.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double column = 200.0 + 4.0 * static_cast<double>(index % 60);
    const double row = 180.0 + 3.0 * static_cast<double>(index / 60);
    pixels.emplace_back(column, row);
  }
  return pixels;
}

/// 只要求 1 个点的宽松配置：把「点数不足」从正常路径的测试里排除掉。
inline tracking::InitializerConfig lenientInitializerConfig() {
  tracking::InitializerConfig config;
  config.minMapPoints = 1;
  return config;
}

}  // namespace sfc_slam::test
