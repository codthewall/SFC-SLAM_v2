/**
 * @file world_line.cpp
 * @brief 三维线段的抬升与投影实现。
 *
 * 这里的每一步都在避免「造测量」：缺深度就丢、出界就丢、深度非正就丢。
 * 前端已经有 55.9% 的点只有一次观测（T1 分桶），再往约束里掺入伪测量
 * 只会让 BA 把误差拟合得更平滑、而不是更准。
 */

#include "features/world_line.h"

#include <cmath>

#include <opencv2/core.hpp>

namespace sfc_slam::features {

namespace {

/// 深度必须是有限正数；0 与 NaN 都是「没有测量」。
[[nodiscard]] bool isValidDepth(float value) {
  return std::isfinite(value) && value > 0.0f;
}

}  // namespace

std::optional<double> depthAtPixel(const cv::Mat& depthMeters, const Eigen::Vector2d& pixel) {
  if (depthMeters.empty() || depthMeters.type() != CV_32FC1) {
    return std::nullopt;
  }
  const int column = static_cast<int>(std::lround(pixel.x()));
  const int row = static_cast<int>(std::lround(pixel.y()));
  if (column < 0 || row < 0 || column >= depthMeters.cols || row >= depthMeters.rows) {
    return std::nullopt;
  }
  const float value = depthMeters.at<float>(row, column);
  if (!isValidDepth(value)) {
    return std::nullopt;
  }
  return static_cast<double>(value);
}

std::vector<WorldLine> liftLinesToWorld(const std::vector<LineSegment>& segments,
                                        const cv::Mat& depthMeters, const camera::Camera& camera,
                                        const utils::Mat4& pose) {
  (void)camera;  // 端点射线在提取阶段已经算好，这里不需要再反投影。
  std::vector<WorldLine> lines;
  if (depthMeters.empty()) {
    return lines;
  }
  lines.reserve(segments.size());

  const Eigen::Matrix3d rotation = utils::rotationOf(pose);
  const Eigen::Vector3d translation = utils::translationOf(pose);

  for (const LineSegment& segment : segments) {
    const std::optional<double> startDepth = depthAtPixel(depthMeters, segment.startPixel);
    if (!startDepth.has_value()) {
      continue;
    }
    const std::optional<double> endDepth = depthAtPixel(depthMeters, segment.endPixel);
    if (!endDepth.has_value()) {
      continue;
    }

    WorldLine line;
    line.startWorld = rotation * (segment.startBearing * *startDepth) + translation;
    line.endWorld = rotation * (segment.endBearing * *endDepth) + translation;
    if (!line.startWorld.allFinite() || !line.endWorld.allFinite()) {
      continue;
    }
    // 解释平面法向：两条端点射线的叉积经旋转搬到世界系。它与深度无关——
    // 这正是位姿精化该用的量，端点只在这个法向建不出来时才需要。
    const Eigen::Vector3d normalCamera = segment.startBearing.cross(segment.endBearing);
    const double normalNorm = normalCamera.norm();
    if (!(normalNorm > 1e-9)) {
      continue;  // 两条射线共线：线段退化成一个点，没有平面可言
    }
    line.normalWorld = rotation * (normalCamera / normalNorm);
    lines.push_back(line);
  }
  return lines;
}

std::optional<ProjectedLine> projectWorldLine(const camera::Camera& camera, const utils::Mat4& pose,
                                              const WorldLine& line) {
  const Eigen::Matrix3d rotation = utils::rotationOf(pose);
  const Eigen::Vector3d translation = utils::translationOf(pose);

  const Eigen::Vector3d startCamera = rotation.transpose() * (line.startWorld - translation);
  const Eigen::Vector3d endCamera = rotation.transpose() * (line.endWorld - translation);

  // 端点跑到相机背后：camera.project 会返回 nullopt，但先判一次更省事，
  // 也让「为什么丢」在代码里是显式的。
  if (!(startCamera.z() > 0.0) || !(endCamera.z() > 0.0)) {
    return std::nullopt;
  }

  const std::optional<camera::Pixel> startPixel = camera.project(startCamera);
  const std::optional<camera::Pixel> endPixel = camera.project(endCamera);
  if (!startPixel.has_value() || !endPixel.has_value()) {
    return std::nullopt;
  }
  if (!camera.isInsideImage(*startPixel) || !camera.isInsideImage(*endPixel)) {
    return std::nullopt;
  }

  ProjectedLine projected;
  projected.startPixel = *startPixel;
  projected.endPixel = *endPixel;
  return projected;
}

}  // namespace sfc_slam::features
