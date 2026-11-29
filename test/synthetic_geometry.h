#pragma once

/**
 * @file synthetic_geometry.h
 * @brief 优化器测试用的合成几何工具：无畸变相机、位姿拼装、投影、误差度量。
 *
 * 为什么单独抽一个头文件：`test_reprojection_edge.cpp`（雅可比对拍）与
 * `test_optimizer.cpp`（位姿/BA 恢复）必须共用同一套相机参数与位姿生成方式，
 * 否则两边对「1 像素」的理解不同，阈值就没法互相参照。
 *
 * 刻意使用**零畸变**内参：单测要验证的是优化器本身，
 * 把畸变耦合进来会让「位姿差 1e-3 到底是优化没收敛还是去畸变有偏差」无法分辨。
 * 畸变路径由 test_camera.cpp 单独覆盖。
 */

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <optional>
#include <string>
#include <variant>

#include "camera/pinhole_rgbd_camera.h"
#include "optimization/optimizer.h"
#include "utils/se3.h"

namespace sfc_slam::test {

/// TUM freiburg1 的真实内参，fx != fy 正是必须自写重投影边的原因。
inline camera::CameraIntrinsics tumIntrinsics() {
  camera::CameraIntrinsics intrinsics;
  intrinsics.fx = 517.3;
  intrinsics.fy = 516.5;
  intrinsics.cx = 318.6;
  intrinsics.cy = 255.3;
  intrinsics.k1 = 0.0;
  intrinsics.k2 = 0.0;
  intrinsics.p1 = 0.0;
  intrinsics.p2 = 0.0;
  intrinsics.k3 = 0.0;
  intrinsics.width = 640;
  intrinsics.height = 480;
  return intrinsics;
}

inline camera::PinholeRgbdCamera makeCamera() {
  return camera::PinholeRgbdCamera(tumIntrinsics());
}

/// 由欧拉角（弧度）与平移拼出 T_world_camera。
inline utils::Mat4 makePose(double roll, double pitch, double yaw,
                            const Eigen::Vector3d& translation) {
  const Eigen::AngleAxisd aboutX(roll, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd aboutY(pitch, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd aboutZ(yaw, Eigen::Vector3d::UnitZ());
  const Eigen::Matrix3d rotation = (aboutZ * aboutY * aboutX).toRotationMatrix();
  return utils::makeTransform(rotation, translation);
}

/// 给定相机坐标系下的点，换算成世界坐标（X_w = T_world_camera * X_c）。
inline Eigen::Vector3d toWorld(const utils::Mat4& pose, const Eigen::Vector3d& pointCamera) {
  return utils::rotationOf(pose) * pointCamera + utils::translationOf(pose);
}

/// 给定世界点，换算成相机坐标系（X_c = R^T * (X_w - t)）。
/// 注意方向：项目位姿是 T_world_camera，所以世界→相机要取逆，
/// 直接写 R*X_w+t 会把两个方向混起来，而这种错误只表现为「优化完全不收敛」。
inline Eigen::Vector3d toCamera(const utils::Mat4& pose, const Eigen::Vector3d& pointWorld) {
  return utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
}

/// 世界点投影成像素；投影失败（在相机后方或出图）返回空。
inline std::optional<Eigen::Vector2d> projectPixel(const camera::Camera& camera,
                                                  const utils::Mat4& pose,
                                                  const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d pointCamera = toCamera(pose, pointWorld);
  const std::optional<camera::Pixel> pixel = camera.project(pointCamera);
  if (!pixel.has_value()) {
    return std::nullopt;
  }
  return Eigen::Vector2d(pixel->x(), pixel->y());
}

/// 两个位姿平移部分的欧氏距离（米）。
inline double translationError(const utils::Mat4& expected, const utils::Mat4& actual) {
  return (utils::translationOf(expected) - utils::translationOf(actual)).norm();
}

/// 两个位姿旋转部分的夹角（弧度）。
///
/// 刻意用 `AngleAxisd` 而不是 `acos((trace-1)/2)`：后者在夹角趋近 0 时导数发散，
/// 双精度下 trace 的 1e-16 量级舍入会被放大成约 1e-8 弧度，于是
/// 「优化其实已经收敛到机器精度」也会被误判成没收敛。AngleAxisd 内部走
/// `atan2`，在单位旋转附近稳定。
inline double rotationError(const utils::Mat4& expected, const utils::Mat4& actual) {
  const Eigen::Matrix3d delta = utils::rotationOf(expected).transpose() * utils::rotationOf(actual);
  return Eigen::AngleAxisd(delta).angle();
}

/// 把 variant 结果转成 optional，方便 ASSERT 后直接取值。
inline std::optional<utils::Mat4> poseOf(const optimization::PoseOutcome& outcome) {
  if (std::holds_alternative<utils::Mat4>(outcome)) {
    return std::get<utils::Mat4>(outcome);
  }
  return std::nullopt;
}

inline std::optional<optimization::OptimizationResult> resultOf(
    const optimization::BaOutcome& outcome) {
  if (std::holds_alternative<optimization::OptimizationResult>(outcome)) {
    return std::get<optimization::OptimizationResult>(outcome);
  }
  return std::nullopt;
}

/// 失败时把错误码与消息拼成可读文本，好让 ASSERT 的输出直接说明问题。
inline std::string poseErrorText(const optimization::PoseOutcome& outcome) {
  if (std::holds_alternative<optimization::OptimizationError>(outcome)) {
    return std::get<optimization::OptimizationError>(outcome).describe();
  }
  return "成功";
}

inline std::string baErrorText(const optimization::BaOutcome& outcome) {
  if (std::holds_alternative<optimization::OptimizationError>(outcome)) {
    return std::get<optimization::OptimizationError>(outcome).describe();
  }
  return "成功";
}

}  // namespace sfc_slam::test
