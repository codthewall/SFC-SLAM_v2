#pragma once

/**
 * @file se3.h
 * @brief SE3 / SO3 刚体变换与李代数工具。
 *
 * 约定（全项目统一，不可在别处另行定义）：
 * - 旋转用 Eigen::Matrix3d 或 Eigen::Quaterniond 表达，平移用 Eigen::Vector3d。
 * - 位姿用 Sophus 风格的 4x4 齐次矩阵 Eigen::Matrix4d，或 (R, t) 对。
 * - 李代数 se3 用 Eigen::Matrix<double, 6, 1>，前三维为平移、后三维为旋转。
 * - 世界坐标系为右手系，长度单位为米。
 *
 * 本文件目前只放类型别名与极小工具函数，具体算法在 P1 步骤 1.1 补齐。
 */

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace sfc_slam::utils {

/// 3D 向量（世界坐标 / 相机坐标 / 平移）。
using Vec3 = Eigen::Vector3d;

/// 3x3 旋转矩阵。
using Mat3 = Eigen::Matrix3d;

/// 4x4 齐次变换矩阵。
using Mat4 = Eigen::Matrix4d;

/// 四元数（xyzw 内部存储，Eigen 默认）。
using Quat = Eigen::Quaterniond;

/// se3 李代数向量：前三维平移，后三维旋转。
using Se3Vector = Eigen::Matrix<double, 6, 1>;

/// 单位变换。
inline Mat4 identityTransform() {
  return Mat4::Identity();
}

}  // namespace sfc_slam::utils
