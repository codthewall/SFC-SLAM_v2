#pragma once

/**
 * @file se3.h
 * @brief SE(3) 刚体变换的指数映射、对数映射、逆与伴随。
 *
 * 约定（全项目统一，不可在别处另行定义）：
 * - 位姿用 4x4 齐次矩阵 Eigen::Matrix4d 表达，左上 3x3 为旋转、右上 3x1 为平移。
 * - se3 李代数用 Eigen::Matrix<double, 6, 1>，**前三维为平移分量 rho，后三维为旋转分量 phi**。
 * - 变换方向统一为 T_world_camera（相机坐标 → 世界坐标），写作 X_w = T * X_c。
 * - 世界坐标系为右手系，长度单位米，角度单位弧度。
 *
 * 参考：Barfoot, "State Estimation for Robotics", 2nd ed., §7.2。
 */

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "utils/so3.h"

namespace sfc_slam::utils {

/// 4x4 齐次变换矩阵。
using Mat4 = Eigen::Matrix4d;

/// 四元数。
using Quat = Eigen::Quaterniond;

/// se3 李代数向量：前三维平移 rho，后三维旋转 phi。
using Se3Vector = Eigen::Matrix<double, 6, 1>;

/// 6x6 矩阵（伴随矩阵 / 协方差 / 雅可比）。
using Mat6 = Eigen::Matrix<double, 6, 6>;

/// 单位变换。
inline Mat4 identityTransform() {
  return Mat4::Identity();
}

/**
 * @brief 由旋转矩阵与平移向量拼装齐次变换。
 * @param rotation 3x3 旋转矩阵。
 * @param translation 平移向量，单位米。
 * @return 4x4 齐次变换矩阵。
 */
Mat4 makeTransform(const Mat3& rotation, const Vec3& translation);

/**
 * @brief 从齐次变换中取出旋转部分。
 * @param transform 4x4 齐次变换矩阵。
 * @return 左上 3x3 旋转矩阵。
 */
Mat3 rotationOf(const Mat4& transform);

/**
 * @brief 从齐次变换中取出平移部分。
 * @param transform 4x4 齐次变换矩阵。
 * @return 右上 3x1 平移向量。
 */
Vec3 translationOf(const Mat4& transform);

/**
 * @brief SE(3) 指数映射：李代数 → 齐次变换。
 * @param xi se3 向量，前三维平移、后三维旋转。
 * @return 齐次变换 T = Exp(xi)。
 */
Mat4 se3Exp(const Se3Vector& xi);

/**
 * @brief SE(3) 对数映射：齐次变换 → 李代数。
 * @param transform 4x4 齐次变换矩阵。
 * @return se3 向量，旋转转角落在 [0, pi]。
 */
Se3Vector se3Log(const Mat4& transform);

/**
 * @brief 齐次变换求逆。
 *
 * 利用刚体变换的结构直接写出 T^{-1} = [R^T, -R^T t]，比通用矩阵求逆快且更稳。
 * @param transform 4x4 齐次变换矩阵。
 * @return 逆变换。
 */
Mat4 se3Inverse(const Mat4& transform);

/**
 * @brief SE(3) 伴随矩阵。
 *
 * 满足 T * Exp(xi) * T^{-1} = Exp(Ad_T * xi)。
 * @param transform 4x4 齐次变换矩阵。
 * @return 6x6 伴随矩阵，分块顺序与 se3 向量一致（前平移、后旋转）。
 */
Mat6 se3Adjoint(const Mat4& transform);

/**
 * @brief 两个位姿的相对变换。
 * @param from 起始位姿。
 * @param to 目标位姿。
 * @return 满足 to = from * result 的 4x4 变换。
 */
Mat4 se3Relative(const Mat4& from, const Mat4& to);

/**
 * @brief 判断是否为合法刚体变换（正交性 + 行列式为 +1），用于测试与断言。
 * @param transform 待检查的矩阵。
 * @param tolerance 允许的最大偏差。
 * @return 合法返回 true。
 */
bool isRigidTransform(const Mat4& transform, double tolerance = 1e-9);

}  // namespace sfc_slam::utils
