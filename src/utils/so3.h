#pragma once

/**
 * @file so3.h
 * @brief 三维旋转群 SO(3) 的指数映射、对数映射与右雅可比。
 *
 * 约定：
 * - 旋转量（李代数 so3）用 Eigen::Vector3d 表达，方向和转角合在一起，模长即转角（弧度）。
 * - hat(v) 把 3 维向量映射为反对称矩阵；vee 是它的逆运算。
 * - 所有映射在零附近走一阶近似，避免 0/0。
 *
 * 参考：Barfoot, "State Estimation for Robotics", 2nd ed., §7.1。
 */

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace sfc_slam::utils {

/// 3D 向量（世界坐标 / 相机坐标 / 平移 / 旋转李代数）。
using Vec3 = Eigen::Vector3d;

/// 3x3 矩阵（旋转矩阵 / 协方差 / 雅可比）。
using Mat3 = Eigen::Matrix3d;

/**
 * @brief 反对称矩阵算子。
 * @param v 3 维向量。
 * @return 满足 hat(v) * x == v.cross(x) 的 3x3 反对称矩阵。
 */
Mat3 hat(const Vec3& v);

/**
 * @brief hat 的逆运算，取反对称矩阵的独立分量。
 * @param m 3x3 反对称矩阵。
 * @return 对应的 3 维向量。
 */
Vec3 vee(const Mat3& m);

/**
 * @brief SO(3) 指数映射：李代数 → 旋转矩阵。
 * @param omega 旋转向量，模长为转角（弧度）。
 * @return 旋转矩阵 R = Exp(omega)。
 */
Mat3 so3Exp(const Vec3& omega);

/**
 * @brief SO(3) 对数映射：旋转矩阵 → 李代数。
 * @param R 旋转矩阵，应当是正交且行列式为 +1。
 * @return 旋转向量 omega，转角落在 [0, pi]。
 */
Vec3 so3Log(const Mat3& R);

/**
 * @brief SO(3) 右雅可比矩阵。
 *
 * 满足一阶关系：Exp(omega + delta) ≈ Exp(omega) * Exp(Jr(omega) * delta)。
 * @param omega 旋转向量。
 * @return 右雅可比 Jr(omega)。
 */
Mat3 so3RightJacobian(const Vec3& omega);

/**
 * @brief SO(3) 右雅可比的逆。
 * @param omega 旋转向量。
 * @return Jr(omega) 的逆矩阵。
 */
Mat3 so3RightJacobianInverse(const Vec3& omega);

/**
 * @brief SO(3) 左雅可比矩阵，记作 V(omega)。
 *
 * 它就是 se3 矩阵指数的平移分量系数：
 * exp([[hat(omega), rho], [0, 0]]) 的右上角为 V(omega) * rho。
 * 与右雅可比的关系：Jl(omega) == Jr(-omega)。
 * @param omega 旋转向量。
 * @return 左雅可比 V(omega)。
 */
Mat3 so3LeftJacobian(const Vec3& omega);

/**
 * @brief SO(3) 左雅可比的逆。
 * @param omega 旋转向量。
 * @return V(omega) 的逆矩阵。
 */
Mat3 so3LeftJacobianInverse(const Vec3& omega);

}  // namespace sfc_slam::utils
