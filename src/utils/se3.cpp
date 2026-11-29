#include "utils/se3.h"

#include <cmath>

namespace sfc_slam::utils {

namespace {

/// 判定旋转接近单位阵的阈值。
constexpr double kSmallAngle = 1e-10;

/// 齐次矩阵最后一行应为 [0 0 0 1]。
constexpr double kHomogeneousTolerance = 1e-9;

}  // namespace

Mat4 makeTransform(const Mat3& rotation, const Vec3& translation) {
  Mat4 transform = Mat4::Identity();
  transform.block<3, 3>(0, 0) = rotation;
  transform.block<3, 1>(0, 3) = translation;
  return transform;
}

Mat3 rotationOf(const Mat4& transform) {
  return transform.block<3, 3>(0, 0);
}

Vec3 translationOf(const Mat4& transform) {
  return transform.block<3, 1>(0, 3);
}

Mat4 se3Exp(const Se3Vector& xi) {
  const Vec3 rho = xi.head<3>();
  const Vec3 phi = xi.tail<3>();

  const Mat3 rotation = so3Exp(phi);
  // 4x4 矩阵指数 exp([[phi^, rho], [0, 0]]) 的右上角是 V(phi) * rho，
  // 其中 V 是 SO(3) **左**雅可比。用右雅可比会算出一个自洽但错误的群，
  // 伴随恒等式（T * Exp(xi) * T^{-1} == Exp(Ad_T * xi)）随即被破坏。
  const Vec3 translation = so3LeftJacobian(phi) * rho;

  return makeTransform(rotation, translation);
}

Se3Vector se3Log(const Mat4& transform) {
  const Mat3 rotation = rotationOf(transform);
  const Vec3 translation = translationOf(transform);

  const Vec3 phi = so3Log(rotation);
  // 与 se3Exp 对称：rho = V(phi)^{-1} * t。
  const Vec3 rho = so3LeftJacobianInverse(phi) * translation;

  Se3Vector xi;
  xi.head<3>() = rho;
  xi.tail<3>() = phi;
  return xi;
}

Mat4 se3Inverse(const Mat4& transform) {
  const Mat3 rotation = rotationOf(transform);
  const Vec3 translation = translationOf(transform);

  const Mat3 rotationInverse = rotation.transpose();
  const Vec3 translationInverse = -rotationInverse * translation;
  return makeTransform(rotationInverse, translationInverse);
}

Mat6 se3Adjoint(const Mat4& transform) {
  const Mat3 rotation = rotationOf(transform);
  const Vec3 translation = translationOf(transform);
  const Mat3 translationHat = hat(translation);

  Mat6 adjoint = Mat6::Zero();
  adjoint.block<3, 3>(0, 0) = rotation;
  adjoint.block<3, 3>(0, 3) = translationHat * rotation;
  adjoint.block<3, 3>(3, 3) = rotation;
  return adjoint;
}

Mat4 se3Relative(const Mat4& from, const Mat4& to) {
  return se3Inverse(from) * to;
}

bool isRigidTransform(const Mat4& transform, double tolerance) {
  // 最后一行必须是 [0 0 0 1]
  const Eigen::Vector4d lastRow = transform.row(3);
  if ((lastRow - Eigen::Vector4d(0.0, 0.0, 0.0, 1.0)).cwiseAbs().maxCoeff() > kHomogeneousTolerance) {
    return false;
  }

  const Mat3 rotation = rotationOf(transform);
  // 正交性：R^T R == I
  if ((rotation.transpose() * rotation - Mat3::Identity()).cwiseAbs().maxCoeff() > tolerance) {
    return false;
  }
  // 行列式为 +1（排除反射）
  if (std::abs(rotation.determinant() - 1.0) > tolerance) {
    return false;
  }
  return true;
}

}  // namespace sfc_slam::utils
