#include "utils/so3.h"

#include <cmath>

namespace sfc_slam::utils {

namespace {

/// 判定「接近零」的阈值：小于它时走一阶近似，避免除以 theta。
constexpr double kSmallAngle = 1e-10;

}  // namespace

Mat3 hat(const Vec3& v) {
  Mat3 m;
  m << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
       -v.y(), v.x(), 0.0;
  return m;
}

Vec3 vee(const Mat3& m) {
  // 只取上三角，忽略反对称矩阵的冗余分量。
  return Vec3(m(2, 1), m(0, 2), m(1, 0));
}

Mat3 so3Exp(const Vec3& omega) {
  const double theta = omega.norm();
  if (theta < kSmallAngle) {
    // Exp(w) ≈ I + hat(w)，误差 O(theta^2)
    return Mat3::Identity() + hat(omega);
  }
  const Vec3 axis = omega / theta;
  return Eigen::AngleAxisd(theta, axis).toRotationMatrix();
}

Vec3 so3Log(const Mat3& R) {
  const Eigen::AngleAxisd angleAxis(R);
  const double theta = angleAxis.angle();  // 取值范围 [0, pi]
  if (theta < kSmallAngle) {
    // Log(R) ≈ vee(R - R^T) / 2，误差 O(theta^3)
    return vee(R - R.transpose()) * 0.5;
  }
  return angleAxis.axis() * theta;
}

Mat3 so3RightJacobian(const Vec3& omega) {
  const double theta = omega.norm();
  const Mat3 omegaHat = hat(omega);
  const Mat3 omegaHat2 = omegaHat * omegaHat;

  if (theta < kSmallAngle) {
    // Jr(w) ≈ I - hat(w)/2
    return Mat3::Identity() - omegaHat * 0.5;
  }

  const double theta2 = theta * theta;
  const double theta3 = theta2 * theta;
  return Mat3::Identity() - (1.0 - std::cos(theta)) / theta2 * omegaHat +
         (theta - std::sin(theta)) / theta3 * omegaHat2;
}

Mat3 so3RightJacobianInverse(const Vec3& omega) {
  const double theta = omega.norm();
  const Mat3 omegaHat = hat(omega);
  const Mat3 omegaHat2 = omegaHat * omegaHat;

  if (theta < kSmallAngle) {
    // Jr^{-1}(w) ≈ I + hat(w)/2
    return Mat3::Identity() + omegaHat * 0.5;
  }

  const double theta2 = theta * theta;
  const double coefficient =
      1.0 / theta2 - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
  return Mat3::Identity() + omegaHat * 0.5 + coefficient * omegaHat2;
}

Mat3 so3LeftJacobian(const Vec3& omega) {
  const double theta = omega.norm();
  const Mat3 omegaHat = hat(omega);
  const Mat3 omegaHat2 = omegaHat * omegaHat;

  if (theta < kSmallAngle) {
    // V(w) ≈ I + hat(w)/2
    return Mat3::Identity() + omegaHat * 0.5;
  }

  const double theta2 = theta * theta;
  const double theta3 = theta2 * theta;
  return Mat3::Identity() + (1.0 - std::cos(theta)) / theta2 * omegaHat +
         (theta - std::sin(theta)) / theta3 * omegaHat2;
}

Mat3 so3LeftJacobianInverse(const Vec3& omega) {
  const double theta = omega.norm();
  const Mat3 omegaHat = hat(omega);
  const Mat3 omegaHat2 = omegaHat * omegaHat;

  if (theta < kSmallAngle) {
    // V^{-1}(w) ≈ I - hat(w)/2
    return Mat3::Identity() - omegaHat * 0.5;
  }

  const double theta2 = theta * theta;
  const double coefficient =
      1.0 / theta2 - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
  return Mat3::Identity() - omegaHat * 0.5 + coefficient * omegaHat2;
}

}  // namespace sfc_slam::utils
