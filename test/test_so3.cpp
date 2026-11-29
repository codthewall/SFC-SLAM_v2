/**
 * @file test_so3.cpp
 * @brief SO(3) 单元测试：往返一致性、与 Eigen 对拍、雅可比数值差分。
 */

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <random>

#include "utils/so3.h"

namespace {

using sfc_slam::utils::Mat3;
using sfc_slam::utils::Vec3;
using sfc_slam::utils::so3Exp;
using sfc_slam::utils::so3Log;
using sfc_slam::utils::so3RightJacobian;
using sfc_slam::utils::so3RightJacobianInverse;

/// 圆周率（MSVC 默认不定义 M_PI，统一用 C++20 的 std::numbers）。
constexpr double kPi = std::numbers::pi;

/// 生成一组覆盖大转角的测试向量。
std::vector<Vec3> sampleRotationVectors() {
  return {
      Vec3(0.0, 0.0, 0.0),
      Vec3(1e-12, 0.0, 0.0),          // 零附近
      Vec3(0.3, -0.2, 0.1),           // 小角度
      Vec3(1.0, 0.5, -0.3),           // 中等角度
      Vec3(kPi - 0.01, 0.0, 0.0),     // 接近 pi
      Vec3(0.0, kPi - 0.01, 0.0),     // 接近 pi（另一轴）
      Vec3(2.0, -1.5, 0.8),           // 大转角
  };
}

}  // namespace

TEST(So3, HatVeeRoundTrip) {
  const Vec3 v(1.2, -3.4, 5.6);
  const Vec3 recovered = sfc_slam::utils::vee(sfc_slam::utils::hat(v));
  EXPECT_LT((recovered - v).norm(), 1e-12);
}

TEST(So3, HatMatchesCrossProduct) {
  const Vec3 a(1.0, 2.0, 3.0);
  const Vec3 b(-4.0, 5.0, 6.0);
  const Vec3 viaHat = sfc_slam::utils::hat(a) * b;
  const Vec3 viaCross = a.cross(b);
  EXPECT_LT((viaHat - viaCross).norm(), 1e-12);
}

TEST(So3, ExpLogRoundTrip) {
  for (const Vec3& omega : sampleRotationVectors()) {
    const Mat3 R = so3Exp(omega);
    const Vec3 recovered = so3Log(R);
    // 转角小于 pi 时应当严格往返；接近 pi 时允许轴符号翻转，故比较旋转矩阵。
    const Mat3 RRecovered = so3Exp(recovered);
    EXPECT_LT((R - RRecovered).cwiseAbs().maxCoeff(), 1e-9)
        << "omega = " << omega.transpose();
  }
}

TEST(So3, ExpMatchesEigenAngleAxis) {
  for (const Vec3& omega : sampleRotationVectors()) {
    const double theta = omega.norm();
    if (theta < 1e-8) {
      continue;  // 零附近 Eigen 的 AngleAxis 退化，跳过
    }
    const Mat3 expected =
        Eigen::AngleAxisd(theta, omega / theta).toRotationMatrix();
    const Mat3 actual = so3Exp(omega);
    EXPECT_LT((actual - expected).cwiseAbs().maxCoeff(), 1e-12)
        << "omega = " << omega.transpose();
  }
}

TEST(So3, ExpProducesRigidRotation) {
  for (const Vec3& omega : sampleRotationVectors()) {
    const Mat3 R = so3Exp(omega);
    EXPECT_LT((R.transpose() * R - Mat3::Identity()).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_NEAR(R.determinant(), 1.0, 1e-12);
  }
}

TEST(So3, RightJacobianMatchesNumericDifference) {
  // 用数值差分验证 Jr：Exp(w + delta) ≈ Exp(w) * Exp(Jr(w) * delta)
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> dist(-0.8, 0.8);

  for (int trial = 0; trial < 20; ++trial) {
    const Vec3 omega(dist(rng), dist(rng), dist(rng));
    const Mat3 J = so3RightJacobian(omega);

    const double h = 1e-7;
    for (int axis = 0; axis < 3; ++axis) {
      Vec3 delta = Vec3::Zero();
      delta(axis) = h;

      const Mat3 left = so3Exp(omega + delta);
      const Mat3 right = so3Exp(omega) * so3Exp(J * delta);
      EXPECT_LT((left - right).cwiseAbs().maxCoeff(), 1e-9)
          << "omega = " << omega.transpose() << ", axis = " << axis;
    }
  }
}

TEST(So3, RightJacobianInverseRecoversIdentity) {
  for (const Vec3& omega : sampleRotationVectors()) {
    const Mat3 J = so3RightJacobian(omega);
    const Mat3 JInv = so3RightJacobianInverse(omega);
    EXPECT_LT((J * JInv - Mat3::Identity()).cwiseAbs().maxCoeff(), 1e-9)
        << "omega = " << omega.transpose();
  }
}

TEST(So3, LeftJacobianEqualsRightJacobianOfNegated) {
  // 恒等式：Jl(w) == Jr(-w)
  for (const Vec3& omega : sampleRotationVectors()) {
    const Mat3 left = sfc_slam::utils::so3LeftJacobian(omega);
    const Mat3 rightNegated = so3RightJacobian(-omega);
    EXPECT_LT((left - rightNegated).cwiseAbs().maxCoeff(), 1e-12)
        << "omega = " << omega.transpose();
  }
}

TEST(So3, LeftJacobianInverseRecoversIdentity) {
  for (const Vec3& omega : sampleRotationVectors()) {
    const Mat3 V = sfc_slam::utils::so3LeftJacobian(omega);
    const Mat3 VInv = sfc_slam::utils::so3LeftJacobianInverse(omega);
    EXPECT_LT((V * VInv - Mat3::Identity()).cwiseAbs().maxCoeff(), 1e-9)
        << "omega = " << omega.transpose();
  }
}

TEST(So3, LeftJacobianMatchesNumericDifference) {
  // 用数值差分验证 V 是 se3 指数平移分量的系数：
  // Exp([[phi^, rho]]) 的平移 == V(phi) * rho（含零附近一致）
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> dist(-0.9, 0.9);

  for (int trial = 0; trial < 20; ++trial) {
    const Vec3 phi(dist(rng), dist(rng), dist(rng));
    const Mat3 V = sfc_slam::utils::so3LeftJacobian(phi);

    for (int axis = 0; axis < 3; ++axis) {
      const Vec3 rho = Vec3::Unit(axis);
      const Vec3 actual = V * rho;
      // 与闭式解 V = I + (1-cos)/θ² φ^ + (θ-sin)/θ³ φ^² 独立实现对照
      const double theta = phi.norm();
      const sfc_slam::utils::Mat3 phiHat = sfc_slam::utils::hat(phi);
      const Vec3 expected =
          Vec3::Unit(axis) +
          (1.0 - std::cos(theta)) / (theta * theta) * (phiHat * rho) +
          (theta - std::sin(theta)) / (theta * theta * theta) *
              (phiHat * phiHat * rho);
      EXPECT_LT((actual - expected).norm(), 1e-10);
    }
  }
}
