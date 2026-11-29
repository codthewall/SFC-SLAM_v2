/**
 * @file test_se3.cpp
 * @brief SE(3) 单元测试：指数/对数往返、伴随矩阵、逆、刚体性校验。
 */

#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <cmath>
#include <numbers>
#include <random>

#include "utils/se3.h"

namespace {

using sfc_slam::utils::Mat3;
using sfc_slam::utils::Mat4;
using sfc_slam::utils::Mat6;
using sfc_slam::utils::Se3Vector;
using sfc_slam::utils::Vec3;
using sfc_slam::utils::isRigidTransform;
using sfc_slam::utils::makeTransform;
using sfc_slam::utils::rotationOf;
using sfc_slam::utils::se3Adjoint;
using sfc_slam::utils::se3Exp;
using sfc_slam::utils::se3Inverse;
using sfc_slam::utils::se3Log;
using sfc_slam::utils::translationOf;

/// 圆周率（MSVC 默认不定义 M_PI，统一用 C++20 的 std::numbers）。
constexpr double kPi = std::numbers::pi;

/// 生成覆盖多种平移与旋转组合的 se3 向量。
std::vector<Se3Vector> sampleSe3Vectors() {
  std::vector<Se3Vector> samples;

  auto make = [](double rx, double ry, double rz, double tx, double ty, double tz) {
    Se3Vector xi;
    xi << tx, ty, tz, rx, ry, rz;
    return xi;
  };

  samples.push_back(make(0, 0, 0, 0, 0, 0));
  samples.push_back(make(0, 0, 0, 1.0, 2.0, 3.0));          // 纯平移
  samples.push_back(make(0.3, -0.2, 0.1, 0, 0, 0));         // 纯旋转
  samples.push_back(make(0.5, 0.4, -0.3, 1.5, -2.5, 0.5));  // 一般情况
  samples.push_back(make(2.0, -1.5, 0.8, 10.0, 20.0, -30.0));  // 大旋转大平移
  samples.push_back(make(kPi - 0.01, 0.0, 0.0, 1.0, 1.0, 1.0));  // 接近 pi

  return samples;
}

}  // namespace

TEST(Se3, MakeAndSplitTransform) {
  const Mat3 R = Eigen::AngleAxisd(0.3, Vec3(0, 0, 1)).toRotationMatrix();
  const Vec3 t(1.0, 2.0, 3.0);

  const Mat4 T = makeTransform(R, t);
  EXPECT_LT((rotationOf(T) - R).cwiseAbs().maxCoeff(), 1e-15);
  EXPECT_LT((translationOf(T) - t).norm(), 1e-15);
  EXPECT_TRUE(isRigidTransform(T));
}

TEST(Se3, ExpLogRoundTrip) {
  for (const Se3Vector& xi : sampleSe3Vectors()) {
    const Mat4 T = se3Exp(xi);
    const Se3Vector recovered = se3Log(T);
    const Mat4 TRecovered = se3Exp(recovered);
    EXPECT_LT((T - TRecovered).cwiseAbs().maxCoeff(), 1e-9)
        << "xi = " << xi.transpose();
  }
}

TEST(Se3, ExpProducesRigidTransform) {
  for (const Se3Vector& xi : sampleSe3Vectors()) {
    const Mat4 T = se3Exp(xi);
    EXPECT_TRUE(isRigidTransform(T)) << "xi = " << xi.transpose();
  }
}

TEST(Se3, PureTranslationExp) {
  Se3Vector xi = Se3Vector::Zero();
  xi.head<3>() << 1.0, 2.0, 3.0;

  const Mat4 T = se3Exp(xi);
  // 旋转为 0 时，Jr(0) = I，平移应当原样保留
  EXPECT_LT((rotationOf(T) - Mat3::Identity()).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT((translationOf(T) - Vec3(1.0, 2.0, 3.0)).norm(), 1e-12);
}

TEST(Se3, PureRotationExp) {
  Se3Vector xi = Se3Vector::Zero();
  xi.tail<3>() << 0.0, 0.0, 0.5;

  const Mat4 T = se3Exp(xi);
  EXPECT_LT(translationOf(T).norm(), 1e-12);
  const Mat3 expected =
      Eigen::AngleAxisd(0.5, Vec3(0, 0, 1)).toRotationMatrix();
  EXPECT_LT((rotationOf(T) - expected).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(Se3, InverseIsExactInverse) {
  for (const Se3Vector& xi : sampleSe3Vectors()) {
    const Mat4 T = se3Exp(xi);
    const Mat4 TInv = se3Inverse(T);
    EXPECT_LT((T * TInv - Mat4::Identity()).cwiseAbs().maxCoeff(), 1e-12);
    EXPECT_LT((TInv * T - Mat4::Identity()).cwiseAbs().maxCoeff(), 1e-12);
  }
}

TEST(Se3, InverseMatchesGenericMatrixInverse) {
  const Se3Vector xi = [] {
    Se3Vector v;
    v << 1.5, -2.5, 0.5, 0.5, 0.4, -0.3;
    return v;
  }();

  const Mat4 T = se3Exp(xi);
  const Mat4 fastInverse = se3Inverse(T);
  const Mat4 genericInverse = T.inverse();
  EXPECT_LT((fastInverse - genericInverse).cwiseAbs().maxCoeff(), 1e-10);
}

TEST(Se3, RelativeTransformComposition) {
  const Mat4 A = se3Exp(sampleSe3Vectors()[3]);
  const Mat4 B = se3Exp(sampleSe3Vectors()[4]);

  const Mat4 relative = sfc_slam::utils::se3Relative(A, B);
  EXPECT_LT((A * relative - B).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(Se3, AdjointSatisfiesConjugationIdentity) {
  // T * Exp(xi) * T^{-1} == Exp(Ad_T * xi)
  const Mat4 T = se3Exp(sampleSe3Vectors()[3]);
  const Mat6 Ad = se3Adjoint(T);

  std::mt19937 rng(7);
  std::uniform_real_distribution<double> dist(-0.5, 0.5);

  for (int trial = 0; trial < 10; ++trial) {
    Se3Vector xi;
    for (int i = 0; i < 6; ++i) {
      xi(i) = dist(rng);
    }

    const Mat4 left = T * se3Exp(xi) * se3Inverse(T);
    const Mat4 right = se3Exp(Ad * xi);
    EXPECT_LT((left - right).cwiseAbs().maxCoeff(), 1e-10)
        << "xi = " << xi.transpose();
  }
}

TEST(Se3, AdjointIsInvertible) {
  for (const Se3Vector& xi : sampleSe3Vectors()) {
    const Mat4 T = se3Exp(xi);
    const Mat6 Ad = se3Adjoint(T);
    const double det = Ad.determinant();
    // det(Ad_T) = det(R)^2 = 1
    EXPECT_NEAR(det, 1.0, 1e-9) << "xi = " << xi.transpose();
  }
}

TEST(Se3, IsRigidTransformRejectsBadInput) {
  Mat4 bad = Mat4::Identity();
  bad(3, 0) = 0.5;  // 破坏最后一行
  EXPECT_FALSE(isRigidTransform(bad));

  Mat4 scaled = Mat4::Identity();
  scaled.block<3, 3>(0, 0) *= 2.0;  // 破坏正交性
  EXPECT_FALSE(isRigidTransform(scaled));

  Mat4 reflection = Mat4::Identity();
  reflection(0, 0) = -1.0;  // 行列式 -1
  EXPECT_FALSE(isRigidTransform(reflection));
}
