/**
 * @file test_reprojection_edge.cpp
 * @brief 重投影边的解析雅可比与数值差分对拍（R-026）。
 *
 * 这一组测试存在的意义：优化器能不能收敛，取决于雅可比对不对。
 * 而雅可比写错时，LM 依然会「跑完 20 轮、chi2 也降了一点」，
 * 只是收敛慢、精度差 —— 这种错误在端到端轨迹上看不出来，
 * 只有拿解析雅可比与中心差分逐项比对才能抓到。
 *
 * 对拍方式：
 *   de/dX 用 X + h*e_i 与 X - h*e_i 的中心差分；
 *   de/dxi 用 g2o 的更新约定（左乘、[omega; upsilon] 顺序）扰动位姿。
 * 这里刻意复用 g2o 自己的 SE3Quat::exp 来扰位姿，而不是用项目的 se3Exp：
 * 要验证的是「与 g2o 的更新约定一致」，用项目自己的约定去验证就变成自证。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/se3quat.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

#include <memory>

#include "optimization/reprojection_edge.h"
#include "synthetic_geometry.h"

namespace sfc_slam::test {
namespace {

/**
 * @brief 项目位姿（T_world_camera）→ g2o 位姿顶点（T_camera_world）。
 *
 * 必须取逆：g2o 的重投影边按 `Y = R * X_world + t` 计算，
 * 而项目位姿的约定是 `X_world = T * X_camera`。探针要还原优化器内部的
 * 实际装配方式，否则测出来的「雅可比对拍通过」只说明测试与测试自洽。
 */
g2o::SE3Quat toSe3Quat(const utils::Mat4& pose) {
  const utils::Mat4 inverted = utils::se3Inverse(pose);
  return g2o::SE3Quat(Eigen::Quaterniond(utils::rotationOf(inverted)).normalized(),
                      utils::translationOf(inverted));
}

/// 探针：持有两个顶点与一条边，方便反复改估计值后重算误差。
class EdgeProbe {
 public:
  EdgeProbe(const Eigen::Vector3d& pointWorld, const utils::Mat4& pose,
            const Eigen::Vector2d& measurement)
      : mPoint(std::make_unique<g2o::VertexPointXYZ>()),
        mPose(std::make_unique<g2o::VertexSE3Expmap>()) {
    mPoint->setId(0);
    mPoint->setEstimate(pointWorld);
    mPose->setId(1);
    mPose->setEstimate(toSe3Quat(pose));
    mEdge.setVertex(0, mPoint.get());
    mEdge.setVertex(1, mPose.get());
    mEdge.setMeasurement(measurement);
    const Eigen::Matrix2d information = Eigen::Matrix2d::Identity();
    mEdge.setInformation(information);
  }

  [[nodiscard]] optimization::ReprojectionEdge& edge() { return mEdge; }

  [[nodiscard]] g2o::VertexPointXYZ& point() { return *mPoint; }

  [[nodiscard]] g2o::VertexSE3Expmap& pose() { return *mPose; }

  [[nodiscard]] Eigen::Vector2d error() {
    mEdge.computeError();
    return mEdge.error();
  }

 private:
  std::unique_ptr<g2o::VertexPointXYZ> mPoint;
  std::unique_ptr<g2o::VertexSE3Expmap> mPose;
  optimization::ReprojectionEdge mEdge;
};

/// 归一化平面上的真实观测（无畸变相机，故直接除 Z）。
Eigen::Vector2d normalizedOf(const Eigen::Vector3d& pointCamera) {
  return Eigen::Vector2d(pointCamera.x() / pointCamera.z(), pointCamera.y() / pointCamera.z());
}

constexpr double kDifferenceStep = 1e-6;
constexpr double kJacobianTolerance = 1e-5;

/// 一组有实际旋转与平移的场景，避免用单位位姿把错误藏起来。
struct Scene {
  utils::Mat4 pose;
  Eigen::Vector3d pointCamera;
  Eigen::Vector3d pointWorld;
  Eigen::Vector2d measurement;
};

Scene makeScene() {
  Scene scene;
  scene.pose = makePose(0.12, -0.08, 0.35, Eigen::Vector3d(0.3, -0.2, 1.1));
  scene.pointCamera = Eigen::Vector3d(0.45, -0.30, 2.4);
  scene.pointWorld = toWorld(scene.pose, scene.pointCamera);
  scene.measurement = normalizedOf(scene.pointCamera);
  return scene;
}

}  // namespace

TEST(ReprojectionEdge, ErrorIsZeroAtTruePose) {
  const Scene scene = makeScene();
  EdgeProbe probe(scene.pointWorld, scene.pose, scene.measurement);
  const Eigen::Vector2d error = probe.error();
  EXPECT_LT(error.cwiseAbs().maxCoeff(), 1e-12);
}

TEST(ReprojectionEdge, PointJacobianMatchesNumericDifference) {
  const Scene scene = makeScene();
  EdgeProbe probe(scene.pointWorld, scene.pose, scene.measurement);

  const Eigen::Matrix<double, 2, 3> analytic = probe.edge().jacobianWithRespectToPoint();

  Eigen::Matrix<double, 2, 3> numeric = Eigen::Matrix<double, 2, 3>::Zero();
  for (int column = 0; column < 3; ++column) {
    Eigen::Vector3d plus = scene.pointWorld;
    plus[column] += kDifferenceStep;
    probe.point().setEstimate(plus);
    const Eigen::Vector2d errorPlus = probe.error();

    Eigen::Vector3d minus = scene.pointWorld;
    minus[column] -= kDifferenceStep;
    probe.point().setEstimate(minus);
    const Eigen::Vector2d errorMinus = probe.error();

    numeric.col(column) = (errorPlus - errorMinus) / (2.0 * kDifferenceStep);
  }
  probe.point().setEstimate(scene.pointWorld);

  EXPECT_LT((numeric - analytic).cwiseAbs().maxCoeff(), kJacobianTolerance)
      << "解析:\n"
      << analytic << "\n数值:\n"
      << numeric;
}

TEST(ReprojectionEdge, PoseJacobianMatchesNumericDifference) {
  const Scene scene = makeScene();
  EdgeProbe probe(scene.pointWorld, scene.pose, scene.measurement);

  const Eigen::Matrix<double, 2, 6> analytic = probe.edge().jacobianWithRespectToPose();
  const g2o::SE3Quat base = toSe3Quat(scene.pose);

  Eigen::Matrix<double, 2, 6> numeric = Eigen::Matrix<double, 2, 6>::Zero();
  for (int column = 0; column < 6; ++column) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    delta[column] = kDifferenceStep;
    probe.pose().setEstimate(g2o::SE3Quat::exp(delta) * base);
    const Eigen::Vector2d errorPlus = probe.error();

    delta[column] = -kDifferenceStep;
    probe.pose().setEstimate(g2o::SE3Quat::exp(delta) * base);
    const Eigen::Vector2d errorMinus = probe.error();

    numeric.col(column) = (errorPlus - errorMinus) / (2.0 * kDifferenceStep);
  }
  probe.pose().setEstimate(base);

  EXPECT_LT((numeric - analytic).cwiseAbs().maxCoeff(), kJacobianTolerance)
      << "解析:\n"
      << analytic << "\n数值:\n"
      << numeric;
}

TEST(ReprojectionEdge, PoseJacobianHasExpectedStructure) {
  // 误差在归一化平面上，故平移块的雅可比应等于 P，与位姿旋转无关；
  // 这一条能抓到「把 de/dxi 的 omega 与 upsilon 两块写反」这类错误，
  // 而逐项数值对拍在符号写反时也可能因为巧合的对称性而通过。
  const Scene scene = makeScene();
  EdgeProbe probe(scene.pointWorld, scene.pose, scene.measurement);
  const Eigen::Matrix<double, 2, 6> jacobian = probe.edge().jacobianWithRespectToPose();

  // 点顶点存的是世界坐标，边内部要先搬到相机系（T_camera_world 方向）。
  const Eigen::Vector3d pointCamera = toCamera(scene.pose, scene.pointWorld);
  const double inverseZ = 1.0 / pointCamera.z();
  Eigen::Matrix<double, 2, 3> expectedTranslation;
  expectedTranslation << inverseZ, 0.0, -pointCamera.x() * inverseZ * inverseZ,
                         0.0, inverseZ, -pointCamera.y() * inverseZ * inverseZ;

  EXPECT_LT((jacobian.rightCols<3>() - expectedTranslation).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(ReprojectionEdge, DegenerateDepthYieldsLargeErrorAndZeroJacobian) {
  const Scene scene = makeScene();
  // 把点放到相机主平面上（Z ≈ 0）：归一化坐标没有定义，是真正的退化。
  // 注意「相机后方的点」不属于这一类 —— 那时 Z 是个正常负数，误差能算，
  // 只是没有物理意义，由 isDepthPositive 交给上层筛掉。
  const Eigen::Vector3d onPrincipalPlane =
      toWorld(scene.pose, Eigen::Vector3d(0.2, 0.1, 0.0));
  EdgeProbe probe(onPrincipalPlane, scene.pose, scene.measurement);

  const Eigen::Vector2d error = probe.error();
  EXPECT_GT(error.cwiseAbs().minCoeff(), optimization::ReprojectionEdge::kDegenerateError * 0.5);
  EXPECT_TRUE(probe.edge().jacobianWithRespectToPoint().isZero(0.0));
  EXPECT_TRUE(probe.edge().jacobianWithRespectToPose().isZero(0.0));
}

TEST(ReprojectionEdge, PointBehindCameraIsReportedNotPositive) {
  const Scene scene = makeScene();
  const Eigen::Vector3d behind = toWorld(scene.pose, Eigen::Vector3d(0.2, 0.1, -1.5));
  EdgeProbe probe(behind, scene.pose, scene.measurement);

  EXPECT_FALSE(probe.edge().isDepthPositive());
  // 深度为负时误差仍可算（Z 不为 0），但它的符号是反的 ——
  // 正因为「能算但没有意义」，才必须靠 isDepthPositive 在图装配之前拦掉。
  const Eigen::Vector2d error = probe.error();
  EXPECT_LT(error.cwiseAbs().maxCoeff(), optimization::ReprojectionEdge::kDegenerateError * 0.5);
}

TEST(ReprojectionEdge, IsDepthPositiveForPointInFront) {
  const Scene scene = makeScene();
  EdgeProbe probe(scene.pointWorld, scene.pose, scene.measurement);
  EXPECT_TRUE(probe.edge().isDepthPositive());
}

}  // namespace sfc_slam::test
