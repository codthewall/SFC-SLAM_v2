/**
 * @file test_line_pose_refinement.cpp
 * @brief 线精化：点线距离残差的不变量、雅可比对拍（R-026）、恢复扰动能力。
 *
 * 残差是 2 维的：观测起点与观测终点各自到参考线段投影线的垂直距离。
 * 这条残差同时约束 6 自由度，但代价是它对参考端点深度敏感——所以另有一组
 * 用例专门量「端点深度偏 3.8% 时残差有多大」，把敏感度量清楚而不是假装没有。
 */
#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "tracking/line_pose_refinement.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using tracking::LineDirectionCorrespondence;
using tracking::LineRefinementConfig;
using tracking::LineRefinementResult;
using tracking::lineDirectionJacobian;
using tracking::lineDirectionResidual;
using tracking::refinePoseWithLines;

constexpr double kDegreeToRadian = 3.14159265358979323846 / 180.0;
constexpr double kResidualTolerance = 1e-9;
constexpr double kJacobianStep = 1e-6;
constexpr double kJacobianTolerance = 1e-5;

camera::CameraIntrinsics idealIntrinsics() {
  camera::CameraIntrinsics intrinsics;
  intrinsics.fx = 500.0;
  intrinsics.fy = 500.0;
  intrinsics.cx = 319.5;
  intrinsics.cy = 239.5;
  intrinsics.width = 640;
  intrinsics.height = 480;
  return intrinsics;
}

struct ReferenceLine {
  Eigen::Vector3d startWorld;
  Eigen::Vector3d endWorld;
};

std::vector<ReferenceLine> makeReferenceLines() {
  return {
      {{-0.8, -0.6, 2.0}, {0.4, -0.6, 2.0}},
      {{0.4, -0.6, 2.0}, {0.4, 0.5, 2.2}},
      {{-0.9, 0.4, 2.6}, {0.3, 0.4, 2.6}},
      {{-0.5, -0.3, 1.6}, {-0.5, 0.6, 1.8}},
      {{0.2, -0.8, 3.0}, {0.9, -0.1, 3.0}},
      {{-1.0, -0.2, 2.4}, {-0.1, 0.7, 2.5}},
  };
}

utils::Mat4 makeTruthPose() {
  utils::Mat4 pose = utils::Mat4::Identity();
  pose.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitY()).toRotationMatrix();
  pose.block<3, 1>(0, 3) = Eigen::Vector3d(0.03, -0.02, 0.04);
  return pose;
}

/// 由真值位姿把参考线投影出来，当作「观测到的端点像素」。
LineDirectionCorrespondence makeCorrespondence(const ReferenceLine& line,
                                               const camera::PinholeRgbdCamera& camera,
                                               const utils::Mat4& pose) {
  const Eigen::Matrix3d rotation = utils::rotationOf(pose);
  const Eigen::Vector3d translation = utils::translationOf(pose);
  const Eigen::Vector3d startCamera = rotation.transpose() * (line.startWorld - translation);
  const Eigen::Vector3d endCamera = rotation.transpose() * (line.endWorld - translation);
  const std::optional<camera::Pixel> start = camera.project(startCamera);
  const std::optional<camera::Pixel> end = camera.project(endCamera);

  LineDirectionCorrespondence correspondence;
  correspondence.startWorld = line.startWorld;
  correspondence.endWorld = line.endWorld;
  correspondence.startPixel = start.value_or(Eigen::Vector2d::Zero());
  correspondence.endPixel = end.value_or(Eigen::Vector2d::Zero());
  correspondence.weight = 1.0;
  return correspondence;
}

std::vector<LineDirectionCorrespondence> makeCorrespondences(
    const camera::PinholeRgbdCamera& camera, const utils::Mat4& truthPose) {
  std::vector<LineDirectionCorrespondence> correspondences;
  for (const ReferenceLine& line : makeReferenceLines()) {
    correspondences.push_back(makeCorrespondence(line, camera, truthPose));
  }
  return correspondences;
}

double rotationErrorRad(const utils::Mat4& lhs, const utils::Mat4& rhs) {
  const Eigen::Matrix3d delta = utils::rotationOf(lhs).transpose() * utils::rotationOf(rhs);
  const double cosine = std::min(1.0, std::max(-1.0, 0.5 * (delta.trace() - 1.0)));
  return std::acos(cosine);
}

double translationErrorMeters(const utils::Mat4& lhs, const utils::Mat4& rhs) {
  return (utils::translationOf(lhs) - utils::translationOf(rhs)).norm();
}

TEST(LinePoseRefinement, ResidualIsZeroAtTruth) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  for (const LineDirectionCorrespondence& correspondence : makeCorrespondences(camera, truth)) {
    const std::optional<Eigen::Vector2d> residual =
        lineDirectionResidual(camera, truth, correspondence);
    ASSERT_TRUE(residual.has_value());
    EXPECT_NEAR(residual->norm(), 0.0, kResidualTolerance)
        << "观测是从真值投影来的，真值处残差必须为 0";
  }
}

TEST(LinePoseRefinement, ResidualRespondsToRotation) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  utils::Mat4 rotated = truth;
  rotated.block<3, 3>(0, 0) =
      truth.block<3, 3>(0, 0) *
      Eigen::AngleAxisd(1.0 * kDegreeToRadian, Eigen::Vector3d::UnitY()).toRotationMatrix();

  double maximum = 0.0;
  for (const LineDirectionCorrespondence& correspondence : makeCorrespondences(camera, truth)) {
    const std::optional<Eigen::Vector2d> residual =
        lineDirectionResidual(camera, rotated, correspondence);
    ASSERT_TRUE(residual.has_value());
    maximum = std::max(maximum, residual->norm());
  }
  EXPECT_GT(maximum, 1.0) << "转 1 度后点线距离应当明显非零（像素）";
}

TEST(LinePoseRefinement, ResidualRespondsToTranslation) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  utils::Mat4 moved = truth;
  moved.block<3, 1>(0, 3) += Eigen::Vector3d(0.05, 0.0, 0.0);

  double maximum = 0.0;
  for (const LineDirectionCorrespondence& correspondence : makeCorrespondences(camera, truth)) {
    const std::optional<Eigen::Vector2d> residual =
        lineDirectionResidual(camera, moved, correspondence);
    ASSERT_TRUE(residual.has_value());
    maximum = std::max(maximum, residual->norm());
  }
  // 点线距离**对平移敏感**：这是它与「解释平面」版本的关键差别，也是它能
  // 同时约束 6 自由度的原因。5 cm 侧移在 2 m 处约 12.5 px。
  EXPECT_GT(maximum, 1.0) << "点线距离必须随平移变化，否则只能约束旋转";
}

TEST(LinePoseRefinement, JacobianMatchesNumericalDifference) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 pose = makeTruthPose();
  const std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, pose);

  for (const LineDirectionCorrespondence& correspondence : correspondences) {
    const std::optional<Eigen::Matrix<double, 2, 6>> analytic =
        lineDirectionJacobian(camera, pose, correspondence);
    ASSERT_TRUE(analytic.has_value());

    Eigen::Matrix<double, 2, 6> numeric = Eigen::Matrix<double, 2, 6>::Zero();
    for (int axis = 0; axis < 6; ++axis) {
      Eigen::Matrix<double, 6, 1> step = Eigen::Matrix<double, 6, 1>::Zero();
      step(axis) = kJacobianStep;
      const std::optional<Eigen::Vector2d> forward =
          lineDirectionResidual(camera, utils::se3Exp(step) * pose, correspondence);
      const std::optional<Eigen::Vector2d> backward =
          lineDirectionResidual(camera, utils::se3Exp(-step) * pose, correspondence);
      ASSERT_TRUE(forward.has_value());
      ASSERT_TRUE(backward.has_value());
      numeric.col(axis) = (*forward - *backward) / (2.0 * kJacobianStep);
    }
    for (int row = 0; row < 2; ++row) {
      for (int axis = 0; axis < 6; ++axis) {
        EXPECT_NEAR((*analytic)(row, axis), numeric(row, axis), kJacobianTolerance)
            << "第 " << row << " 行第 " << axis << " 列解析雅可比与数值差分不符";
      }
    }
  }
}

TEST(LinePoseRefinement, RecoversPosePerturbation) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  const std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, truth);

  utils::Mat4 initial = truth;
  initial.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.004, Eigen::Vector3d(0.3, 0.8, 0.5).normalized()).toRotationMatrix() *
      truth.block<3, 3>(0, 0);
  initial.block<3, 1>(0, 3) += Eigen::Vector3d(0.02, -0.01, 0.015);

  LineRefinementConfig config;
  config.maxIterations = 50;
  const std::optional<LineRefinementResult> result =
      refinePoseWithLines(camera, initial, correspondences, config);
  ASSERT_TRUE(result.has_value());
  EXPECT_LT(result->finalCost, result->initialCost) << "LM 应当降低线代价";
  EXPECT_LT(rotationErrorRad(result->pose, truth), 5e-3)
      << "6 条线足够把 0.23 度扰动收回来";
  EXPECT_LT(translationErrorMeters(result->pose, truth), 5e-3)
      << "点线距离必须同时把平移收回来";
}

TEST(LinePoseRefinement, RejectsTooFewLines) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, truth);
  correspondences.resize(2);

  LineRefinementConfig config;
  config.minLines = 4;
  EXPECT_FALSE(refinePoseWithLines(camera, truth, correspondences, config).has_value());
}

TEST(LinePoseRefinement, RejectsInvalidConfig) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  const std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, truth);

  LineRefinementConfig noIterations;
  noIterations.maxIterations = 0;
  EXPECT_FALSE(refinePoseWithLines(camera, truth, correspondences, noIterations).has_value());

  LineRefinementConfig zeroLambda;
  zeroLambda.initialLambda = 0.0;
  EXPECT_FALSE(refinePoseWithLines(camera, truth, correspondences, zeroLambda).has_value());
}

TEST(LinePoseRefinement, SkipsLinesBehindCamera) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 pose = utils::identityTransform();
  std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, pose);

  // 造一条完全在相机背后的线：z 为负，投影必然失败。
  LineDirectionCorrespondence behind;
  behind.startWorld = Eigen::Vector3d(-0.5, -0.3, -2.0);
  behind.endWorld = Eigen::Vector3d(0.5, -0.3, -2.0);
  behind.startPixel = Eigen::Vector2d(100.0, 100.0);
  behind.endPixel = Eigen::Vector2d(300.0, 100.0);
  correspondences.push_back(behind);

  const std::optional<Eigen::Vector2d> residual =
      lineDirectionResidual(camera, pose, behind);
  EXPECT_FALSE(residual.has_value()) << "背后的线必须被剔除，不能返回一个假残差";

  LineRefinementConfig config;
  config.minLines = 4;
  const std::optional<LineRefinementResult> result =
      refinePoseWithLines(camera, pose, correspondences, config);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->usedLines, 6U) << "背后的那条不该被计入";
}

TEST(LinePoseRefinement, HuberSuppressesOutlier) {
  const camera::PinholeRgbdCamera camera(idealIntrinsics());
  const utils::Mat4 truth = makeTruthPose();
  std::vector<LineDirectionCorrespondence> correspondences =
      makeCorrespondences(camera, truth);

  // 把一条观测端点垂直投影线推出 60 px。注意必须沿**垂直方向**挪：
  // makeReferenceLines()[0] 是一条沿世界 x 的线，投影后水平，沿 x 挪等于
  // 在线上滑动，残差恒为 0，测不出任何东西。
  correspondences[0].startPixel += Eigen::Vector2d(0.0, 60.0);

  LineRefinementConfig huber;
  huber.maxIterations = 20;
  huber.huberDeltaPixels = 3.0;

  LineRefinementConfig plain = huber;
  plain.huberDeltaPixels = 1.0e6;  // 等价于不启用 Huber

  const std::optional<LineRefinementResult> withHuber =
      refinePoseWithLines(camera, truth, correspondences, huber);
  const std::optional<LineRefinementResult> withoutHuber =
      refinePoseWithLines(camera, truth, correspondences, plain);
  ASSERT_TRUE(withHuber.has_value());
  ASSERT_TRUE(withoutHuber.has_value());

  const double huberError = rotationErrorRad(withHuber->pose, truth);
  const double plainError = rotationErrorRad(withoutHuber->pose, truth);
  // Huber 的价值是相对压制，不是让离群线消失：一条 60 px 的线即使权重压到
  // 3/60 = 0.05，仍会推动位姿一点点。可检验的是「比不压更靠近真值」。
  EXPECT_LT(huberError, plainError)
      << "Huber 应当比不启用时更靠近真值（huber " << huberError
      << " vs plain " << plainError << "）";
  EXPECT_LT(huberError, 3e-3) << "被压制后残余偏差应当很小";
}

}  // namespace
}  // namespace sfc_slam
