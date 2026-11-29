/**
 * @file test_triangulation.cpp
 * @brief 三角化几何：已知真值的合成两视角能否还原出正确的 3D 点，以及度量字段是否可信。
 *
 * 这一份只问「算对了没有」：位置还原、视差/重投影度量、实测深度一致时放行。
 * 「该拒绝的有没有拒绝」（六个拒绝码、校验顺序、配置校验）全部在
 * `test_triangulation_rejection.cpp`——两者的失败含义不同：这里坏了是公式错，
 * 那边坏了是关卡错。
 *
 * 场景与取值助手见 `triangulation_fixture.h`（含 1e-6 阈值的来由）。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include <Eigen/Core>

#include "mapping/triangulation.h"
#include "triangulation_fixture.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using test::kParallaxToleranceDegrees;
using test::kPositionToleranceMeters;
using test::makePose;
using test::requireView;
using test::resultOf;
using test::TriangulationRig;

/**
 * @brief PLAN P7.1 验收之一：合成两帧已知位姿，三角化点与真值误差 < 阈值。
 */
TEST(Triangulation, RecoversKnownPointFromTwoViews) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const mapping::TriangulationOutcome outcome =
      mapping::triangulatePoint(first, second, mapping::TriangulationConfig{});
  const std::optional<mapping::TriangulationResult> result = resultOf(outcome);
  ASSERT_TRUE(result.has_value()) << "正常两视角不该被拒绝";

  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 基线方向换成 y 轴，确认求解没有把 x/y 两条基线混用（写错行列会在这里露馅）。
TEST(Triangulation, RecoversPointWithBaselineAlongY) {
  const TriangulationRig rig;
  const utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.5, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 相机带旋转时也要还原正确：旋转错了会直接投影失败或给出几十米外的点。
TEST(Triangulation, RecoversPointWithRotatedSecondView) {
  const TriangulationRig rig;
  const utils::Mat4 poseSecond = makePose(0.02, -0.03, 0.05, Eigen::Vector3d(0.4, 0.1, 0.0));
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT((result->positionWorld - rig.pointWorld).norm(), kPositionToleranceMeters);
}

/// 结果里的度量字段：视差约 atan(0.5/3)，重投影误差应当是 0（无噪声）。
TEST(Triangulation, ReportsParallaxAndReprojectionMetrics) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());

  const double expected = std::atan2(0.5, 3.0) * 180.0 / 3.14159265358979323846;
  EXPECT_NEAR(result->parallaxDegrees, expected, kParallaxToleranceDegrees);
  EXPECT_LT(result->reprojectionErrorPixels, 1e-9);
  EXPECT_LT(result->depthDiscrepancyMeters, 1e-12);
}

/// 视差函数只看两个相机中心，因此可以直接摆出画面成像不了的极端几何来对拍：
/// 两条射线正交时恰好 90°。
///
/// 为什么这里手工构造观测、不经过 requireView：640×480 的水平半视场只有
/// atan(320/517.3)≈31.7°，两条射线各自留在画内时夹角最多约 63.4°，
/// 正交几何在这个相机上根本拍不到。`parallaxDegrees` 的实现只用
/// `translationOf(pose)`，像素与相机模型都不参与，所以这样构造是等价且更严格的。
TEST(Triangulation, ParallaxOfOrthogonalRaysIsNinetyDegrees) {
  const TriangulationRig rig;
  // 相机中心在原点与 (3, 0, 3)：点 (0,0,3) 到两者中心的连线互相垂直。
  const utils::Mat4 poseSecond = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(3.0, 0.0, 3.0));
  mapping::ViewObservation first;
  first.pose = rig.poseFirst;
  first.camera = &rig.camera;
  mapping::ViewObservation second;
  second.pose = poseSecond;
  second.camera = &rig.camera;

  EXPECT_DOUBLE_EQ(mapping::parallaxDegrees(first, second, rig.pointWorld), 90.0);
}

/// 点在相机光心上时射线长度为零，视差无定义——返回 0 而不是 NaN。
TEST(Triangulation, ParallaxIsZeroWhenPointSitsOnCameraCenter) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);

  const double parallax =
      mapping::parallaxDegrees(first, second, utils::translationOf(rig.poseFirst));
  EXPECT_EQ(parallax, 0.0);
  EXPECT_TRUE(std::isfinite(parallax));
}

/// 实测深度与解出深度一致时通过，且把偏差记进结果。
TEST(Triangulation, AcceptsWhenMeasuredDepthAgrees) {
  const TriangulationRig rig;
  mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  first.measuredDepthMeters = 3.0;

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_LT(result->depthDiscrepancyMeters, 1e-6);
}

/// 没有深度信息时跳过比对（不是当成 0 米去比），结果里偏差记 0。
TEST(Triangulation, SkipsDepthCheckWhenDepthAbsent) {
  const TriangulationRig rig;
  const mapping::ViewObservation first = requireView(rig.camera, rig.poseFirst, rig.pointWorld);
  const mapping::ViewObservation second = requireView(rig.camera, rig.poseSecond, rig.pointWorld);
  ASSERT_FALSE(first.measuredDepthMeters.has_value());

  const std::optional<mapping::TriangulationResult> result =
      resultOf(mapping::triangulatePoint(first, second));
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->depthDiscrepancyMeters, 0.0);
}

}  // namespace
}  // namespace sfc_slam
