/**
 * @file test_line_matching.cpp
 * @brief 线段配对的测试，重点是**漏斗计数的归因正确性**。
 *
 * 匹配本身容易写对，难的是「失败时说得出是哪一步失败的」。这组用例逐条锁定：
 * 方向门先于距离门、一个当前线段不被重复占用、观测方向取自当前帧而不是投影。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <Eigen/Core>

#include "camera/pinhole_rgbd_camera.h"
#include "features/line_extractor.h"
#include "features/world_line.h"
#include "tracking/line_matching.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using camera::CameraIntrinsics;
using camera::PinholeRgbdCamera;
using features::LineSegment;
using features::WorldLine;
using tracking::buildLineCorrespondences;
using tracking::LineMatchConfig;
using tracking::LineMatchResult;
using tracking::matchLines;

CameraIntrinsics idealIntrinsics() {
  CameraIntrinsics intrinsics;
  intrinsics.fx = 500.0;
  intrinsics.fy = 500.0;
  intrinsics.cx = 319.5;
  intrinsics.cy = 239.5;
  intrinsics.width = 640;
  intrinsics.height = 480;
  return intrinsics;
}

/// 一条投到 z = 2 平面上的水平世界线段，端点像素 (x0,y) 与 (x1,y)。
WorldLine horizontalLineAtDepth(const PinholeRgbdCamera& camera, double startPixelX,
                                double endPixelX, double pixelY, double depth) {
  const auto startRay = camera.unproject(Eigen::Vector2d(startPixelX, pixelY));
  const auto endRay = camera.unproject(Eigen::Vector2d(endPixelX, pixelY));
  WorldLine line;
  line.startWorld = *startRay * depth;
  line.endWorld = *endRay * depth;
  // 解释平面法向：两条相机射线的叉积。缺了它，位姿精化拿到的就是默认 +Z，
  // 残差恒非零，测试会在一个无意义的方向上"通过"。
  line.normalWorld = (startRay->normalized()).cross(endRay->normalized()).normalized();
  return line;
}

LineSegment segmentOf(const Eigen::Vector2d& start, const Eigen::Vector2d& end) {
  LineSegment segment;
  segment.startPixel = start;
  segment.endPixel = end;
  segment.lengthPixels = (end - start).norm();
  return segment;
}

/// 带射线的线段：`buildLineCorrespondences` 直接取 `startBearing`/`endBearing`，
/// 缺了它们残差全是 NaN。
LineSegment segmentWithBearings(const PinholeRgbdCamera& camera, const Eigen::Vector2d& start,
                                const Eigen::Vector2d& end) {
  LineSegment segment = segmentOf(start, end);
  segment.startBearing = camera.unproject(start)->normalized();
  segment.endBearing = camera.unproject(end)->normalized();
  return segment;
}

TEST(LineMatching, MatchesExactProjection) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(140.0, 220.0), Eigen::Vector2d(460.0, 220.0))};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  ASSERT_EQ(result.matches.size(), 1U);
  EXPECT_EQ(result.projected, 1U);
  EXPECT_NEAR(result.matches[0].endpointDistancePixels, 0.0, 1e-6);
  EXPECT_NEAR(result.matches[0].directionErrorRad, 0.0, 1e-6);
  EXPECT_DOUBLE_EQ(result.matchRatio(), 1.0);
}

TEST(LineMatching, RejectsWrongDirection) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  // 竖直线段，端点恰好落在同一位置附近（距离能过、方向过不了）。
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(140.0, 100.0), Eigen::Vector2d(140.0, 340.0))};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  EXPECT_TRUE(result.matches.empty());
  EXPECT_EQ(result.projected, 1U);
  EXPECT_EQ(result.rejectedDirection, 1U)
      << "方向不符必须记在 rejectedDirection，不能混进 rejectedDistance";
  EXPECT_EQ(result.rejectedDistance, 0U);
}

TEST(LineMatching, RejectsTooFarEndpoints) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  // 同方向但整体右移 100 px（远超 20 px 上限）。
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(240.0, 220.0), Eigen::Vector2d(560.0, 220.0))};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  EXPECT_TRUE(result.matches.empty());
  EXPECT_EQ(result.rejectedDirection, 0U);
  EXPECT_EQ(result.rejectedDistance, 1U);
}

TEST(LineMatching, RejectsLineBehindCamera) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  WorldLine behind;
  behind.startWorld = Eigen::Vector3d(-0.2, 0.0, -1.0);
  behind.endWorld = Eigen::Vector3d(0.2, 0.0, -1.0);
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(100.0, 100.0), Eigen::Vector2d(400.0, 100.0))};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {behind}, segments);
  EXPECT_TRUE(result.matches.empty());
  EXPECT_EQ(result.skippedProjection, 1U);
  EXPECT_EQ(result.projected, 0U);
  EXPECT_DOUBLE_EQ(result.projectionRatio(), 0.0);
}

TEST(LineMatching, DoesNotReuseCurrentSegment) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  // 两条几乎重合的世界线（间距 1 px），只有一条当前线段可用。
  const WorldLine first = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  const WorldLine second = horizontalLineAtDepth(camera, 140.0, 460.0, 221.0, 2.0);
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(140.0, 220.0), Eigen::Vector2d(460.0, 220.0))};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {first, second}, segments);
  EXPECT_EQ(result.matches.size(), 1U)
      << "一条当前线段最多配一条参考线，重复占用会把同一条观测算两遍";
}

TEST(LineMatching, PicksNearestOfSeveralCandidates) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  const std::vector<LineSegment> segments{
      segmentOf(Eigen::Vector2d(140.0, 235.0), Eigen::Vector2d(460.0, 235.0)),  // 距离 15
      segmentOf(Eigen::Vector2d(140.0, 221.0), Eigen::Vector2d(460.0, 221.0))};  // 距离 1

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  ASSERT_EQ(result.matches.size(), 1U);
  EXPECT_EQ(result.matches[0].currentIndex, 1U) << "应当选端点距离更近的那条";
  EXPECT_NEAR(result.matches[0].endpointDistancePixels, 1.0, 1e-6);
}

TEST(LineMatching, EmptyInputsAreHandled) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);

  const LineMatchResult noSegments =
      matchLines(camera, utils::identityTransform(), {line}, {});
  EXPECT_TRUE(noSegments.matches.empty());
  EXPECT_EQ(noSegments.skippedProjection, 1U);

  const LineMatchResult noLines =
      matchLines(camera, utils::identityTransform(), {},
                 {segmentOf(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(10.0, 0.0))});
  EXPECT_TRUE(noLines.matches.empty());
  EXPECT_EQ(noLines.projected, 0U);
}

TEST(LineMatching, CorrespondencesUseObservedDirection) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  // 观测方向相对投影方向偏 5 度：必须落进对应里，不能被投影方向顶替。
  const double tilt = 5.0 * 3.14159265358979323846 / 180.0;
  const Eigen::Vector2d start(150.0, 220.0);
  const Eigen::Vector2d end =
      start + 300.0 * Eigen::Vector2d(std::cos(tilt), std::sin(tilt));
  const std::vector<LineSegment> segments{segmentWithBearings(camera, start, end)};

  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  ASSERT_EQ(result.matches.size(), 1U);

  const auto correspondences = buildLineCorrespondences({line}, segments, result.matches);
  ASSERT_EQ(correspondences.size(), 1U);
  // 端点必须原样来自当前帧线段，而不是用投影反算的（用投影反算等于自证）。
  EXPECT_NEAR((correspondences[0].startPixel - start).norm(), 0.0, 1e-9);
  EXPECT_NEAR((correspondences[0].endPixel - end).norm(), 0.0, 1e-9);
  // 参考端点必须原样来自参考线（带 0 默认值就说明它没被填）。
  EXPECT_NEAR((correspondences[0].startWorld - line.startWorld).norm(), 0.0, 1e-12);
  // 倾斜 5 度后，观测端点已偏离投影线：残差必须非零，否则精化会变成空操作。
  const std::optional<Eigen::Vector2d> residual =
      lineDirectionResidual(camera, utils::identityTransform(), correspondences[0]);
  ASSERT_TRUE(residual.has_value());
  EXPECT_GT(residual->norm(), 1.0) << "5 度倾斜在该位姿下应当产生可观的像素残差";
}

TEST(LineMatching, CorrespondenceWeightIsBounded) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 20.0, 620.0, 220.0, 2.0);
  const std::vector<LineSegment> segments{
      segmentWithBearings(camera, Eigen::Vector2d(20.0, 220.0), Eigen::Vector2d(620.0, 220.0))};
  const LineMatchResult result =
      matchLines(camera, utils::identityTransform(), {line}, segments);
  ASSERT_EQ(result.matches.size(), 1U);
  const auto correspondences = buildLineCorrespondences({line}, segments, result.matches);
  ASSERT_EQ(correspondences.size(), 1U);
  EXPECT_LE(correspondences[0].weight, 4.0) << "单条超长线不该独占正规方程";
  EXPECT_GE(correspondences[0].weight, 0.5);
}

TEST(LineMatching, DirectionToleranceIsConfigurable) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const WorldLine line = horizontalLineAtDepth(camera, 140.0, 460.0, 220.0, 2.0);
  // 绕中点转 5 度：端点位移只有约 14 px（过得了 20 px 距离门），
  // 这样这条用例测的就是方向门本身，而不是被距离门抢先否掉。
  const double tilt = 5.0 * 3.14159265358979323846 / 180.0;
  const Eigen::Vector2d midpoint(300.0, 220.0);
  const double halfLength = 160.0;
  const Eigen::Vector2d axis(std::cos(tilt), std::sin(tilt));
  const std::vector<LineSegment> segments{segmentOf(midpoint - halfLength * axis,
                                                    midpoint + halfLength * axis)};

  LineMatchConfig strictConfig;
  strictConfig.maxDirectionErrorDeg = 2.0;
  const LineMatchResult strict =
      matchLines(camera, utils::identityTransform(), {line}, segments, strictConfig);
  EXPECT_EQ(strict.rejectedDirection, 1U);

  LineMatchConfig looseConfig;
  looseConfig.maxDirectionErrorDeg = 10.0;
  const LineMatchResult loose =
      matchLines(camera, utils::identityTransform(), {line}, segments, looseConfig);
  ASSERT_EQ(loose.matches.size(), 1U);
  EXPECT_NEAR(loose.matches[0].directionErrorRad, tilt, 1e-6)
      << "夹角应当等于实际转角";
}

}  // namespace
}  // namespace sfc_slam
