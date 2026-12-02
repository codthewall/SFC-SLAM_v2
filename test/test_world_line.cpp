/**
 * @file test_world_line.cpp
 * @brief 三维线段抬升与投影的测试。
 *
 * 三件事必须分开验证，因为它们各自的失效方式不同：
 *  - **抬升**：缺深度、深度为 0、深度为 NaN 都必须丢弃；漏掉一个就会在优化里
 *    掺入 `(0,0,0)` 附近的假点，而假点会被 BA 当成强约束。
 *  - **投影**：出界、跑到相机背后都必须 nullopt；把出界的线钳到边界上，
 *    会让匹配按错误端点计距离。
 *  - **往返一致性**：抬升再投影，应当落回原始像素（误差在数值精度内），
 *    这一条把两头串起来，任何一侧的符号/转置错误都会在这里暴露。
 */

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/pinhole_rgbd_camera.h"
#include "features/line_extractor.h"
#include "features/world_line.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using camera::CameraIntrinsics;
using camera::PinholeRgbdCamera;
using features::depthAtPixel;
using features::liftLinesToWorld;
using features::LineSegment;
using features::projectWorldLine;
using features::WorldLine;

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

/// 造一张 CV_32FC1 深度图，全填 fill 米。
cv::Mat constantDepth(float fill, int width = 640, int height = 480) {
  return cv::Mat(height, width, CV_32FC1, cv::Scalar(fill));
}

/// 造一条图像线段，端点像素给定；射线由相机反投影算得。
LineSegment makeSegment(const PinholeRgbdCamera& camera, const Eigen::Vector2d& start,
                        const Eigen::Vector2d& end) {
  LineSegment segment;
  segment.startPixel = start;
  segment.endPixel = end;
  const auto startBearing = camera.unproject(start);
  const auto endBearing = camera.unproject(end);
  EXPECT_TRUE(startBearing.has_value());
  EXPECT_TRUE(endBearing.has_value());
  segment.startBearing = *startBearing;
  segment.endBearing = *endBearing;
  segment.lengthPixels = (end - start).norm();
  return segment;
}

TEST(WorldLine, DepthAtPixelReturnsValue) {
  const cv::Mat depth = constantDepth(2.5f);
  const std::optional<double> value = depthAtPixel(depth, Eigen::Vector2d(100.0, 200.0));
  ASSERT_TRUE(value.has_value());
  EXPECT_DOUBLE_EQ(*value, 2.5);
}

TEST(WorldLine, DepthAtPixelTreatsZeroAsHole) {
  const cv::Mat depth = constantDepth(0.0f);
  EXPECT_FALSE(depthAtPixel(depth, Eigen::Vector2d(100.0, 200.0)).has_value())
      << "深度 0 表示没有测量，必须被当成洞";
}

TEST(WorldLine, DepthAtPixelTreatsNanAsHole) {
  cv::Mat depth = constantDepth(0.0f);
  depth.at<float>(240, 320) = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(depthAtPixel(depth, Eigen::Vector2d(320.0, 240.0)).has_value());
}

TEST(WorldLine, DepthAtPixelRejectsOutOfBounds) {
  const cv::Mat depth = constantDepth(1.0f);
  EXPECT_FALSE(depthAtPixel(depth, Eigen::Vector2d(-1.0, 100.0)).has_value());
  EXPECT_FALSE(depthAtPixel(depth, Eigen::Vector2d(100.0, 480.0)).has_value());
}

TEST(WorldLine, DepthAtPixelRejectsWrongType) {
  const cv::Mat depth(480, 640, CV_16UC1, cv::Scalar(1000));
  EXPECT_FALSE(depthAtPixel(depth, Eigen::Vector2d(100.0, 100.0)).has_value())
      << "uint16 原始深度不是米制，必须拒绝";
}

TEST(WorldLine, LiftSkipsSegmentsWithMissingDepth) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  cv::Mat depth = constantDepth(2.0f);
  // 把第一条线的一个端点所在格挖掉。
  std::vector<LineSegment> segments;
  segments.push_back(makeSegment(camera, Eigen::Vector2d(100.0, 100.0),
                                 Eigen::Vector2d(200.0, 100.0)));
  segments.push_back(makeSegment(camera, Eigen::Vector2d(300.0, 200.0),
                                 Eigen::Vector2d(400.0, 200.0)));
  depth.at<float>(100, 100) = 0.0f;

  const std::vector<WorldLine> lines =
      liftLinesToWorld(segments, depth, camera, utils::identityTransform());
  EXPECT_EQ(lines.size(), 1U) << "缺一个端点深度的线必须整条丢弃";
}

TEST(WorldLine, LiftAtIdentityPutsPointsOnRayAtDepth) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const cv::Mat depth = constantDepth(2.0f);
  std::vector<LineSegment> segments;
  segments.push_back(makeSegment(camera, Eigen::Vector2d(100.0, 100.0),
                                 Eigen::Vector2d(200.0, 100.0)));

  const std::vector<WorldLine> lines =
      liftLinesToWorld(segments, depth, camera, utils::identityTransform());
  ASSERT_EQ(lines.size(), 1U);
  // 恒等位姿下，世界坐标就是相机坐标，z 应当等于深度。
  EXPECT_NEAR(lines[0].startWorld.z(), 2.0, 1e-9);
  EXPECT_NEAR(lines[0].endWorld.z(), 2.0, 1e-9);
  EXPECT_NEAR(lines[0].lengthMeters(), (200.0 - 100.0) / 500.0 * 2.0, 1e-6);
}

TEST(WorldLine, LiftAppliesPose) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const cv::Mat depth = constantDepth(2.0f);
  std::vector<LineSegment> segments;
  segments.push_back(makeSegment(camera, Eigen::Vector2d(100.0, 100.0),
                                 Eigen::Vector2d(200.0, 100.0)));

  // 相机沿 +x 平移 1 米：世界坐标 = 相机坐标 + (1,0,0)。
  utils::Se3Vector xi = utils::Se3Vector::Zero();
  xi(0) = 1.0;
  const utils::Mat4 pose = utils::se3Exp(xi);

  const std::vector<WorldLine> lines = liftLinesToWorld(segments, depth, camera, pose);
  ASSERT_EQ(lines.size(), 1U);
  const std::vector<WorldLine> atIdentity =
      liftLinesToWorld(segments, depth, camera, utils::identityTransform());
  ASSERT_EQ(atIdentity.size(), 1U);
  EXPECT_NEAR(lines[0].startWorld.x() - atIdentity[0].startWorld.x(), 1.0, 1e-9);
  EXPECT_NEAR(lines[0].startWorld.y(), atIdentity[0].startWorld.y(), 1e-9);
}

TEST(WorldLine, RoundTripProjectReturnsOriginalPixels) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const cv::Mat depth = constantDepth(2.0f);
  const Eigen::Vector2d startPixel(120.0, 180.0);
  const Eigen::Vector2d endPixel(420.0, 260.0);
  std::vector<LineSegment> segments;
  segments.push_back(makeSegment(camera, startPixel, endPixel));

  const std::vector<WorldLine> lines =
      liftLinesToWorld(segments, depth, camera, utils::identityTransform());
  ASSERT_EQ(lines.size(), 1U);

  const std::optional<features::ProjectedLine> projected =
      projectWorldLine(camera, utils::identityTransform(), lines[0]);
  ASSERT_TRUE(projected.has_value());
  EXPECT_NEAR((projected->startPixel - startPixel).norm(), 0.0, 1e-6)
      << "抬升再投影必须回到原像素，否则两侧的符号/转置有一处是错的";
  EXPECT_NEAR((projected->endPixel - endPixel).norm(), 0.0, 1e-6);
}

TEST(WorldLine, ProjectRejectsBehindCamera) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  WorldLine behind;
  behind.startWorld = Eigen::Vector3d(-0.2, 0.0, -1.0);
  behind.endWorld = Eigen::Vector3d(0.2, 0.0, -1.0);
  EXPECT_FALSE(projectWorldLine(camera, utils::identityTransform(), behind).has_value());
}

TEST(WorldLine, ProjectRejectsOutOfImage) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  WorldLine offscreen;
  offscreen.startWorld = Eigen::Vector3d(-5.0, 0.0, 2.0);
  offscreen.endWorld = Eigen::Vector3d(5.0, 0.0, 2.0);
  EXPECT_FALSE(projectWorldLine(camera, utils::identityTransform(), offscreen).has_value())
      << "端点飞出图像的线必须丢弃，不能钳制到边界";
}

TEST(WorldLine, ProjectedDirectionIsUnitLength) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  WorldLine line;
  line.startWorld = Eigen::Vector3d(-0.3, -0.2, 2.0);
  line.endWorld = Eigen::Vector3d(0.4, 0.1, 2.0);
  const std::optional<features::ProjectedLine> projected =
      projectWorldLine(camera, utils::identityTransform(), line);
  ASSERT_TRUE(projected.has_value());
  EXPECT_NEAR(projected->direction().norm(), 1.0, 1e-12);
  EXPECT_GT(projected->lengthPixels(), 0.0);
}

}  // namespace

}  // namespace sfc_slam
