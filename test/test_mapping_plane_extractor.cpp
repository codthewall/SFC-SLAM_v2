/**
 * @file test_mapping_plane_extractor.cpp
 * @brief 主导平面提取：连通域切分是否让「主导平面」跟着物理表走。
 */

#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "camera/pinhole_rgbd_camera.h"
#include "mapping/plane_extractor.h"

namespace sfc_slam::mapping {
namespace {

using sfc_slam::camera::CameraIntrinsics;
using sfc_slam::camera::PinholeRgbdCamera;

constexpr int kRows = 120;
constexpr int kColumns = 160;

PinholeRgbdCamera makeCamera() {
  CameraIntrinsics intrinsics;
  intrinsics.width = kColumns;
  intrinsics.height = kRows;
  intrinsics.fx = 160.0;
  intrinsics.fy = 160.0;
  intrinsics.cx = (static_cast<double>(kColumns) - 1.0) / 2.0;
  intrinsics.cy = (static_cast<double>(kRows) - 1.0) / 2.0;

  return PinholeRgbdCamera(intrinsics);
}

/// 正对相机的平面：深度恒为 `depth`。
cv::Mat frontalDepth(float depth) {
  return cv::Mat(kRows, kColumns, CV_32F, cv::Scalar(depth));
}

/// 在世界系里是斜面、在相机系里法向为 `normal` 的平面，深度图如何取值：
/// 平面 `n · X = offset`，沿相机视线方向 `(x/z, y/z, 1)` 求 z。
cv::Mat slantedDepth(const Eigen::Vector3d& normal, double offset, double minFraction = 0.3,
                     double maxFraction = 0.7, double fallback = 3.0) {
  const PinholeRgbdCamera camera = makeCamera();
  const auto& intrinsics = camera.intrinsics();
  cv::Mat depth(kRows, kColumns, CV_32F, cv::Scalar(fallback));
  for (int v = 0; v < kRows; ++v) {
    auto* row = depth.ptr<float>(v);
    for (int u = 0; u < kColumns; ++u) {
      const double x = (static_cast<double>(u) - intrinsics.cx) / intrinsics.fx;
      const double y = (static_cast<double>(v) - intrinsics.cy) / intrinsics.fy;
      const double denominator = normal.x() * x + normal.y() * y + normal.z();
      if (std::abs(denominator) < 1e-6) {
        continue;
      }
      const double z = offset / denominator;
      if (z > 0.3 && z < 8.0) {
        row[u] = static_cast<float>(z);
      }
    }
  }
  return depth;
}

TEST(PlaneExtractor, FindsTheLargerPhysicalSurface) {
  // 背景是一块斜面（占大面积），中间放一块正对相机的板（占小面积）。
  // 全图 RANSAC 会挑「内点最多」的那块，切块后应当挑「面积最大的物理表面」。
  const Eigen::Vector3d normal(0.25, 0.0, 0.968);
  cv::Mat depth = slantedDepth(normal, 2.0);
  cv::rectangle(depth, cv::Rect(40, 40, 40, 40), cv::Scalar(0.9), cv::FILLED);
  const PinholeRgbdCamera camera = makeCamera();
  PlaneExtractorConfig config;
  config.segmentFirst = true;
  const std::optional<PlaneObservation> plane = extractDominantPlane(depth, camera, config);
  ASSERT_TRUE(plane.has_value());
  // 大面积表面是那块斜面：法向必须接近它的方向（而不是正对相机的 0,0,1）。
  EXPECT_GT(std::abs(plane->normalCamera.dot(normal.normalized())), 0.97);
  EXPECT_LT(std::abs(plane->normalCamera.z()), 0.995);
}

TEST(PlaneExtractor, KeepsTheDominantPlaneWhenTheSmallerSurfaceIsCloser) {
  // 小面积前景离相机更近：切块不应当把它当成主导平面。
  cv::Mat depth = frontalDepth(2.0f);
  cv::rectangle(depth, cv::Rect(30, 30, 30, 30), cv::Scalar(0.8), cv::FILLED);
  const PinholeRgbdCamera camera = makeCamera();
  PlaneExtractorConfig config;
  config.segmentFirst = true;
  const std::optional<PlaneObservation> plane = extractDominantPlane(depth, camera, config);
  ASSERT_TRUE(plane.has_value());
  EXPECT_NEAR(std::abs(plane->offsetMeters), 2.0, 5e-3);
  EXPECT_GT(std::abs(plane->normalCamera.z()), 0.99);
}

TEST(PlaneExtractor, RejectsDepthWithoutAnyPlanarSurface) {
  const PinholeRgbdCamera camera = makeCamera();
  cv::Mat depth(kRows, kColumns, CV_32F);
  for (int v = 0; v < kRows; ++v) {
    auto* row = depth.ptr<float>(v);
    for (int u = 0; u < kColumns; ++u) {
      // 高频锯齿：相邻格深度差远超连通容差，切出来全是小碎块。
      row[u] = 1.0f + 0.02f * static_cast<float>((u * 7 + v * 13) % 11);
    }
  }
  PlaneExtractorConfig config;
  config.minInliers = 200;
  config.minComponentCells = 200;
  config.minInlierRatio = 0.5;
  config.minComponentInlierRatio = 0.9;
  config.segmentFirst = true;
  const std::optional<PlaneObservation> plane = extractDominantPlane(depth, camera, config);
  EXPECT_FALSE(plane.has_value());
}

TEST(PlaneExtractor, IsDeterministicForTheSameInput) {
  const Eigen::Vector3d normal(0.15, -0.1, 0.983);
  const cv::Mat depth = slantedDepth(normal, 1.8);
  const PinholeRgbdCamera camera = makeCamera();
  PlaneExtractorConfig config;
  config.segmentFirst = true;
  const std::optional<PlaneObservation> first = extractDominantPlane(depth, camera, config);
  const std::optional<PlaneObservation> second = extractDominantPlane(depth, camera, config);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_EQ(first->inlierCount, second->inlierCount);
  EXPECT_NEAR(first->offsetMeters, second->offsetMeters, 1e-12);
  EXPECT_TRUE(first->normalCamera.isApprox(second->normalCamera, 1e-12));
}

TEST(PlaneExtractor, ReturnsNothingWhenThereIsNoDepth) {
  const PinholeRgbdCamera camera = makeCamera();
  const cv::Mat empty;
  EXPECT_FALSE(extractDominantPlane(empty, camera).has_value());
}

}  // namespace
}  // namespace sfc_slam::mapping
