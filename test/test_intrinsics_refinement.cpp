/**
 * @file test_intrinsics_refinement.cpp
 * @brief 焦距估计：能估准、能拒绝、地图自洽时不乱动。
 *
 * 构造方式：观测像素按「真值焦距」投出，地图里的特征像素按「标定焦距」投出。
 * 两者不同时估计器应当报出它们的比例；相同时缩放比必须停在 1.0。后一条比前
 * 一条更重要——它证明估计器不是无脑往某个方向挪。
 */
#include <gtest/gtest.h>

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "mapping/intrinsics_refinement.h"
#include "test_intrinsics_fixture.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using mapping::FocalRefinement;
using mapping::FocalRefinementConfig;
using mapping::refineFocalLength;

/**
 * @brief 建一个单帧地图：特征像素来自标定相机，观测由 observedCamera 生成。
 *
 * 观测像素存在特征的 `pixel` 里——这是 `refineFocalLength` 唯一读的像素来源；
 * 两套内参的差异因此体现为「点在特征里的位置与它该在的位置不同」。
 */
map::Map* buildRigMap(map::Map& storage, const std::vector<test::CalibratedPoint>& points,
                      const camera::Camera& calibratedCamera,
                      const camera::Camera& observedCamera) {
  features::Features features;
  features.keyPoints.reserve(points.size());
  // 特征像素用观测值写：这样「地图认为点在该像素、而按当前内参投影却不在那」
  // 才是被估计的残差。
  for (const test::CalibratedPoint& point : points) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = point.observedPixel;
    const std::optional<camera::Point3> normalized = calibratedCamera.unproject(point.observedPixel);
    if (normalized.has_value()) {
      keyPoint.bearing = normalized->normalized();
    }
    features.keyPoints.push_back(keyPoint);
  }
  features.descriptors = cv::Mat(static_cast<int>(features.keyPoints.size()), 32, CV_8U, cv::Scalar(0));

  map::KeyFrame* frame =
      storage.addKeyFrame(0.0, utils::identityTransform(), features, cv::Mat(), &calibratedCamera);
  if (frame == nullptr) {
    return nullptr;
  }
  for (std::size_t index = 0; index < points.size(); ++index) {
    map::MapPoint* mapPoint = storage.addMapPoint(points[index].world);
    if (mapPoint == nullptr) {
      continue;
    }
    storage.addObservation(frame, mapPoint, index);
  }
  (void)observedCamera;
  return &storage;
}

TEST(IntrinsicsRefinement, RecoversFocalScaleOfTwoPercent) {
  const double calibratedFocal = 525.0;
  const double observedFocal = 535.5;  // +2%
  const camera::PinholeRgbdCamera calibratedCamera(test::intrinsicsFor(calibratedFocal));
  const camera::PinholeRgbdCamera observedCamera(test::intrinsicsFor(observedFocal));
  const std::vector<test::CalibratedPoint> points =
      test::makeCalibratedPoints(calibratedCamera, observedCamera, 240);
  ASSERT_GE(points.size(), 100U) << "合成场景点数不足，测试前提不成立";

  map::Map storage;
  ASSERT_NE(buildRigMap(storage, points, calibratedCamera, observedCamera), nullptr);

  FocalRefinementConfig config;
  config.minObservations = 100;
  config.iterations = 60;
  const std::optional<FocalRefinement> result =
      refineFocalLength(calibratedCamera, storage, config);
  ASSERT_TRUE(result.has_value()) << "样本足够时不该返回 nullopt";
  EXPECT_NEAR(result->focalScale, observedFocal / calibratedFocal, 5e-3)
      << "2% 的焦距偏差应当被估出来，实测 " << result->focalScale;
  EXPECT_NEAR(result->intrinsics.cx, calibratedCamera.intrinsics().cx, 1e-12)
      << "主点必须保持标定值不变";
  EXPECT_NEAR(result->intrinsics.cy, calibratedCamera.intrinsics().cy, 1e-12);
}

TEST(IntrinsicsRefinement, StaysAtUnityWhenMapMatchesCalibration) {
  const double focal = 525.0;
  const camera::PinholeRgbdCamera camera(test::intrinsicsFor(focal));
  const std::vector<test::CalibratedPoint> points =
      test::makeCalibratedPoints(camera, camera, 240);
  ASSERT_GE(points.size(), 100U);

  map::Map storage;
  ASSERT_NE(buildRigMap(storage, points, camera, camera), nullptr);

  FocalRefinementConfig config;
  config.minObservations = 100;
  config.iterations = 60;
  const std::optional<FocalRefinement> result = refineFocalLength(camera, storage, config);
  // 自洽地图上残差全零，直接返回 nullopt 也是合法结果——不可接受的是「挪了一下」。
  if (result.has_value()) {
    EXPECT_NEAR(result->focalScale, 1.0, 1e-4)
        << "自洽地图上焦距缩放必须是 1.0，实测 " << result->focalScale;
  }
}

TEST(IntrinsicsRefinement, RejectsTooFewObservations) {
  const camera::PinholeRgbdCamera camera(test::intrinsicsFor(525.0));
  const std::vector<test::CalibratedPoint> points = test::makeCalibratedPoints(camera, camera, 240);
  map::Map storage;
  ASSERT_NE(buildRigMap(storage, points, camera, camera), nullptr);

  FocalRefinementConfig config;
  config.minObservations = 100000;
  EXPECT_FALSE(refineFocalLength(camera, storage, config).has_value());
}

TEST(IntrinsicsRefinement, RejectsInvalidConfig) {
  const camera::PinholeRgbdCamera camera(test::intrinsicsFor(525.0));
  const std::vector<test::CalibratedPoint> points = test::makeCalibratedPoints(camera, camera, 240);
  map::Map storage;
  ASSERT_NE(buildRigMap(storage, points, camera, camera), nullptr);

  FocalRefinementConfig noIterations;
  noIterations.iterations = 0;
  EXPECT_FALSE(refineFocalLength(camera, storage, noIterations).has_value());

  FocalRefinementConfig zeroHuber;
  zeroHuber.huberDeltaPixels = 0.0;
  EXPECT_FALSE(refineFocalLength(camera, storage, zeroHuber).has_value());
}

TEST(IntrinsicsRefinement, EmptyMapReturnsNullopt) {
  map::Map empty;
  const camera::PinholeRgbdCamera camera(test::intrinsicsFor(525.0));
  FocalRefinementConfig config;
  config.minObservations = 1;
  EXPECT_FALSE(refineFocalLength(camera, empty, config).has_value());
}

}  // namespace
}  // namespace sfc_slam
