/**
 * @file test_mapping_loop_closure.cpp
 * @brief 闭环回写验收：关键帧位姿与地图点位置的搬动规则。
 *
 * 闭环回写最容易出的错不是「没搬」，而是「搬重了」：一个被多帧共同观测的地图点
 * 只能被搬一次，且要按**参考帧**（观测者里编号最小的那一帧）的修正量搬。否则
 * 同一个点先后被两个 delta 连乘两次，闭环之后地图直接从「有点飘」变成「彻底散」。
 *
 * 这里用最小地图把三条规则钉住：
 *   1. 只被被修正帧观测的点，跟着该帧的 delta 走；
 *   2. 被两帧共同观测的点，按参考帧（编号小）的 delta 走——参考帧没动就不动；
 *   3. 没有修正量的帧不计数（`movedKeyFrames` 只数真的动了的帧）。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/loop_closure.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

constexpr double kShiftMeters = 0.2;

/// 三个关键点一帧用的占位特征：只有像素，pixel 落在图内即可。
features::Features makeFeatures(std::size_t count) {
  features::Features features;
  features.keyPoints.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = Eigen::Vector2d(100.0 + 10.0 * static_cast<double>(index), 120.0);
    keyPoint.level = 0;
    keyPoint.scale = 1.0;
    keyPoint.bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
    features.keyPoints.push_back(keyPoint);
  }
  return features;
}

/// 闭环回写的最小场景：两个关键帧、三个地图点。
struct ClosureHarness {
  camera::PinholeRgbdCamera camera;
  map::Map map;
  map::KeyFrame* first = nullptr;
  map::KeyFrame* second = nullptr;
  map::MapPoint* firstOnly = nullptr;
  map::MapPoint* shared = nullptr;
  map::MapPoint* secondOnly = nullptr;

  ClosureHarness() : camera(tumIntrinsics()) { build(); }

  void build() {
    first = map.addKeyFrame(1.0, makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0)), makeFeatures(3),
                            cv::Mat(), &camera);
    second = map.addKeyFrame(2.0, makePose(0.0, 0.0, 0.10, Eigen::Vector3d(0.05, 0.0, 0.0)), makeFeatures(3),
                             cv::Mat(), &camera);
    firstOnly = map.addMapPoint(Eigen::Vector3d(0.1, 0.2, 2.0));
    shared = map.addMapPoint(Eigen::Vector3d(-0.2, 0.1, 2.2));
    secondOnly = map.addMapPoint(Eigen::Vector3d(0.3, -0.1, 1.8));
    ASSERT_TRUE(map.addObservation(first, firstOnly, 0));
    ASSERT_TRUE(map.addObservation(first, shared, 1));
    ASSERT_TRUE(map.addObservation(second, shared, 1));
    ASSERT_TRUE(map.addObservation(second, secondOnly, 2));
  }

  [[nodiscard]] std::vector<std::uint64_t> ids() const { return {first->id(), second->id()}; }
};

/// 只修正第二帧：整体平移 +kShiftMeters。
std::vector<utils::Mat4> correctedPoses(const ClosureHarness& harness) {
  return {harness.first->pose(),
          utils::makeTransform(utils::rotationOf(harness.second->pose()),
                               utils::translationOf(harness.second->pose()) +
                                   Eigen::Vector3d(kShiftMeters, 0.0, 0.0))};
}

}  // namespace

/// 被两帧共同观测的点只按参考帧搬（参考帧没动 → 点不动），只被修正帧观测的点才跟着走。
TEST(LoopClosure, MovesOnlyPointsAnchoredToCorrectedFrame) {
  ClosureHarness harness;
  const Eigen::Vector3d sharedBefore = harness.shared->position();
  const Eigen::Vector3d firstOnlyBefore = harness.firstOnly->position();
  const Eigen::Vector3d secondOnlyBefore = harness.secondOnly->position();

  const mapping::LoopCorrectionSummary summary =
      mapping::applyLoopCorrection(harness.map, harness.ids(), correctedPoses(harness));

  EXPECT_EQ(summary.movedKeyFrames, 1u);
  EXPECT_EQ(summary.movedMapPoints, 1u);
  EXPECT_NEAR(summary.maxTranslationShift, kShiftMeters, 1e-9);

  // 被修正的帧真的动了：原 x = 0.05，加上 0.2。
  EXPECT_NEAR(utils::translationOf(harness.second->pose()).x(), 0.05 + kShiftMeters, 1e-9);

  // 只被第二帧观测的点跟着走。
  EXPECT_NEAR((harness.secondOnly->position() - (secondOnlyBefore +
                                                 Eigen::Vector3d(kShiftMeters, 0.0, 0.0)))
                  .norm(),
              0.0, 1e-9);

  // 参考帧（第一帧，编号更小）没动，共视点不许动，只被第一帧观测的点也不许动。
  EXPECT_NEAR((harness.shared->position() - sharedBefore).norm(), 0.0, 1e-9)
      << "共视点被第二个观测者的 delta 搬走了：闭环回写搬重了";
  EXPECT_NEAR((harness.firstOnly->position() - firstOnlyBefore).norm(), 0.0, 1e-9);
}

/// 两帧都不动时必须一个点都不搬，且计数为 0（避免空跑时把整个地图重算一遍）。
TEST(LoopClosure, DoesNothingWhenPosesAreUnchanged) {
  ClosureHarness harness;
  const std::vector<utils::Mat4> same = {harness.first->pose(), harness.second->pose()};
  const mapping::LoopCorrectionSummary summary =
      mapping::applyLoopCorrection(harness.map, harness.ids(), same);

  EXPECT_EQ(summary.movedKeyFrames, 0u);
  EXPECT_EQ(summary.movedMapPoints, 0u);
  EXPECT_LT(summary.maxTranslationShift, 1e-12);
}

/// 编号在图上找不到（被剔除）时跳过，不影响其余帧的修正。
TEST(LoopClosure, SkipsMissingKeyFrame) {
  ClosureHarness harness;
  std::vector<std::uint64_t> ids = harness.ids();
  ids.push_back(9999u);
  std::vector<utils::Mat4> poses = correctedPoses(harness);
  poses.push_back(harness.first->pose());

  const mapping::LoopCorrectionSummary summary =
      mapping::applyLoopCorrection(harness.map, ids, poses);

  EXPECT_EQ(summary.movedKeyFrames, 1u);
  EXPECT_EQ(summary.movedMapPoints, 1u);
}

}  // namespace sfc_slam::test
