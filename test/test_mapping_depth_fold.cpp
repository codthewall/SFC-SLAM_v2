/**
 * @file test_mapping_depth_fold.cpp
 * @brief 深度回灌（`mapping::foldTrackingDepths`）的判据测试。
 *
 * ## 测的是什么
 * 回灌不产生新几何，只做三件事：把「该点在这一帧该有的位置」算出来、用两道门
 * 决定要不要信它、按 1/n 运行平均折进点位置。四种失败各有不同后果：
 * - 门限没拦住错挂 → 点被拖到另一层表面上，比不折更糟；
 * - 重投影复核失效 → PnP 外点的深度也会被折进去；
 * - 折平均的权重算错（直接赋值而不是 1/n）→ 一次噪声就把点打偏；
 * - `enabled == false` 时仍在动点 → 所有既有序列轨迹都会变（R-034 违规）。
 * 所以逐个覆盖，而不是只断言「折了 n 次」。
 *
 * 位姿一律取原点：回灌里唯一的旋转来自 `bearing → 世界系`，用单位位姿能让
 * 「旋转用反」这类错误直接表现为位置错在 2 倍处，而不是被一个非平凡位姿掩盖。
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "map/map.h"
#include "map/map_point.h"
#include "mapping/depth_fold.h"
#include "synthetic_geometry.h"

namespace sfc_slam::test {
namespace {

mapping::DepthFoldConfig foldConfig() {
  mapping::DepthFoldConfig config;
  config.enabled = true;
  config.maxPositionDeltaMeters = 0.10;
  config.maxReprojectionPixels = 4.0;
  return config;
}

/// 位姿原点。
utils::Mat4 originPose() { return makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero()); }

/// 构造一份样本：方向取 `position` 的方向，深度取 `depth`。
mapping::DepthFoldSample sampleFor(const map::MapPoint& point, const Eigen::Vector3d& position,
                                   double depth) {
  mapping::DepthFoldSample sample;
  sample.pointId = point.id();
  sample.bearing = position.normalized();
  sample.depthMeters = depth;
  const std::optional<Eigen::Vector2d> pixel =
      projectPixel(makeCamera(), originPose(), position.normalized() * depth);
  sample.pixel = pixel.value_or(Eigen::Vector2d::Zero());
  return sample;
}

}  // namespace

TEST(MappingDepthFold, 关闭时不碰地图点) {
  map::Map map;
  map::MapPoint* point = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_NE(point, nullptr);
  mapping::DepthFoldConfig config;
  config.enabled = false;
  const std::vector<mapping::DepthFoldSample> samples{
      sampleFor(*point, Eigen::Vector3d(0.0, 0.0, 2.06), 2.06)};
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, config);
  EXPECT_EQ(summary.folded, 0U);
  EXPECT_DOUBLE_EQ(point->position().z(), 2.0);
}

TEST(MappingDepthFold, 首次折入取中点而不是直接赋值) {
  map::Map map;
  map::MapPoint* point = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_NE(point, nullptr);
  ASSERT_EQ(point->depthObservationCount(), 1U);
  const Eigen::Vector3d measured(0.0, 0.0, 2.06);
  const std::vector<mapping::DepthFoldSample> samples{sampleFor(*point, measured, 2.06)};
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, foldConfig());
  EXPECT_EQ(summary.samples, 1U);
  EXPECT_EQ(summary.folded, 1U);
  EXPECT_EQ(point->depthObservationCount(), 2U);
  // 建点时那一次量测也算一份样本，所以两次量测的均值是 2.03，而不是 2.06。
  EXPECT_NEAR(point->position().z(), 2.03, 1e-9);
}

TEST(MappingDepthFold, 位置差超上限的对应不折) {
  map::Map map;
  map::MapPoint* point = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_NE(point, nullptr);
  // 0.5 m 的偏差是「挂到了另一层表面上」，不是噪声。
  const std::vector<mapping::DepthFoldSample> samples{
      sampleFor(*point, Eigen::Vector3d(0.0, 0.0, 2.5), 2.5)};
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, foldConfig());
  EXPECT_EQ(summary.folded, 0U);
  EXPECT_EQ(summary.skippedDelta, 1U);
  EXPECT_DOUBLE_EQ(point->position().z(), 2.0);
}

TEST(MappingDepthFold, 重投影到别处的外点不折) {
  map::Map map;
  map::MapPoint* point = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_NE(point, nullptr);
  mapping::DepthFoldSample sample = sampleFor(*point, Eigen::Vector3d(0.0, 0.0, 2.02), 2.02);
  // 深度与位置都合理，但像素指向图像左下角：这就是「对应关系本身是错的」。
  sample.pixel = Eigen::Vector2d(5.0, 470.0);
  const std::vector<mapping::DepthFoldSample> samples{sample};
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, foldConfig());
  EXPECT_EQ(summary.folded, 0U);
  EXPECT_EQ(summary.skippedReprojection, 1U);
  EXPECT_DOUBLE_EQ(point->position().z(), 2.0);
}

TEST(MappingDepthFold, 无深度与已删除的点分别计数) {
  map::Map map;
  map::MapPoint* point = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  ASSERT_NE(point, nullptr);
  mapping::DepthFoldSample noDepth = sampleFor(*point, Eigen::Vector3d(0.0, 0.0, 2.0), 0.0);
  noDepth.depthMeters = 0.0;
  mapping::DepthFoldSample missing = noDepth;
  missing.pointId = 9999;
  missing.depthMeters = 2.0;
  const std::vector<mapping::DepthFoldSample> samples{noDepth, missing};
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, foldConfig());
  EXPECT_EQ(summary.samples, 2U);
  EXPECT_EQ(summary.folded, 0U);
  EXPECT_EQ(summary.skippedNoDepth, 1U);
  EXPECT_EQ(summary.skippedNoPoint, 1U);
}

/**
 * 观测数门：只折「进不了 BA 的点」。
 *
 * 多观测点的位置已经被局部 BA 求解过，再拿单帧深度去拉它等于用噪声大的一方修正
 * 噪声小的一方（fr2 实测：整批点都折时 ATE 均值反而略差）。上限 0 表示不限，
 * 用来保留「整批点都折」这条老路，方便 A/B。
 */
TEST(MappingDepthFold, 观测数达到上限的点不折) {
  map::Map map;
  const camera::PinholeRgbdCamera camera = makeCamera();
  map::MapPoint* folded = map.addMapPoint(Eigen::Vector3d(0.0, 0.0, 2.0));
  map::MapPoint* guarded = map.addMapPoint(Eigen::Vector3d(0.5, 0.0, 2.5));
  ASSERT_NE(folded, nullptr);
  ASSERT_NE(guarded, nullptr);
  // 两条观测只为把计数凑到 2（观测按关键帧存，所以要用两个关键帧）。
  map::KeyFrame* first =
      map.addKeyFrame(0.0, originPose(), features::Features{}, cv::Mat(), &camera);
  map::KeyFrame* second =
      map.addKeyFrame(0.1, originPose(), features::Features{}, cv::Mat(), &camera);
  ASSERT_NE(first, nullptr);
  ASSERT_NE(second, nullptr);
  ASSERT_TRUE(map.addObservation(first, folded, 2));
  ASSERT_TRUE(map.addObservation(first, guarded, 0));
  ASSERT_TRUE(map.addObservation(second, guarded, 1));
  EXPECT_EQ(folded->observationCount(), 1U);
  EXPECT_EQ(guarded->observationCount(), 2U);

  const std::vector<mapping::DepthFoldSample> samples{
      sampleFor(*folded, Eigen::Vector3d(0.0, 0.0, 2.03), 2.03),
      sampleFor(*guarded, Eigen::Vector3d(0.5, 0.0, 2.53), 2.53)};

  mapping::DepthFoldConfig config = foldConfig();
  config.maxObservationsToFold = 1;
  const mapping::DepthFoldSummary summary =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, config);
  EXPECT_EQ(summary.folded, 1U);
  EXPECT_EQ(summary.skippedObservationCount, 1U);
  EXPECT_NEAR(folded->position().z(), 2.015, 1e-9);
  EXPECT_NEAR(guarded->position().z(), 2.5, 1e-9);

  // 上限 0 = 不限：这条老路也要留着能跑（A/B 用）。
  config.maxObservationsToFold = 0;
  const mapping::DepthFoldSummary unlimited =
      mapping::foldTrackingDepths(map, makeCamera(), originPose(), samples, config);
  EXPECT_EQ(unlimited.folded, 2U);
  EXPECT_EQ(unlimited.skippedObservationCount, 0U);
}

}  // namespace sfc_slam::test
