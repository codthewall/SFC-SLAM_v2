/**
 * @file test_tracking_local_map.cpp
 * @brief 局部地图取点的单测：参考帧优先、邻居补视野、按点去重、坏点与空输入。
 */

#include "tracking/local_map.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "local_mapper_fixture.h"
#include "map/map.h"

namespace sfc_slam {
namespace {

using tracking::detail::CandidateMapPoint;
using tracking::detail::collectCandidateMapPoints;
using tracking::detail::LocalMapRequest;

/// 「场景 + 地图 + 两帧句柄」：共享观测只给前 kMappedPointCount 个点，其余点是邻居独有。
struct SceneRig {
  test::LocalMappingRig scene;
  map::Map map;
  test::MappingMapRig handle;

  SceneRig() { handle = test::buildMappingMap(map, scene.scene, scene.camera, test::kMappedPointCount); }
};

/// 候选集里某个地图点出现的位置（不出现返回 end）。
[[nodiscard]] std::vector<CandidateMapPoint>::const_iterator findPoint(
    const std::vector<CandidateMapPoint>& candidates, const map::MapPoint* point) {
  for (auto it = candidates.begin(); it != candidates.end(); ++it) {
    if (it->point == point) {
      return it;
    }
  }
  return candidates.end();
}

// ---------------------------------------------------------------- 参考帧

/// 没有地图时退化成「只有参考帧自己的观测点」——修复前的行为必须仍然可用。
TEST(TrackingLocalMap, FallsBackToReferenceFrameWithoutMap) {
  SceneRig rig;
  ASSERT_NE(rig.handle.reference, nullptr);

  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{rig.handle.reference, nullptr, 10});
  EXPECT_EQ(candidates.size(), test::kMappedPointCount);
  for (const CandidateMapPoint& candidate : candidates) {
    EXPECT_EQ(candidate.descriptorFrame, rig.handle.reference);
  }
}

/// `maxKeyFrames = 0` 表示不扩到邻居：地图给了也只取参考帧。
TEST(TrackingLocalMap, ZeroKeyFramesKeepsReferenceOnly) {
  SceneRig rig;
  ASSERT_NE(rig.handle.reference, nullptr);

  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{rig.handle.reference, &rig.map, 0});
  EXPECT_EQ(candidates.size(), test::kMappedPointCount);
  for (const CandidateMapPoint& candidate : candidates) {
    EXPECT_EQ(candidate.descriptorFrame, rig.handle.reference);
  }
}

// ---------------------------------------------------------------- 邻居补视野

/// 共视邻居独有的点必须进候选，而且描述子要取邻居帧——参考帧里没有这个特征索引。
///
/// 这就是局部地图存在的理由：参考帧只看到地图点的一部分，剩下的在邻居帧里。
TEST(TrackingLocalMap, IncludesNeighbourOnlyPoints) {
  SceneRig rig;
  ASSERT_NE(rig.handle.reference, nullptr);
  ASSERT_NE(rig.handle.current, nullptr);

  map::MapPoint* neighbourOnly = rig.map.addMapPoint(Eigen::Vector3d(0.3, -0.2, 1.7));
  ASSERT_NE(neighbourOnly, nullptr);
  const std::size_t neighbourFeature = rig.handle.current->features().keyPoints.size() - 1;
  ASSERT_TRUE(rig.map.addObservation(rig.handle.current, neighbourOnly, neighbourFeature));

  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{rig.handle.reference, &rig.map, 10});
  EXPECT_EQ(candidates.size(), test::kMappedPointCount + 1);

  const auto it = findPoint(candidates, neighbourOnly);
  ASSERT_NE(it, candidates.end());
  EXPECT_EQ(it->descriptorFrame, rig.handle.current);
  EXPECT_EQ(it->featureIndex, neighbourFeature);
}

// ---------------------------------------------------------------- 去重

/// 两帧都看到的点只能出现一次，且描述子优先取参考帧（离当前位姿最近）。
TEST(TrackingLocalMap, DeduplicatesSharedPointsInFavourOfReference) {
  SceneRig rig;
  ASSERT_NE(rig.handle.reference, nullptr);
  ASSERT_EQ(rig.handle.sharedPoints.size(), test::kMappedPointCount);

  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{rig.handle.reference, &rig.map, 10});
  EXPECT_EQ(candidates.size(), test::kMappedPointCount);

  for (map::MapPoint* shared : rig.handle.sharedPoints) {
    const auto it = findPoint(candidates, shared);
    ASSERT_NE(it, candidates.end());
    EXPECT_EQ(it->descriptorFrame, rig.handle.reference);
  }
}

// ---------------------------------------------------------------- 跳过无效点

/// 坏点（已被剔除标记）不该再进候选：它的位置已经不可信。
TEST(TrackingLocalMap, SkipsBadPoints) {
  SceneRig rig;
  ASSERT_NE(rig.handle.reference, nullptr);
  ASSERT_FALSE(rig.handle.sharedPoints.empty());

  map::MapPoint* bad = rig.handle.sharedPoints.front();
  bad->setBad();

  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{rig.handle.reference, &rig.map, 10});
  EXPECT_EQ(candidates.size(), test::kMappedPointCount - 1);
  EXPECT_EQ(findPoint(candidates, bad), candidates.end());
}

/// 参考帧为空时返回空集，不崩：初始化前 tracker 会走这条路径。
TEST(TrackingLocalMap, ReturnsEmptyWithoutReference) {
  SceneRig rig;
  const std::vector<CandidateMapPoint> candidates =
      collectCandidateMapPoints(LocalMapRequest{nullptr, &rig.map, 10});
  EXPECT_TRUE(candidates.empty());
}

}  // namespace
}  // namespace sfc_slam
