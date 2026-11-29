/**
 * @file test_local_mapper.cpp
 * @brief 局部建图主路径：候选点是否被正确三角化、观测是否写进两帧、重复调用是否幂等。
 *
 * 失败分类（深度洞 / 匹配失败 / 视差不足 / 深度越界 / 实测不符）见
 * `test_local_mapper_failures.cpp`；构造期配置校验见 `test_local_mapper_config.cpp`。
 * 三者的失败含义不同：这一份坏了说明建出来了但建错了，第二份坏了说明该拦的没拦，
 * 第三份坏了说明非法配置能进到运行期。
 *
 * 场景与宿主见 `local_mapper_fixture.h`（含 1e-6 阈值的来由）。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "local_mapper_fixture.h"
#include "mapping/local_mapper.h"
#include "mapping_fixture.h"
#include "synthetic_geometry.h"

namespace sfc_slam {
namespace {

using test::kMappedPointCount;
using test::kMinimumScenePoints;
using test::kPositionToleranceMeters;
using test::LocalMappingHarness;
using test::LocalMappingRig;

TEST(LocalMapper, TriangulatesEveryCandidateOfTheNewKeyFrame) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = harness.triangulate(mapper);

  EXPECT_EQ(summary.skippedAlreadyMapped, kMappedPointCount);
  EXPECT_EQ(summary.candidateFeatures, harness.rig.scene.points.size() - kMappedPointCount);
  ASSERT_EQ(summary.created.size(), summary.candidateFeatures)
      << "无噪声场景里每个候选都该三角化成功，失败说明匹配或几何校验有问题";

  for (const mapping::TriangulatedPoint& created : summary.created) {
    ASSERT_LT(created.featureIndex, harness.rig.scene.points.size());
    ASSERT_NE(created.mapPoint, nullptr);
    const double error =
        (created.mapPoint->position() - harness.rig.scene.points[created.featureIndex]).norm();
    EXPECT_LT(error, kPositionToleranceMeters)
        << "特征 " << created.featureIndex << " 的位置偏离真值";
    EXPECT_GT(created.parallaxDegrees, 1.0) << "视差已超过下限，不该是退化解";
  }
}

TEST(LocalMapper, FailureCountsAccountForEveryCandidate) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = harness.triangulate(mapper);

  // 每个候选恰好落进「建成」或四种失败之一，多算漏算都会让统计失去诊断价值。
  const std::size_t accounted = summary.created.size() + summary.skippedWithoutDepth +
                                summary.skippedWithoutMatch + summary.rejectedByGeometry +
                                summary.rejectedByUnprojection;
  EXPECT_EQ(accounted, summary.candidateFeatures);
}

TEST(LocalMapper, WritesObservationsIntoBothKeyFrames) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = harness.triangulate(mapper);
  ASSERT_FALSE(summary.created.empty());

  for (const mapping::TriangulatedPoint& created : summary.created) {
    ASSERT_NE(created.mapPoint, nullptr);
    // 三角化的意义就是给两帧各加一条观测；只有一条的话，这个点在优化里
    // 就是个「单目点」，深度无从约束。
    EXPECT_EQ(created.mapPoint->observationCount(), 2U);
    EXPECT_TRUE(harness.handle.current->observes(created.mapPoint));
    EXPECT_TRUE(harness.handle.reference->observes(created.mapPoint));
    EXPECT_EQ(created.partnerKeyFrameId, harness.handle.reference->id());
    EXPECT_FALSE(created.mapPoint->isBad());

    const std::optional<std::size_t> onCurrent =
        harness.handle.current->featureIndexOf(created.mapPoint);
    ASSERT_TRUE(onCurrent.has_value());
    EXPECT_EQ(*onCurrent, created.featureIndex);

    const std::optional<std::size_t> onReference =
        harness.handle.reference->featureIndexOf(created.mapPoint);
    ASSERT_TRUE(onReference.has_value());
    EXPECT_EQ(*onReference, created.partnerFeatureIndex);
  }
}

TEST(LocalMapper, ReTriangulatesMapPointsMarkedBad) {
  LocalMappingHarness harness;
  harness.requireUsableScene();
  ASSERT_FALSE(harness.handle.sharedPoints.empty());

  // 失效点的位置不再可信，它占着的那个特征应当重新成为候选，
  // 否则地图里会永远留着一个错点、而对应的观测再也不更新。
  harness.handle.sharedPoints.front()->setBad();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = harness.triangulate(mapper);

  EXPECT_EQ(summary.skippedAlreadyMapped, kMappedPointCount - 1);
  EXPECT_EQ(summary.candidateFeatures,
            harness.rig.scene.points.size() - (kMappedPointCount - 1));
  bool rebuiltBadFeature = false;
  for (const mapping::TriangulatedPoint& created : summary.created) {
    if (created.featureIndex == 0) {
      rebuiltBadFeature = true;
    }
  }
  EXPECT_TRUE(rebuiltBadFeature) << "标为 bad 的点对应的特征没有重新三角化";
}

TEST(LocalMapper, ReturnsEmptySummaryWithoutCovisibleNeighbours) {
  LocalMappingRig rig;
  ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);

  // 只有一帧：没有共视邻居就没法两视角三角化，此时应干净退出而不是报错。
  map::Map map;
  map::KeyFrame* lonely = map.addKeyFrame(1.0, rig.currentPose, rig.scene.current.features,
                                          rig.scene.current.depthMeters, &rig.camera);
  ASSERT_NE(lonely, nullptr);
  const std::uint64_t revisionBefore = map.revision();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *lonely);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(summary.candidateFeatures, 0U);
  EXPECT_EQ(summary.skippedAlreadyMapped, 0U);
  EXPECT_EQ(map.revision(), revisionBefore);
}

TEST(LocalMapper, RepeatedCallsDoNotDuplicatePoints) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary first = harness.triangulate(mapper);
  ASSERT_FALSE(first.created.empty());
  const std::uint64_t pointsAfterFirst = harness.map.mapPointCount();

  // 第二次调用时所有特征都已关联地图点，应当一点不建。
  // 这条同时钉住「无状态」：同一份输入重跑不该让地图膨胀。
  const mapping::TriangulationSummary second = harness.triangulate(mapper);
  EXPECT_TRUE(second.created.empty());
  EXPECT_EQ(second.candidateFeatures, 0U);
  EXPECT_EQ(second.skippedAlreadyMapped, harness.rig.scene.points.size());
  EXPECT_EQ(harness.map.mapPointCount(), pointsAfterFirst);
}

TEST(LocalMapper, LeavesMapUntouchedWhenKeyFrameHasNoFeatures) {
  LocalMappingRig rig;
  ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);

  map::Map map;
  features::Features emptyFeatures;
  map::KeyFrame* bare =
      map.addKeyFrame(1.0, rig.currentPose, emptyFeatures, cv::Mat(), &rig.camera);
  ASSERT_NE(bare, nullptr);
  const std::uint64_t revisionBefore = map.revision();

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *bare);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(map.revision(), revisionBefore);
}

}  // namespace
}  // namespace sfc_slam
