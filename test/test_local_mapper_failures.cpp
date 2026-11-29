/**
 * @file test_local_mapper_failures.cpp
 * @brief 局部建图的失败分类：五种「没建成」的原因必须各归各的计数。
 *
 * ## 为什么每个失败计数都要单独钉住
 * `TriangulationSummary` 的四个失败计数是运维时唯一能看出「地图为什么稀疏」的线索：
 * 是深度图的洞太多（`skippedWithoutDepth`）、描述子压根没匹配上
 * （`skippedWithoutMatch`），还是匹配上了但几何不过关（`rejectedByGeometry`）、
 * 反投影就失败了（`rejectedByUnprojection`）。混在一起就只能猜，
 * 所以这里逐条构造出能且只能触发它的场景。
 *
 * 与 `test_local_mapper.cpp` 分工：那边测「建成的对不对」，这边测「没建成的记对没有」。
 * 配置校验在 `test_local_mapper_config.cpp`。
 */

#include <gtest/gtest.h>

#include <cstddef>

#include <Eigen/Core>

#include "camera/camera.h"
#include "local_mapper_fixture.h"
#include "map/map.h"
#include "mapping/local_mapper.h"
#include "mapping_fixture.h"
#include "synthetic_geometry.h"

namespace sfc_slam {
namespace {

using test::buildMappingMap;
using test::clearDepthAt;
using test::kBaselineMeters;
using test::kMappedPointCount;
using test::kMinimumScenePoints;
using test::kScenePointCount;
using test::LocalMappingHarness;
using test::LocalMappingRig;
using test::makeCamera;
using test::makeMappingScene;
using test::makePose;
using test::MappingMapRig;
using test::MappingScene;
using test::scaleDepthAt;

TEST(LocalMapperFailures, SkipsFeaturesWhoseDepthIsMissing) {
  LocalMappingRig rig;
  ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);

  // 新关键帧的深度图有两个洞：这两个特征给不出三角化的种子点，
  // 既不该被算成「没匹配上」，也不该被算成「几何不过关」。
  const std::size_t firstHole = kMappedPointCount;
  clearDepthAt(rig.scene.current, firstHole);
  clearDepthAt(rig.scene.current, firstHole + 1);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, rig.scene, rig.camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_EQ(summary.skippedWithoutDepth, 2U);
  EXPECT_EQ(summary.created.size(), summary.candidateFeatures - 2U);
  EXPECT_EQ(summary.skippedWithoutMatch, 0U);
  EXPECT_EQ(summary.rejectedByGeometry, 0U);
}

TEST(LocalMapperFailures, SkipsFeaturesThatDoNotMatch) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const utils::Mat4 currentPose =
      makePose(0.0, 0.0, 0.0, Eigen::Vector3d(kBaselineMeters, 0.0, 0.0));
  // 当前帧整帧描述子错开：几何位置全对，但描述子距离远超 Hamming 上限。
  const MappingScene scene =
      makeMappingScene(camera, referencePose, currentPose, kScenePointCount, 9999);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, scene, camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(summary.skippedWithoutMatch, summary.candidateFeatures);
  EXPECT_EQ(summary.skippedWithoutDepth, 0U);
  EXPECT_EQ(summary.rejectedByGeometry, 0U);
}

TEST(LocalMapperFailures, RejectsMatchesWithTooSmallParallax) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  // 基线 2 厘米、深度 1.5~4 米：视差不到 0.8°，低于 1° 下限。
  // 匹配照样能成（投影只偏几个像素），但深度解不可信，必须整批拒绝。
  const utils::Mat4 currentPose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.02, 0.0, 0.0));
  const MappingScene scene = makeMappingScene(camera, referencePose, currentPose, kScenePointCount);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, scene, camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  ASSERT_GT(summary.candidateFeatures, 0U);
  EXPECT_TRUE(summary.created.empty()) << "视差过小时三角化出的深度由噪声主导，不该落进地图";
  EXPECT_EQ(summary.skippedWithoutMatch, 0U) << "匹配是成功的，问题在几何";
  EXPECT_EQ(summary.rejectedByGeometry, summary.candidateFeatures);
}

TEST(LocalMapperFailures, RejectsCandidatesBeyondDepthLimit) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  // 场景点在 1.5~4.0 米，把上限压到 1 米：匹配成功、视差充足，仅深度越界。
  mapping::LocalMapperConfig config;
  config.triangulation.maxDepthMeters = 1.0;
  const mapping::LocalMapper mapper(config);
  const mapping::TriangulationSummary summary = harness.triangulate(mapper);

  ASSERT_GT(summary.candidateFeatures, 0U);
  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(summary.rejectedByGeometry, summary.candidateFeatures);
}

TEST(LocalMapperFailures, RejectsWhenMeasuredDepthDisagrees) {
  const std::size_t spoiled = kMappedPointCount + 3;

  LocalMappingRig rig;
  ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);
  // 把参考帧某个候选像素的深度翻倍：种子点取自新关键帧，因此匹配与三角化
  // 都不受影响，只有「解出的深度 vs 实测深度」这一条会报警。
  scaleDepthAt(rig.scene.reference, spoiled, 2.0);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, rig.scene, rig.camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper{sfc_slam::test::triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_EQ(summary.rejectedByGeometry, 1U) << "只有一个像素的深度被动过，其余候选都应通过";
  EXPECT_EQ(summary.created.size(), summary.candidateFeatures - 1U);
  EXPECT_EQ(summary.skippedWithoutMatch, 0U);
}

}  // namespace
}  // namespace sfc_slam
