/**
 * @file test_mapping_depth_points.cpp
 * @brief 局部建图的「实测深度直建点」路径（`LocalMapperConfig::useMeasuredDepth`）。
 *
 * ## 这条路径为什么必须单独测
 * 三角化的用例（`test_local_mapper*.cpp`）已经把 `useMeasuredDepth` 关掉了，
 * 因为它们要验的是两视角求交。而真实 RGB-D 跑的是相反的分支：有深度就直建，
 * 三角化只是深度洞的回落。这条分支一旦坏掉，症状是「地图不增长」——
 * 每插一个关键帧只多出个位数的点，跟踪在换参考帧后单调崩塌，但每帧的
 * 内点比例看上去都还健康，很难从日志上看出来。
 *
 * ## 为什么断言位置误差是 1e-6
 * 合成深度是解析算出来的，特征 bearing 也是精确的，两者相乘再转到世界系
 * 必然回到场景点本身。这个阈值测的不是精度，而是「有没有把 bearing 和
 * 位姿的旋转用反」这类方向性错误。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "local_mapper_fixture.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_mapper.h"
#include "mapping_fixture.h"

namespace sfc_slam::test {
namespace {

/// 打开深度直建；其余阈值用默认值。
mapping::LocalMapperConfig depthConfig() {
  mapping::LocalMapperConfig config;
  config.useMeasuredDepth = true;
  return config;
}

/**
 * @brief 场景 + 地图的宿主。
 *
 * 深度必须在建关键帧之前改好（`map::KeyFrame` 构造时会把深度图拷走），
 * 所以这里先造场景、留给调用方改，再调 `build()` 才把两帧装进地图。
 */
struct DepthHarness {
  LocalMappingRig rig;
  map::Map map;
  MappingMapRig handle;

  DepthHarness() = default;

  /// 装帧；重复调用会在同一张地图上再加一帧，只调一次。
  void build() { handle = buildMappingMap(map, rig.scene, rig.camera, kMappedPointCount); }

  /// 场景必须真的造出足够的点，否则后面的等号断言都在测空气。
  void requireUsableScene() const {
    ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);
    ASSERT_GT(rig.scene.points.size(), kMappedPointCount);
    ASSERT_NE(handle.current, nullptr);
    ASSERT_NE(handle.reference, nullptr);
  }
};

/// 一个候选特征在场景点云里的真值位置（fixture 保证特征下标与点下标对齐）。
Eigen::Vector3d truthOf(const DepthHarness& harness, std::size_t featureIndex) {
  return harness.rig.scene.points[featureIndex];
}

}  // namespace

TEST(MappingDepthPoints, CreatesSingleObservationPointFromMeasuredDepth) {
  DepthHarness harness;
  harness.build();
  ASSERT_NE(harness.handle.current, nullptr);
  ASSERT_NE(harness.handle.reference, nullptr);
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{depthConfig()};
  const mapping::TriangulationSummary summary =
      mapper.triangulateNewPoints(harness.map, *harness.handle.current);

  ASSERT_FALSE(summary.created.empty()) << "有实测深度的候选一个都没建出来";
  EXPECT_EQ(summary.createdFromDepth, summary.created.size())
      << "深度可用时不该再走三角化（合成场景每个候选像素都有深度）";
  EXPECT_EQ(summary.skippedWithoutMatch, 0U) << "深度直建不依赖描述子匹配";
  EXPECT_EQ(summary.rejectedByGeometry, 0U);
  EXPECT_EQ(summary.skippedWithoutDepth, 0U);

  for (const mapping::TriangulatedPoint& created : summary.created) {
    ASSERT_NE(created.mapPoint, nullptr);
    // 深度点只有一条观测，位置由深度钉住，没有配对帧也不该有视差。
    EXPECT_EQ(created.mapPoint->observationCount(), 1U);
    EXPECT_TRUE(harness.handle.current->observes(created.mapPoint));
    EXPECT_FALSE(harness.handle.reference->observes(created.mapPoint));
    EXPECT_EQ(created.partnerKeyFrameId, 0U) << "深度直建的点不该记配对帧";
    EXPECT_DOUBLE_EQ(created.parallaxDegrees, 0.0);

    const double error =
        (created.mapPoint->position() - truthOf(harness, created.featureIndex)).norm();
    EXPECT_LT(error, kPositionToleranceMeters)
        << "特征 " << created.featureIndex << " 的深度反投影偏离真值 " << error << " 米";
  }
}

TEST(MappingDepthPoints, SkipsFeatureWhenDepthIsMissing) {
  DepthHarness harness;
  const std::size_t holeFeature = kMappedPointCount + 3;
  clearDepthAt(harness.rig.scene.current, holeFeature);
  harness.build();
  ASSERT_NE(harness.handle.current, nullptr);
  ASSERT_NE(harness.handle.reference, nullptr);
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{depthConfig()};
  const mapping::TriangulationSummary summary =
      mapper.triangulateNewPoints(harness.map, *harness.handle.current);

  ASSERT_FALSE(summary.created.empty());
  EXPECT_EQ(summary.createdFromDepth, summary.created.size()) << "所有建出来的点都该来自深度";
  EXPECT_EQ(summary.skippedWithoutDepth, 1U) << "深度洞的那一个候选该被记成无深度";

  // 三角化路径的种子同样取自实测深度，所以深度洞两条路都走不通：既没有深度点，
  // 也没有三角化点。守着这条断言，免得以后有人以为这里是「回落到三角化」。
  for (const mapping::TriangulatedPoint& created : summary.created) {
    EXPECT_NE(created.featureIndex, holeFeature)
        << "深度洞的特征 " << holeFeature << " 不该被建出来";
  }
}

TEST(MappingDepthPoints, RejectsDepthOutsideTheConfiguredRange) {
  DepthHarness harness;
  const std::size_t shallowFeature = kMappedPointCount + 5;
  // 场景点深 1.5~4.0 米，乘 0.01 后落到 0.015~0.04 米，低于 minDepthMeters=0.1。
  scaleDepthAt(harness.rig.scene.current, shallowFeature, 0.01);
  harness.build();
  ASSERT_NE(harness.handle.current, nullptr);
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{depthConfig()};
  const mapping::TriangulationSummary summary =
      mapper.triangulateNewPoints(harness.map, *harness.handle.current);

  EXPECT_EQ(summary.rejectedByGeometry, 1U) << "超量程的深度既不该建点，也不该回落三角化";
  for (const mapping::TriangulatedPoint& created : summary.created) {
    EXPECT_NE(created.featureIndex, shallowFeature)
        << "深度小于下限的特征不该被建点：0.03 米的点在深度边缘上，是伪影";
  }
}

TEST(MappingDepthPoints, DepthPathCanBeDisabled) {
  DepthHarness harness;
  harness.build();
  ASSERT_NE(harness.handle.current, nullptr);
  harness.requireUsableScene();

  const mapping::LocalMapper mapper{triangulationOnlyConfig()};
  const mapping::TriangulationSummary summary =
      mapper.triangulateNewPoints(harness.map, *harness.handle.current);

  ASSERT_FALSE(summary.created.empty());
  EXPECT_EQ(summary.createdFromDepth, 0U) << "关掉开关后不该有深度直建的点";
  for (const mapping::TriangulatedPoint& created : summary.created) {
    ASSERT_NE(created.mapPoint, nullptr);
    EXPECT_EQ(created.mapPoint->observationCount(), 2U);
  }
}

}  // namespace sfc_slam::test
