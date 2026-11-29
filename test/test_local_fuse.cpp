/**
 * @file test_local_fuse.cpp
 * @brief 局部融合里「实测深度参与点位置」这条新路径（P1-1）。
 *
 * ## 为什么这条路径值得单独测
 * 融合原先只多挂一条观测，点的位置一旦由建它那一帧的深度定下就再也不变——
 * 那一帧的位姿误差（实测约 8 mm、0.46°）就被永久钉在地图上，后续 BA 无论
 * 怎么优化都纠不回来，因为 BA 只能改变「点相对观测的残差」，改不了点的先验。
 * P1-1 让每次融合都把这个点在新帧里的深度量测折进位置平均，于是需要三件事
 * 同时成立：门限放行正确的那一次、拦住错挂的那一次、无深度时行为与旧版一致。
 * 三件事各自坏掉的症状完全不同，所以分开断言。
 *
 * ## 为什么断言「走了一半」而不是「等于真值」
 * `MapPoint::foldDepthObservation` 是运行平均：初始位置算第 1 个样本，第一次
 * 融合的权重是 1/2。所以偏置 b 的点融合一次后残差是 b/2，两次是 b/3。这个
 * 权重是刻意的（等价于所有深度量测等权平均）；如果哪天有人把权重改成 1.0，
 * 单帧深度噪声就会被直接当成真值，这条测试会立刻变红。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "local_mapper_fixture.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_fuse.h"
#include "mapping_fixture.h"

namespace sfc_slam::test {
namespace {

/// 给地图点加的初始偏置（米），沿「相机中心 → 点」的射线方向。
///
/// 必须小于 `maxDepthMismatchMeters`=0.05，否则测的就不是「折平均」而是「被门限拦下」。
/// 必须沿射线而不是沿坐标轴：只有在射线上挪动，点在像素上的投影才纹丝不动；
/// 沿 z 轴挪 4 cm 会让 x=1.1、Z=1.5 m 的点横移 6.7 像素，直接跑出 4 像素搜索半径
/// （实测 20 个点里有 3 个因此挂不上，别问我怎么知道的）。
constexpr double kRayBiasMeters = 0.04;

/// 运行平均的断言容差（米）。名字带 Fuse 前缀，避免与 fixture 里的同名常量冲突。
constexpr double kFuseToleranceMeters = 1e-6;

/**
 * @brief 只为融合准备的地图：参考帧观测全部点，当前帧不观测任何点。
 *
 * 与 `buildMappingMap` 的差别就在最后一步：那里两帧共享观测，当前帧的特征会
 * 全部被占用，融合只能拿到「没有空余特征」——测不到这条路径。这里只让参考帧
 * 观测，于是当前帧的每个特征都是空的，正好是「新关键帧刚插入」的真实状态。
 */
struct FuseHarness {
  LocalMappingRig rig;
  map::Map map;
  map::KeyFrame* reference = nullptr;
  map::KeyFrame* current = nullptr;
  std::vector<map::MapPoint*> points;

  /// 装帧；点位置 = 真值沿光轴偏 `kAxialBiasMeters`。只调一次。
  void build() {
    reference = map.addKeyFrame(0.0, rig.referencePose, rig.scene.reference.features,
                                rig.scene.reference.depthMeters, &rig.camera);
    current = map.addKeyFrame(1.0, rig.currentPose, rig.scene.current.features,
                              rig.scene.current.depthMeters, &rig.camera);
    if (reference == nullptr || current == nullptr) {
      return;
    }
    const std::size_t limit = std::min(kMappedPointCount, rig.scene.points.size());
    for (std::size_t index = 0; index < limit; ++index) {
      // 参考帧在原点，所以「相机中心 → 点」的射线就是点本身的方向；
      // 按比例放大等于沿射线往后挪 kRayBiasMeters 米，投影像素保持不变。
      const Eigen::Vector3d truth = rig.scene.points[index];
      const Eigen::Vector3d biased = truth * (1.0 + kRayBiasMeters / truth.norm());
      map::MapPoint* point = map.addMapPoint(biased);
      if (point == nullptr) {
        continue;
      }
      map.addObservation(reference, point, index);
      points.push_back(point);
    }
  }

  /// 场景必须真的造出足够的点，否则断言都在测空气。
  void requireUsable() const {
    ASSERT_GE(rig.scene.points.size(), kMappedPointCount + 10);
    ASSERT_NE(reference, nullptr);
    ASSERT_NE(current, nullptr);
    ASSERT_EQ(points.size(), kMappedPointCount);
  }
};

mapping::LocalFuseConfig fuseConfig() {
  mapping::LocalFuseConfig config;
  config.maxCovisibleKeyFrames = 10;
  config.searchRadiusPixels = 4.0;
  config.minDepthMeters = 0.1;
  config.maxDepthMismatchMeters = 0.05;
  return config;
}

/// 融合当前帧；种子帧给参考帧（新帧在共视图里还是孤点）。
/// 统计摘要的可读形式；断言失败时贴出来，免得只看到「少了 3 个」还要再跑一遍。
std::string describe(const mapping::LocalFuseSummary& summary) {
  return "检查 " + std::to_string(summary.examinedPoints) + "，新增 " +
         std::to_string(summary.addedObservations) + "，投影失败 " +
         std::to_string(summary.skippedProjection) + "，无空余特征 " +
         std::to_string(summary.skippedNoFeature) + "，深度不符 " +
         std::to_string(summary.foldSkippedDepthMismatch);
}

mapping::LocalFuseSummary fuseCurrent(FuseHarness& harness) {
  return mapping::fuseNewKeyFrame(harness.map, *harness.current, harness.reference, fuseConfig());
}

}  // namespace

TEST(LocalFuse, FoldsMeasuredDepthIntoPointPosition) {
  FuseHarness harness;
  harness.build();
  harness.requireUsable();

  const mapping::LocalFuseSummary summary = fuseCurrent(harness);

  EXPECT_EQ(summary.examinedPoints, kMappedPointCount);
  EXPECT_EQ(summary.addedObservations, kMappedPointCount) << describe(summary);
  EXPECT_EQ(summary.depthFoldedObservations, kMappedPointCount) << "合成场景每个特征都有深度";
  EXPECT_EQ(summary.foldSkippedDepthMismatch, 0U) << "偏置小于门限，不该被拦";

  // 沿射线挪固定距离 d，融合一份深度后残差恰好是 d/2（两个等权样本的均值）。
  const double expectedResidual = kRayBiasMeters / 2.0;
  for (std::size_t index = 0; index < harness.points.size(); ++index) {
    const map::MapPoint* point = harness.points[index];
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(point->observationCount(), 2U) << "融合应当新增一条观测";
    EXPECT_EQ(point->depthObservationCount(), 2U) << "初始位置 + 一次融合 = 两个深度样本";
    const double residual = (point->position() - harness.rig.scene.points[index]).norm();
    EXPECT_NEAR(residual, expectedResidual, kFuseToleranceMeters)
        << "特征 " << index << " 融合一次后应恰好走一半";
  }
}

TEST(LocalFuse, KeepsPositionWhenMeasuredDepthContradicts) {
  FuseHarness harness;
  // 场景点深 1.5~4.0 米，放大 1.3 倍后与地图点相差 0.45~1.2 米，远超 0.05 门限。
  for (std::size_t index = 0; index < kMappedPointCount; ++index) {
    scaleDepthAt(harness.rig.scene.current, index, 1.3);
  }
  harness.build();
  harness.requireUsable();

  std::vector<Eigen::Vector3d> before;
  before.reserve(harness.points.size());
  for (const map::MapPoint* point : harness.points) {
    before.push_back(point->position());
  }

  const mapping::LocalFuseSummary summary = fuseCurrent(harness);

  // 深度对不上只说明「这次量测不可信」，不说明「这个特征不是这个点」：观测照挂，
  // 否则三角化会把同一特征再建一遍点，把地图堆成重复点（633 帧实测在第 168 帧丢跟踪）。
  EXPECT_EQ(summary.addedObservations, kMappedPointCount) << describe(summary);
  EXPECT_EQ(summary.foldSkippedDepthMismatch, kMappedPointCount);
  EXPECT_EQ(summary.depthFoldedObservations, 0U);
  for (std::size_t index = 0; index < harness.points.size(); ++index) {
    const map::MapPoint* point = harness.points[index];
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(point->observationCount(), 2U) << "观测照挂";
    EXPECT_EQ(point->depthObservationCount(), 1U) << "位置不能被不可信深度拖动";
    EXPECT_LT((point->position() - before[index]).norm(), kFuseToleranceMeters);
  }
}

TEST(LocalFuse, KeepsPositionsWhenDepthIsMissing) {
  FuseHarness harness;
  // 当前帧的特征像素全部清成深度洞；参考帧的深度保持不动，点仍然建得出来。
  for (std::size_t index = 0; index < kMappedPointCount; ++index) {
    clearDepthAt(harness.rig.scene.current, index);
  }
  harness.build();
  harness.requireUsable();

  const mapping::LocalFuseSummary summary = fuseCurrent(harness);

  EXPECT_EQ(summary.addedObservations, kMappedPointCount) << "没有深度也该照旧挂观测";
  EXPECT_EQ(summary.depthFoldedObservations, 0U);
  EXPECT_EQ(summary.foldSkippedDepthMismatch, 0U) << "没有深度就无从比较，不该记成不符";
  for (const map::MapPoint* point : harness.points) {
    ASSERT_NE(point, nullptr);
    EXPECT_EQ(point->observationCount(), 2U);
    EXPECT_EQ(point->depthObservationCount(), 1U) << "无深度时位置保持首帧原样";
  }
}

}  // namespace sfc_slam::test
