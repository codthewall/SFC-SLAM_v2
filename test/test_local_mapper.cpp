/**
 * @file test_local_mapper.cpp
 * @brief 局部建图：合成两帧场景下三角化出的地图点是否正确，以及各类失败是否被分门别类地记下来。
 *
 * ## 为什么阈值同样是 1e-6
 * 场景里的深度是解析算出来的、像素是真值点的精确投影，三角化解必然回到原点。
 * 一旦有人把种子点写成 `Rᵀ X_c` 或把配对帧的位姿用反，误差就是米级。
 * 这个阈值测的不是精度，而是方向对不对。
 *
 * ## 为什么每个失败计数都要单独钉住
 * `TriangulationSummary` 的五个计数是运维时唯一能看出「地图为什么稀疏」的线索：
 * 是深度图的洞太多（`skippedWithoutDepth`）、描述子压根没匹配上
 * （`skippedWithoutMatch`），还是匹配上了但几何不过关（`rejectedByGeometry`）。
 * 混在一起就只能猜，所以这里逐条构造出能且只能触发它的场景。
 *
 * ## 为什么断言「每个候选都成功」而不是「成功率够高」
 * 合成数据没有噪声，任何偶发的失败都意味着实现里有隐藏的顺序依赖或者
 * 阈值写得不对。用等号钉死，第一次跑就能把这些暴露出来。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_mapper.h"
#include "mapping_fixture.h"
#include "synthetic_geometry.h"

namespace sfc_slam {
namespace {

using test::buildMappingMap;
using test::clearDepthAt;
using test::makeCamera;
using test::makeMappingScene;
using test::makePose;
using test::MappingMapRig;
using test::MappingScene;
using test::scaleDepthAt;

/// 无噪声合成数据上的位置还原误差上限（米）。
constexpr double kPositionToleranceMeters = 1e-6;
/// 参考帧与当前帧的基线：0.3 米配合 1.5~4.0 米深度给出 4°~11° 视差。
constexpr double kBaselineMeters = 0.3;
/// 场景请求的点数。
constexpr int kScenePointCount = 80;
/// 两帧共享观测（即「已建点」）的点数。
constexpr std::size_t kMappedPointCount = 20;
/// 场景至少要造出这么多点，否则断言失去意义。
constexpr std::size_t kMinimumScenePoints = 40;

/**
 * @brief 一套标准局部建图场景：参考帧在原点，当前帧沿 +x 平移 0.3 米。
 *
 * 当前帧扮演「新插入的关键帧」，参考帧是它唯一的共视邻居——这正是
 * `TrackingSession` 判定插入关键帧之后立刻要跑的那一步。
 *
 * 注意：场景（含深度图）必须先在这里改好，再拿去 `buildMappingMap`。
 * 关键帧构造时会拷走深度图，改完场景再建帧是两套数据，测试就测不到了。
 */
struct LocalMappingRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  utils::Mat4 currentPose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(kBaselineMeters, 0.0, 0.0));
  MappingScene scene = makeMappingScene(camera, referencePose, currentPose, kScenePointCount);
};

/**
 * @brief 场景 + 地图 + 两个关键帧句柄。
 *
 * `map::Map` 禁止复制与移动，所以地图必须由这个宿主原地持有；
 * 成员声明顺序保证 `map` 先于 `handle` 构造。
 */
struct LocalMappingHarness {
  LocalMappingRig rig;
  map::Map map;
  MappingMapRig handle;

  explicit LocalMappingHarness(std::size_t mappedPointCount = kMappedPointCount)
      : handle(buildMappingMap(map, rig.scene, rig.camera, mappedPointCount)) {}

  /// 场景必须真的造出足够的点，否则后面的等号断言都在测空气。
  void requireUsableScene() const {
    ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints)
        << "合成场景只造出 " << rig.scene.points.size() << " 个点，检查投影剔除条件是否过严";
    ASSERT_GT(rig.scene.points.size(), kMappedPointCount) << "已建点数不能吃掉整个场景";
    ASSERT_NE(handle.current, nullptr);
    ASSERT_NE(handle.reference, nullptr);
  }

  /// 对新关键帧跑一次三角化。非 const：三角化会往地图里写点。
  mapping::TriangulationSummary triangulate(const mapping::LocalMapper& mapper) {
    return mapper.triangulateNewPoints(map, *handle.current);
  }
};

TEST(LocalMapper, TriangulatesEveryCandidateOfTheNewKeyFrame) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper;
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

  const mapping::LocalMapper mapper;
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

  const mapping::LocalMapper mapper;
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

TEST(LocalMapper, SkipsFeaturesWhoseDepthIsMissing) {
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

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_EQ(summary.skippedWithoutDepth, 2U);
  EXPECT_EQ(summary.created.size(), summary.candidateFeatures - 2U);
  EXPECT_EQ(summary.skippedWithoutMatch, 0U);
  EXPECT_EQ(summary.rejectedByGeometry, 0U);
}

TEST(LocalMapper, SkipsFeaturesThatDoNotMatch) {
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

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(summary.skippedWithoutMatch, summary.candidateFeatures);
  EXPECT_EQ(summary.skippedWithoutDepth, 0U);
  EXPECT_EQ(summary.rejectedByGeometry, 0U);
}

TEST(LocalMapper, RejectsMatchesWithTooSmallParallax) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  // 基线 2 厘米、深度 1.5~4 米：视差不到 0.8°，低于 1° 下限。
  // 匹配照样能成（投影只偏几个像素），但深度解不可信，必须整批拒绝。
  const utils::Mat4 currentPose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.02, 0.0, 0.0));
  const MappingScene scene = makeMappingScene(camera, referencePose, currentPose, kScenePointCount);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, scene, camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  ASSERT_GT(summary.candidateFeatures, 0U);
  EXPECT_TRUE(summary.created.empty()) << "视差过小时三角化出的深度由噪声主导，不该落进地图";
  EXPECT_EQ(summary.skippedWithoutMatch, 0U) << "匹配是成功的，问题在几何";
  EXPECT_EQ(summary.rejectedByGeometry, summary.candidateFeatures);
}

TEST(LocalMapper, RejectsCandidatesBeyondDepthLimit) {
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

TEST(LocalMapper, RejectsWhenMeasuredDepthDisagrees) {
  const std::size_t spoiled = kMappedPointCount + 3;

  LocalMappingRig rig;
  ASSERT_GE(rig.scene.points.size(), kMinimumScenePoints);
  // 把参考帧某个候选像素的深度翻倍：种子点取自新关键帧，因此匹配与三角化
  // 都不受影响，只有「解出的深度 vs 实测深度」这一条会报警。
  scaleDepthAt(rig.scene.reference, spoiled, 2.0);

  map::Map map;
  const MappingMapRig handle = buildMappingMap(map, rig.scene, rig.camera, kMappedPointCount);
  ASSERT_NE(handle.current, nullptr);

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *handle.current);

  EXPECT_EQ(summary.rejectedByGeometry, 1U) << "只有一个像素的深度被动过，其余候选都应通过";
  EXPECT_EQ(summary.created.size(), summary.candidateFeatures - 1U);
  EXPECT_EQ(summary.skippedWithoutMatch, 0U);
}

TEST(LocalMapper, ReTriangulatesMapPointsMarkedBad) {
  LocalMappingHarness harness;
  harness.requireUsableScene();
  ASSERT_FALSE(harness.handle.sharedPoints.empty());

  // 失效点的位置不再可信，它占着的那个特征应当重新成为候选，
  // 否则地图里会永远留着一个错点、而对应的观测再也不更新。
  harness.handle.sharedPoints.front()->setBad();

  const mapping::LocalMapper mapper;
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

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *lonely);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(summary.candidateFeatures, 0U);
  EXPECT_EQ(summary.skippedAlreadyMapped, 0U);
  EXPECT_EQ(map.revision(), revisionBefore);
}

TEST(LocalMapper, RepeatedCallsDoNotDuplicatePoints) {
  LocalMappingHarness harness;
  harness.requireUsableScene();

  const mapping::LocalMapper mapper;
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

  const mapping::LocalMapper mapper;
  const mapping::TriangulationSummary summary = mapper.triangulateNewPoints(map, *bare);

  EXPECT_TRUE(summary.created.empty());
  EXPECT_EQ(map.revision(), revisionBefore);
}

TEST(LocalMapper, RejectsInvalidConfigs) {
  const auto expectRejected = [](mapping::LocalMapperConfig config) {
    EXPECT_THROW(mapping::LocalMapper{config}, std::invalid_argument);
  };

  mapping::LocalMapperConfig noPartners;
  noPartners.maxCovisibleKeyFrames = 0;
  expectRejected(noPartners);

  mapping::LocalMapperConfig zeroRadius;
  zeroRadius.searchRadiusPixels = 0.0;
  expectRejected(zeroRadius);

  mapping::LocalMapperConfig negativeHamming;
  negativeHamming.maxHammingDistance = -1;
  expectRejected(negativeHamming);

  mapping::LocalMapperConfig zeroRatio;
  zeroRatio.nnRatio = 0.0;
  expectRejected(zeroRatio);

  mapping::LocalMapperConfig largeRatio;
  largeRatio.nnRatio = 1.5;
  expectRejected(largeRatio);

  // 三角化参数非法时也要在构造期就拦住，而不是等第一次建图才炸。
  mapping::LocalMapperConfig negativeParallax;
  negativeParallax.triangulation.minParallaxDegrees = -1.0;
  expectRejected(negativeParallax);

  mapping::LocalMapperConfig invertedDepthRange;
  invertedDepthRange.triangulation.minDepthMeters = 5.0;
  invertedDepthRange.triangulation.maxDepthMeters = 1.0;
  expectRejected(invertedDepthRange);

  mapping::LocalMapperConfig zeroReprojection;
  zeroReprojection.triangulation.maxReprojectionErrorPixels = 0.0;
  expectRejected(zeroReprojection);

  EXPECT_NO_THROW(mapping::LocalMapper{});
}

TEST(LocalMapper, ConfigIsReturnedVerbatim) {
  mapping::LocalMapperConfig config;
  config.maxCovisibleKeyFrames = 3;
  config.searchRadiusPixels = 12.5;
  config.maxHammingDistance = 40;
  config.nnRatio = 0.6;
  config.triangulation.minParallaxDegrees = 2.5;

  const mapping::LocalMapper mapper(config);
  EXPECT_EQ(mapper.config().maxCovisibleKeyFrames, 3U);
  EXPECT_DOUBLE_EQ(mapper.config().searchRadiusPixels, 12.5);
  EXPECT_EQ(mapper.config().maxHammingDistance, 40);
  EXPECT_DOUBLE_EQ(mapper.config().nnRatio, 0.6);
  EXPECT_DOUBLE_EQ(mapper.config().triangulation.minParallaxDegrees, 2.5);
}

TEST(LocalMapper, DefaultsMatchSampleYaml) {
  // 与 config/tum_rgbd.yaml 的 LocalMapping 段对齐：改默认值时必须同步改配置，
  // 否则「跑配置」和「跑默认」会给出不同的地图。
  const mapping::LocalMapperConfig config;
  EXPECT_DOUBLE_EQ(config.triangulation.minParallaxDegrees, 1.0);
  EXPECT_DOUBLE_EQ(config.triangulation.maxReprojectionErrorPixels, 4.0);
  EXPECT_EQ(config.maxCovisibleKeyFrames, 10U);
  EXPECT_DOUBLE_EQ(config.searchRadiusPixels, 30.0);
}

}  // namespace
}  // namespace sfc_slam
