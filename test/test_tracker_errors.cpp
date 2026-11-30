/**
 * @file test_tracker_errors.cpp
 * @brief 跟踪失败路径：每条验收里「判定失败并进入丢失分支」的判据。
 *
 * 失败路径是每帧都可能走的分支，比成功路径更常被触发，所以逐条钉住：
 * 哪个输入缺陷对应哪个错误码，而不是统统退化成一句「跟踪失败」。
 *
 * 统一的附加断言是「失败不写地图」：Tracker 本身不改地图结构，一旦它开始
 * 顺手清理坏点，这条断言会立即失败——这正是我们要拦住的耦合。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Core>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "synthetic_geometry.h"
#include "tracker_fixture.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using test::addReferenceKeyFrame;
using test::makeCamera;
using test::makePose;
using test::makeTrackInput;
using test::makeTrackingFixture;
using test::observeFrame;
using test::trackErrorOf;
using test::trackErrorText;
using test::TrackingFixture;

/// 断言跟踪失败、错误码符合预期、且地图未被改动。
void expectFailure(const tracking::TrackOutcome& outcome, tracking::TrackingErrorCode expected,
                   const map::Map& map, std::uint64_t revisionBefore) {
  const std::optional<tracking::TrackingError> error = trackErrorOf(outcome);
  ASSERT_TRUE(error.has_value()) << "期望失败，实际成功";
  EXPECT_EQ(error->code, expected) << trackErrorText(outcome);
  EXPECT_FALSE(error->describe().empty());
  EXPECT_EQ(map.revision(), revisionBefore) << "跟踪失败不应改动地图";
}

/**
 * @brief 搭好一套可用场景，供各条失败用例只改一个变量。
 *
 * 场景本身必须是「能成功」的（见 test_tracker.cpp），否则这里测的就不是
 * 单点缺陷，而是「构造本身就坏了」。
 */
struct TrackingRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  TrackingFixture fixture;
  utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
};

TrackingRig makeRig() {
  TrackingRig rig;
  rig.fixture = makeTrackingFixture(rig.camera, rig.referencePose, 80);
  return rig;
}

/// 一次合法跟踪的成功前置条件：把这些断言散落到各用例里会让失败信息失真。
void expectRigUsable(const tracking::TrackOutcome& outcome) {
  ASSERT_EQ(trackErrorOf(outcome), std::nullopt) << trackErrorText(outcome);
}

// ---------------------------------------------------------------------------
// 输入自相矛盾：这些是调用方错误，与场景质量无关。
// ---------------------------------------------------------------------------

TEST(TrackerErrors, RejectsNullCamera) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);
  input.camera = nullptr;

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kInvalidInput, map,
                map.revision());
}

TEST(TrackerErrors, RejectsNullReferenceFrame) {
  TrackingRig rig = makeRig();
  map::Map map;
  ASSERT_NE(addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0), nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, nullptr, rig.camera);

  const std::optional<tracking::TrackingError> error = trackErrorOf(tracker.track(input));
  ASSERT_TRUE(error.has_value());
  EXPECT_EQ(error->code, tracking::TrackingErrorCode::kNoReferenceFrame);
}

TEST(TrackerErrors, RejectsEmptyFeatureSet) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features empty;
  const tracking::TrackInput input =
      makeTrackInput(empty, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kInvalidInput, map,
                map.revision());
}

TEST(TrackerErrors, RejectsDescriptorRowCountMismatch) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  ASSERT_GT(observed.keyPoints.size(), 2u);
  // 少一行描述子：正是「特征提取与描述子计算脱节」时的现场形态。
  observed.descriptors = observed.descriptors.rowRange(0, 1);

  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kInvalidInput, map,
                map.revision());
}

TEST(TrackerErrors, RejectsNonRigidInitialPose) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);

  utils::Mat4 broken = rig.referencePose;
  broken(0, 0) = 2.0;  // 旋转块不再是正交阵
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, broken, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kInvalidInput, map,
                map.revision());
}

/// 混用两套内参时投影全偏，症状只是「内点很少」；必须在入口就拦下。
TEST(TrackerErrors, RejectsCameraInstanceMismatch) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const camera::PinholeRgbdCamera otherCamera = makeCamera();
  ASSERT_NE(&otherCamera, &rig.camera);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, otherCamera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kInvalidInput, map,
                map.revision());
}

// ---------------------------------------------------------------------------
// 场景质量不足：匹配失败了，不是调用方写错了。
// ---------------------------------------------------------------------------

/**
 * @brief 描述子全部对不上 → 没有 3D-2D 对应 → 丢失。
 *
 * 这正是「相机被挡住 / 大角度转场」时的现场：像素位置还在，但外观已经无关。
 */
TEST(TrackerErrors, TooFewProjectedWhenDescriptorsDoNotMatch) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);
  const std::uint64_t revision = map.revision();

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  // salt 让每个点的描述子整体错开，最近邻 Hamming 距离远超上限。
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 9999);
  ASSERT_EQ(observed.keyPoints.size(), rig.fixture.referenceFeatures.keyPoints.size());

  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kTooFewProjected, map,
                revision);
}

/**
 * @brief 搜索半径小于运动造成的像素位移 → 匹配不到 → 丢失。
 *
 * 0.3 米在约 2.75 米深度上对应约 56 像素位移；把半径压到 5 像素，
 * 「恒速模型没给对初值」就这样退化成跟踪失败。
 */
TEST(TrackerErrors, TooFewProjectedWhenSearchRadiusTooSmall) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);
  const std::uint64_t revision = map.revision();

  tracking::TrackerConfig config = test::lenientTrackerConfig();
  config.searchRadiusPixels = 5.0;
  const tracking::Tracker tracker{config};

  const utils::Mat4 far = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.30, 0.0, 0.0));
  const features::Features observed = observeFrame(rig.camera, far, rig.fixture.points, 0);
  // 初值仍取参考帧位姿：等于「没有运动模型，用上一帧位姿硬顶」。
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kTooFewProjected, map,
                revision);
}

/// 参考帧的所有点都被标坏 → 可用对应为零 → 丢失。
TEST(TrackerErrors, TooFewProjectedWhenAllMapPointsAreBad) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);
  // 编号从 1 开始单调递增（0 是无效哨兵），mapPoints() 只给 const 指针，
  // 标坏必须走按编号取的可写入口。
  for (std::uint64_t id = 1; id <= map.mapPointCount(); ++id) {
    map::MapPoint* mapPoint = map.mapPoint(id);
    ASSERT_NE(mapPoint, nullptr) << "编号 " << id << " 的地图点缺失";
    mapPoint->setBad();
  }
  const std::uint64_t revision = map.revision();

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kTooFewProjected, map,
                revision);
}

/**
 * @brief 内点下限调到场景达不到的高度 → kTooFewInliers。
 *
 * 与 kTooFewProjected 分开：此时对应是够的、PnP 也解出来了，只是「解的质量
 * 撑不过门槛」。这两个码在日志里含义完全不同（该调阈值 vs 该插关键帧）。
 */
TEST(TrackerErrors, TooFewInliersWhenThresholdExceedsAchievable) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);
  const std::uint64_t revision = map.revision();

  tracking::TrackerConfig config = test::lenientTrackerConfig();
  config.minInliers = 100000;
  const tracking::Tracker tracker{config};

  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  expectFailure(tracker.track(input), tracking::TrackingErrorCode::kTooFewInliers, map, revision);
}

/// 重投影阈值取得极小（1e-6 像素）时无噪声场景仍可能全部通过——这条确认阈值
/// 方向没写反：阈值越大内点越多，取得越严内点数只会减少或持平。
TEST(TrackerErrors, StricterReprojectionThresholdNeverIncreasesInliers) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera);

  tracking::TrackerConfig lenient = test::lenientTrackerConfig();
  lenient.refineWithBa = false;
  const tracking::Tracker looseTracker{lenient};

  tracking::TrackerConfig strict = lenient;
  strict.pnpReprojectionError = 1e-9;
  const tracking::Tracker strictTracker{strict};

  const std::optional<tracking::TrackResult> loose = test::trackResultOf(looseTracker.track(input));
  ASSERT_TRUE(loose.has_value());
  // 严格阈值下内点可能为 0，此时会走 kTooFewInliers（minInliers = 1）；
  // 两种结局都合法，但都不允许出现「比宽松阈值更多内点」。
  if (const std::optional<tracking::TrackResult> tight =
          test::trackResultOf(strictTracker.track(input))) {
    EXPECT_LE(tight->inlierCount, loose->inlierCount);
  }
}

// ---------------------------------------------------------------------------
// 参数校验：非法参数在构造时就要抛出，而不是留到运行期。
// ---------------------------------------------------------------------------

TEST(TrackerErrors, RejectsNonPositiveReprojectionError) {
  tracking::TrackerConfig config;
  config.pnpReprojectionError = 0.0;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNonPositivePnpIterations) {
  tracking::TrackerConfig config;
  config.pnpIterations = 0;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsOutOfRangeConfidence) {
  tracking::TrackerConfig low;
  low.pnpConfidence = 0.0;
  EXPECT_THROW(tracking::Tracker{low}, std::invalid_argument);

  tracking::TrackerConfig high;
  high.pnpConfidence = 1.0;
  EXPECT_THROW(tracking::Tracker{high}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNonPositiveMinInliers) {
  tracking::TrackerConfig config;
  config.minInliers = 0;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNonPositiveSearchRadius) {
  tracking::TrackerConfig config;
  config.searchRadiusPixels = 0.0;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNegativeHammingLimit) {
  tracking::TrackerConfig config;
  config.maxHammingDistance = -1;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNonPositiveCoarseRadiusScale) {
  tracking::TrackerConfig config;
  config.coarseSearchRadiusScale = 0.0;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

TEST(TrackerErrors, RejectsNegativeCoarseMinLevel) {
  tracking::TrackerConfig config;
  config.coarseMinLevel = -1;
  EXPECT_THROW(tracking::Tracker{config}, std::invalid_argument);
}

/// 金字塔匹配默认关闭、粗匹配半径是细匹配的两倍：这两个默认值决定了全量探针
/// 的可比性（打开会在 fr1_desk2 上把 ATE 从 0.0625 拉到 0.0855），必须有测试盯着。
TEST(TrackerErrors, PyramidMatchDefaultsMatchThePlan) {
  tracking::TrackerConfig config;
  EXPECT_FALSE(config.pyramidMatchEnabled);
  EXPECT_DOUBLE_EQ(config.coarseSearchRadiusScale, 2.0);
  EXPECT_EQ(config.coarseMinLevel, 2);
}

/// 默认参数必须能构造出来：默认值越界是「开箱即坏」，比任何单点 bug 更严重。
TEST(TrackerErrors, DefaultConfigConstructs) {
  EXPECT_NO_THROW(tracking::Tracker{});
}

/// 错误文案要能直接读：只说「失败」的话，日志里无法判断该改哪里。
TEST(TrackerErrors, ErrorMessagesExplainTheCause) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features empty;
  const tracking::TrackOutcome outcome =
      tracker.track(makeTrackInput(empty, 1.0, rig.referencePose, reference, rig.camera));

  const std::optional<tracking::TrackingError> error = trackErrorOf(outcome);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->describe().find("特征"), std::string::npos) << error->describe();
}

/**
 * @brief 成功路径的对照：同一套 rig 在参数合法时必须能跟踪成功。
 *
 * 没有这条，上面所有失败用例都可能因为「场景本身坏了」而假通过。
 */
TEST(TrackerErrors, RigSucceedsWithValidInput) {
  TrackingRig rig = makeRig();
  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, rig.fixture, rig.camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const features::Features observed = observeFrame(rig.camera, rig.truth, rig.fixture.points, 0);
  expectRigUsable(
      tracker.track(makeTrackInput(observed, 1.0, rig.referencePose, reference, rig.camera)));
}

}  // namespace
}  // namespace sfc_slam
