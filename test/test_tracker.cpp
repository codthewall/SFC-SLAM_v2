/**
 * @file test_tracker.cpp
 * @brief 跟踪正常路径：合成连续帧下位姿误差是否落在阈值内。
 *
 * 数据集都是「已知真值的合成帧」：点在参考帧前方随机撒开，当前帧的像素由
 * 真值位姿精确投影得到，因此测出来的误差只可能来自跟踪本身，不含数据噪声。
 * 加噪的那条用例另外标明了噪声强度，避免「误差 3 毫米到底算好还是算坏」失焦。
 *
 * 阈值取 1e-4 米 / 1e-4 弧度：真实数据上这个量级没有意义，但对无噪声的合成帧
 * 它是「求解方向写错」与「求解正确」之间的分水岭——投影用错 `Rᵀ(X_w − t)`
 * 或 PnP 外参忘了取逆时，误差会是米级，而不是毫米级。
 */

#include <gtest/gtest.h>

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/map.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "tracker_fixture.h"
#include "tracking/motion_model.h"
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
using test::trackErrorText;
using test::trackResultOf;
using test::TrackingFixture;

/// 无噪声合成帧上的平移误差上限（米）。
constexpr double kTranslationToleranceMeters = 1e-4;
/// 无噪声合成帧上的旋转误差上限（弧度）。
constexpr double kRotationToleranceRadians = 1e-4;

/// 从零位姿出发跟踪一帧，返回结果（失败时由调用方断言）。
tracking::TrackOutcome trackFromScratch(const tracking::Tracker& tracker,
                                        const camera::PinholeRgbdCamera& camera,
                                        const TrackingFixture& fixture,
                                        const map::KeyFrame* reference,
                                        const utils::Mat4& truth) {
  const features::Features observed = observeFrame(camera, truth, fixture.points, 0);
  return tracker.track(makeTrackInput(observed, 1.0, fixture.referencePose, reference, camera));
}

/// 断言一次成功的跟踪在位姿精度上达标，失败时打印真实错误。
void expectPoseWithinTolerance(const tracking::TrackOutcome& outcome, const utils::Mat4& truth) {
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_LT(test::translationError(truth, result->pose), kTranslationToleranceMeters);
  EXPECT_LT(test::rotationError(truth, result->pose), kRotationToleranceRadians);
}

/**
 * @brief 最朴素的一帧：初值取参考帧位姿，真实运动 0.08 米。
 *
 * 运动量刻意选在「投影位移十几像素」这个区间：它小于搜索半径，
 * 所以不依赖恒速模型也能匹配上，单独验证 PnP + BA 的求解正确性。
 */
TEST(Tracker, TracksTranslationFromReferencePoseInitialGuess) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);
  ASSERT_GT(fixture.points.size(), 40u);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  expectPoseWithinTolerance(trackFromScratch(tracker, camera, fixture, reference, truth), truth);
}

/**
 * @brief 运动量超过搜索半径：只有位姿初值准确时才能匹配上。
 *
 * 0.3 米在 2.75 米深度上对应约 56 像素位移，远超 20 像素搜索半径。
 * 这条用例证明「恒速模型给的初值不是可选项」——把预测拿掉，匹配阶段就空了，
 * 相对地，给对初值后求解精度应与小运动时一致。
 */
TEST(Tracker, TracksLargeMotionFromPredictedInitialPose) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.30, 0.0, 0.0));
  const features::Features observed = observeFrame(camera, truth, fixture.points, 0);
  expectPoseWithinTolerance(
      tracker.track(makeTrackInput(observed, 1.0, truth, reference, camera)), truth);
}

/// 小角度旋转（0.02 弧度）同样要从参考帧位姿出发被解出来。
TEST(Tracker, RecoversSmallRotation) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.02, Eigen::Vector3d(0.03, -0.02, 0.01));
  expectPoseWithinTolerance(trackFromScratch(tracker, camera, fixture, reference, truth), truth);
}

/**
 * @brief 无噪声时每个匹配都应是内点，且 motion-only BA 必须真的跑过。
 *
 * 分开断言 refined 与内点数：只检查位姿精度的话，「BA 从未生效」
 * 也能因为 PnP 恰好很准而通过，那一段代码就永远没有覆盖。
 */
TEST(Tracker, RefinesWithMotionOnlyBaAndKeepsAllInliers) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  tracking::TrackerConfig config = test::lenientTrackerConfig();
  const tracking::Tracker tracker{config};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  const tracking::TrackOutcome outcome =
      trackFromScratch(tracker, camera, fixture, reference, truth);

  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_TRUE(result->refined);
  EXPECT_EQ(result->inlierCount, result->correspondenceCount);
  EXPECT_GT(result->correspondenceCount, 0u);
}

/// 注入空优化后端时跳过精化，但仍必须给出可用的 PnP 位姿。
TEST(Tracker, WithoutOptimizerKeepsPnpPose) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig(), nullptr};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  const tracking::TrackOutcome outcome =
      trackFromScratch(tracker, camera, fixture, reference, truth);

  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_FALSE(result->refined);
  EXPECT_LT(test::translationError(truth, result->pose), kTranslationToleranceMeters);
  EXPECT_LT(test::rotationError(truth, result->pose), kRotationToleranceRadians);
}

/**
 * @brief 统计口径自洽：投影跳过 + 匹配跳过 + 成功匹配 = 参考帧观测总数。
 *
 * 落单或在两处重复计数的点不会让位姿误差变大，只会让日志里的数字骗人，
 * 所以这条必须单独钉住。
 */
TEST(Tracker, CorrespondenceStatisticsAreConsistent) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  const std::optional<tracking::TrackResult> result =
      trackResultOf(trackFromScratch(tracker, camera, fixture, reference, truth));
  ASSERT_TRUE(result.has_value());

  EXPECT_EQ(result->correspondenceCount + result->skippedProjection + result->skippedMatch,
            reference->observationCount());
  EXPECT_EQ(result->skippedProjection, 0u);
}

/// 0.5 像素的观测噪声下，位姿误差应在毫米级（40+ 个点平均掉噪声）。
TEST(Tracker, TracksUnderPixelNoise) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  features::Features observed = observeFrame(camera, truth, fixture.points, 0);

  // 噪声直接加到特征像素上：注意不重算 bearing，跟踪只用像素与描述子。
  test::DeterministicRandom random(7788u);
  for (features::KeyPoint& keyPoint : observed.keyPoints) {
    keyPoint.pixel += Eigen::Vector2d(0.5 * random.symmetric(), 0.5 * random.symmetric());
  }

  const tracking::TrackOutcome outcome =
      tracker.track(makeTrackInput(observed, 1.0, fixture.referencePose, reference, camera));
  const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
  ASSERT_TRUE(result.has_value()) << trackErrorText(outcome);
  EXPECT_LT(test::translationError(truth, result->pose), 5e-3);
  EXPECT_LT(test::rotationError(truth, result->pose), 1e-3);
}

/**
 * @brief 连续帧：恒速模型给初值，逐帧跟踪都应达标。
 *
 * 这是 PLAN P6.2 的验收场景——单帧精度再高，若模型外推每帧偏一点，
 * 第三帧就会因为初值超出搜索半径而丢。三帧足够暴露 α=2 的外推错误。
 */
TEST(Tracker, TracksConsecutiveFramesWithMotionModel) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  tracking::MotionModel model;
  model.update(0.0, referencePose);

  const Eigen::Vector3d velocity(0.06, 0.01, 0.0);
  for (int frame = 1; frame <= 3; ++frame) {
    const double timestamp = static_cast<double>(frame);
    const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, velocity * timestamp);

    // 第 1 帧只有一个采样点，速度还估不出来，模型必然返回空——这是设计使然，
    // 不是缺陷：此时只能退化成「零速度假设」，直接拿参考帧位姿当初值。
    // 从第 2 帧起有历史了，必须给出预测，否则就是外推公式写错了。
    const std::optional<utils::Mat4> predicted = model.predict(timestamp);
    if (frame == 1) {
      ASSERT_FALSE(predicted.has_value()) << "第 1 帧不该凭空给出速度预测";
    } else {
      ASSERT_TRUE(predicted.has_value()) << "第 " << frame << " 帧缺少预测初值";
    }
    const utils::Mat4 initialPose = predicted.value_or(referencePose);

    const features::Features observed = observeFrame(camera, truth, fixture.points, 0);
    const tracking::TrackOutcome outcome =
        tracker.track(makeTrackInput(observed, timestamp, initialPose, reference, camera));
    const std::optional<tracking::TrackResult> result = trackResultOf(outcome);
    ASSERT_TRUE(result.has_value()) << "第 " << frame << " 帧：" << trackErrorText(outcome);
    EXPECT_LT(test::translationError(truth, result->pose), kTranslationToleranceMeters)
        << "第 " << frame << " 帧";
    EXPECT_LT(test::rotationError(truth, result->pose), kRotationToleranceRadians)
        << "第 " << frame << " 帧";

    model.update(timestamp, result->pose);
  }
}

/// 同一输入重复跟踪必须得到同一结果（RANSAC 内部若引入未定序容器会破坏这点）。
TEST(Tracker, TrackingIsRepeatable) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  map::Map map;
  const map::KeyFrame* reference = addReferenceKeyFrame(map, fixture, camera, 0.0);
  ASSERT_NE(reference, nullptr);

  const tracking::Tracker tracker{test::lenientTrackerConfig()};
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
  const features::Features observed = observeFrame(camera, truth, fixture.points, 0);
  const tracking::TrackInput input =
      makeTrackInput(observed, 1.0, fixture.referencePose, reference, camera);

  const std::optional<tracking::TrackResult> first = trackResultOf(tracker.track(input));
  const std::optional<tracking::TrackResult> second = trackResultOf(tracker.track(input));
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(second.has_value());
  EXPECT_LT((first->pose - second->pose).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_EQ(first->inlierCount, second->inlierCount);
}

}  // namespace
}  // namespace sfc_slam
