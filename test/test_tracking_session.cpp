/**
 * @file test_tracking_session.cpp
 * @brief 跟踪状态机单测：连续丢帧进 LOST、不产生脏地图、重定位占位可调用。
 *
 * 这里测的是「状态迁移」，不是位姿精度——单帧精度归 test_tracker.cpp。
 * 因此失败帧用「整帧描述子错开」制造，成功帧用同一套夹具，两边都不依赖随机性。
 */

#include "tracking/tracking_session.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

#include "map/map.h"
#include "tracker_fixture.h"

namespace sfc_slam {
namespace {

using test::addReferenceKeyFrame;
using test::lenientTrackerConfig;
using test::makeCamera;
using test::makePose;
using test::makeTrackInput;
using test::makeTrackingFixture;
using test::observeFrame;
using test::TrackingFixture;

using tracking::describeTrackingState;
using tracking::SessionError;
using tracking::SessionErrorCode;
using tracking::SessionOutcome;
using tracking::SessionResult;
using tracking::TrackingSession;
using tracking::TrackingSessionConfig;
using tracking::TrackingState;
using tracking::TrackResult;

/// 40 度（弧度）。MSVC 的 M_PI 需要 _USE_MATH_DEFINES，测试里直接用常量更省事。
constexpr double kFortyDegrees = 40.0 * 3.14159265358979323846 / 180.0;

/// 一套可复用的跟踪场景：相机、参考关键帧位姿、合成点集。
struct SessionRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);

  /// 一份必然成功的帧观测（描述子与参考帧一致）。
  [[nodiscard]] features::Features goodFeatures() const {
    const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
    return observeFrame(camera, truth, fixture.points, 0);
  }

  /// 一份必然失败的帧观测（整帧描述子错开，匹配不到任何地图点）。
  [[nodiscard]] features::Features badFeatures() const {
    const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.08, 0.0, 0.0));
    return observeFrame(camera, truth, fixture.points, 9999);
  }
};

/// 建一次地图，之后反复取「好帧/坏帧」的输入。
class SessionHarness {
 public:
  SessionHarness()
      : mMap(),
        mReference(addReferenceKeyFrame(mMap, mRig.fixture, mRig.camera, 0.0)) {}

  /// 造一个会话；`lostThreshold` 即连续失败多少帧判丢失。
  [[nodiscard]] TrackingSession makeSession(int lostThreshold = 3,
                                             bool retryWithFallbackPoses = true) const {
    TrackingSessionConfig config;
    config.lostAfterConsecutiveFailures = lostThreshold;
    config.retryWithFallbackPoses = retryWithFallbackPoses;
    return TrackingSession{tracking::Tracker{lenientTrackerConfig()}, config};
  }

  /// 好特征 + 任意位姿初值：用来制造「特征没问题，只是初值跑飞」的帧。
  [[nodiscard]] tracking::TrackInput goodWithInitialPose(double timestamp,
                                                         const utils::Mat4& initialPose) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.goodFeatures(), timestamp, initialPose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  /// 成功帧的输入。带上地图：重定位要在地图里检索候选关键帧。
  [[nodiscard]] tracking::TrackInput good(double timestamp) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.goodFeatures(), timestamp, mRig.referencePose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  /// 失败帧的输入。
  [[nodiscard]] tracking::TrackInput bad(double timestamp) const {
    tracking::TrackInput input =
        makeTrackInput(mRig.badFeatures(), timestamp, mRig.referencePose, mReference, mRig.camera);
    input.map = &mMap;
    return input;
  }

  [[nodiscard]] const map::Map& map() const { return mMap; }

 private:
  SessionRig mRig;
  map::Map mMap;
  const map::KeyFrame* mReference = nullptr;
};

/// 断言结果是成功，并取出跟踪结果。
[[nodiscard]] std::optional<TrackResult> trackResultOf(const SessionOutcome& outcome) {
  if (!std::holds_alternative<TrackResult>(outcome)) {
    return std::nullopt;
  }
  return std::get<TrackResult>(outcome);
}

/// 断言结果是单帧跟踪错误。
[[nodiscard]] const tracking::TrackingError* trackerErrorOf(const SessionOutcome& outcome) {
  return std::get_if<tracking::TrackingError>(&outcome);
}

/// 断言结果是会话级错误。
[[nodiscard]] const SessionError* sessionErrorOf(const SessionOutcome& outcome) {
  return std::get_if<SessionError>(&outcome);
}

/// 推进一帧但不关心本帧结果（多数用例只关心状态迁移）。`process` 标了 nodiscard，
/// 直接丢弃返回值会在 /W4 下报 C4834，所以统一走这里。
void advance(TrackingSession& session, const tracking::TrackInput& input) {
  const SessionResult ignored = session.process(input);
  static_cast<void>(ignored);
}

// ---------------------------------------------------------------- 正常跟踪

/// 成功的帧不该改变状态，也不该累加失败计数。
TEST(TrackingSession, StaysTrackingOnSuccess) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession();

  const SessionResult result = session.process(harness.good(1.0));
  EXPECT_EQ(result.state, TrackingState::kTracking);
  EXPECT_EQ(result.consecutiveFailures, 0);
  EXPECT_FALSE(result.enteredLost);
  EXPECT_TRUE(trackResultOf(result.outcome).has_value());
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(session.consecutiveFailures(), 0);
}

/// 单帧失败不该立刻判丢失：遮挡、模糊是常态，立刻判会让轨迹频繁断裂。
TEST(TrackingSession, SingleFailureKeepsTracking) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  const SessionResult result = session.process(harness.bad(1.0));
  EXPECT_EQ(result.state, TrackingState::kTracking);
  EXPECT_EQ(result.consecutiveFailures, 1);
  EXPECT_FALSE(result.enteredLost);
  EXPECT_NE(trackerErrorOf(result.outcome), nullptr);
  EXPECT_EQ(session.consecutiveFailures(), 1);
}

/// 成功一帧必须把连续失败计数清零，否则「断续失败」会被累计成丢失。
TEST(TrackingSession, SuccessResetsFailureCounter) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  advance(session, harness.bad(1.0));
  advance(session, harness.bad(2.0));
  EXPECT_EQ(session.consecutiveFailures(), 2);

  const SessionResult recovered = session.process(harness.good(3.0));
  EXPECT_EQ(recovered.state, TrackingState::kTracking);
  EXPECT_EQ(recovered.consecutiveFailures, 0);

  // 再失败一次只是重新从头计，不该直接判丢失。
  const SessionResult again = session.process(harness.bad(4.0));
  EXPECT_EQ(again.state, TrackingState::kTracking);
  EXPECT_EQ(again.consecutiveFailures, 1);
}

// ---------------------------------------------------------------- 备用初值阶梯

/// 初值跑飞时用「上一帧成功位姿」重试：实测外推失效会让对应数从几百掉到 1。
TEST(TrackingSession, 预测初值失效时改用上一帧位姿恢复) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  const SessionResult first = session.process(harness.good(1.0));
  ASSERT_TRUE(trackResultOf(first.outcome).has_value());

  // 第二帧特征完全正常，只有预测初值偏了 40 度偏航 + 0.5 米平移。
  const utils::Mat4 wild = makePose(0.0, 0.0, kFortyDegrees, Eigen::Vector3d(0.5, 0.0, 0.0));
  const SessionResult second = session.process(harness.goodWithInitialPose(2.0, wild));

  EXPECT_TRUE(trackResultOf(second.outcome).has_value())
      << "备用初值没能恢复跟踪：本帧错误 = "
      << (trackerErrorOf(second.outcome) != nullptr
              ? trackerErrorOf(second.outcome)->describe()
              : std::string("n/a"));
  EXPECT_EQ(second.consecutiveFailures, 0);
  EXPECT_EQ(second.state, TrackingState::kTracking);
}

/// 关掉重试后同一帧就必然失败：证明上面那条确实是被阶梯救回来的，不是巧合。
TEST(TrackingSession, 关闭重试时同样的初值直接失败) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3, /*retryWithFallbackPoses=*/false);

  advance(session, harness.good(1.0));
  const utils::Mat4 wild = makePose(0.0, 0.0, kFortyDegrees, Eigen::Vector3d(0.5, 0.0, 0.0));
  const SessionResult second = session.process(harness.goodWithInitialPose(2.0, wild));

  EXPECT_EQ(trackerErrorOf(second.outcome) != nullptr, true);
  EXPECT_EQ(second.consecutiveFailures, 1);
}

/// 会话的第一帧还没有「上一帧位姿」，此时阶梯退到参考关键帧位姿。
TEST(TrackingSession, 首帧失败时用参考帧位姿恢复) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  const utils::Mat4 wild = makePose(0.0, 0.0, kFortyDegrees, Eigen::Vector3d(0.5, 0.0, 0.0));
  const SessionResult first = session.process(harness.goodWithInitialPose(1.0, wild));

  EXPECT_TRUE(trackResultOf(first.outcome).has_value());
  EXPECT_EQ(first.consecutiveFailures, 0);
}

/// 所有假设都救不回来时，仍只算一帧失败：阶梯不得把失败计数放大成 3 倍。
TEST(TrackingSession, 全阶梯失败仍只算一帧失败) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  const SessionResult result = session.process(harness.bad(1.0));
  EXPECT_NE(trackerErrorOf(result.outcome), nullptr);
  EXPECT_EQ(result.consecutiveFailures, 1);
  EXPECT_EQ(result.state, TrackingState::kTracking);
}

// ---------------------------------------------------------------- 进入 LOST

/// 连续失败达到阈值的那一帧必须转 LOST，且 `enteredLost` 只在这一帧为 true。
TEST(TrackingSession, EntersLostOnThreshold) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  EXPECT_FALSE(session.process(harness.bad(1.0)).enteredLost);
  EXPECT_FALSE(session.process(harness.bad(2.0)).enteredLost);

  const SessionResult third = session.process(harness.bad(3.0));
  EXPECT_TRUE(third.enteredLost);
  EXPECT_EQ(third.state, TrackingState::kLost);
  EXPECT_EQ(session.state(), TrackingState::kLost);

  // 之后的帧不再报「刚进入」。
  const SessionResult fourth = session.process(harness.bad(4.0));
  EXPECT_FALSE(fourth.enteredLost);
  EXPECT_EQ(fourth.state, TrackingState::kLost);
}

/// 阈值为 1 时第一帧失败就转 LOST（边界情形）。
TEST(TrackingSession, ThresholdOfOneEntersLostImmediately) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);

  const SessionResult result = session.process(harness.bad(1.0));
  EXPECT_TRUE(result.enteredLost);
  EXPECT_EQ(result.state, TrackingState::kLost);
}

/// LOST 之后遇到「认得出的帧」必须自己站起来：这正是 P0-1 的目的。
///
/// 首版在 LOST 下直接拒绝一切输入，desk2 的 632/633 就是这么来的——丢一帧之后
/// 剩下的帧全被当成无效帧，轨迹断在那里。现在 LOST 的每一帧都会试一次重定位：
/// 地图仍然完好，只要当前帧还看得见地图里的东西就应该能接上。
TEST(TrackingSession, LostRecoversWhenFrameMatchesMap) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);

  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  const SessionResult afterGood = session.process(harness.good(2.0));
  EXPECT_EQ(afterGood.state, TrackingState::kTracking);
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(afterGood.consecutiveFailures, 0);
  EXPECT_TRUE(afterGood.relocalized);
  const std::optional<TrackResult> recovered = trackResultOf(afterGood.outcome);
  ASSERT_TRUE(recovered.has_value()) << "重定位应给出成功结果";
  EXPECT_TRUE(recovered->relocalized);
  EXPECT_GT(recovered->relocalizedKeyFrameId, 0u);
  EXPECT_GT(recovered->inlierCount, 0u);
}

/// LOST 下遇到认不出的帧仍然保持 LOST，并且报的是会话级错误（不是单帧错误）。
TEST(TrackingSession, LostStaysLostWhenFrameDoesNotMatchMap) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);

  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  const SessionResult result = session.process(harness.bad(2.0));
  EXPECT_EQ(result.state, TrackingState::kLost);
  EXPECT_FALSE(result.relocalized);
  EXPECT_EQ(trackerErrorOf(result.outcome), nullptr);
  const SessionError* error = sessionErrorOf(result.outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kLost);
  // 失败原因要能追到重定位这一层，否则日志里只剩「丢失」两个字。
  EXPECT_NE(error->describe().find("重定位"), std::string::npos);
}

/// LOST 下不调用跟踪器：输入本身非法时也应报 `kLost`，而不是 `kInvalidInput`。
TEST(TrackingSession, LostShortCircuitsBeforeTrackerValidation) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);
  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  tracking::TrackInput invalid = harness.good(2.0);
  invalid.camera = nullptr;  // 跟踪器本会以 kInvalidInput 拒绝
  const SessionResult result = session.process(invalid);
  const SessionError* error = sessionErrorOf(result.outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kLost);
  EXPECT_EQ(trackerErrorOf(result.outcome), nullptr);
}

/// 失败计数在 LOST 后停在阈值上，不该无限累加。
TEST(TrackingSession, FailureCounterSaturatesInLost) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(2);

  advance(session, harness.bad(1.0));
  advance(session, harness.bad(2.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);
  const std::size_t atThreshold = session.consecutiveFailures();

  for (int frame = 3; frame <= 6; ++frame) {
    advance(session, harness.bad(static_cast<double>(frame)));
  }
  EXPECT_EQ(session.consecutiveFailures(), atThreshold);
}

// ---------------------------------------------------------------- 地图不受影响

/// 连续丢帧不能改地图：跟踪只读观测，失败更不该留下半成品。
TEST(TrackingSession, LostLeavesMapUntouched) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(2);
  const auto revisionBefore = harness.map().revision();
  const std::size_t keyFramesBefore = harness.map().keyFrameCount();
  const std::size_t mapPointsBefore = harness.map().mapPointCount();

  for (int frame = 1; frame <= 5; ++frame) {
    advance(session, harness.bad(static_cast<double>(frame)));
  }

  EXPECT_EQ(session.state(), TrackingState::kLost);
  EXPECT_EQ(harness.map().revision(), revisionBefore);
  EXPECT_EQ(harness.map().keyFrameCount(), keyFramesBefore);
  EXPECT_EQ(harness.map().mapPointCount(), mapPointsBefore);
}

// ---------------------------------------------------------------- 重定位接口与重置

/// LOST 下直接调重定位：认得出的帧必须给出位姿，且**不改**会话状态（纯查询）。
TEST(TrackingSession, RelocalizeReturnsPoseForKnownFrame) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);
  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  const SessionOutcome outcome = session.relocalize(harness.good(2.0));
  const std::optional<TrackResult> recovered = trackResultOf(outcome);
  ASSERT_TRUE(recovered.has_value()) << "重定位应认回当前帧";
  EXPECT_TRUE(recovered->relocalized);

  // 状态迁移归 process() 独占：单独调 relocalize 不能把会话改回 TRACKING。
  EXPECT_EQ(session.state(), TrackingState::kLost);
}

/// 认不出的帧：明确报「重定位未认回」，而不是假装成功。
TEST(TrackingSession, RelocalizeReportsFailureForUnknownFrame) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);
  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  // 必须先落到具名变量：`sessionErrorOf(临时 variant)` 会让返回的指针指向已销毁的临时对象。
  const SessionOutcome outcome = session.relocalize(harness.bad(2.0));
  const SessionError* error = sessionErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kRelocalizationUnavailable);
  EXPECT_NE(error->describe().find("重定位"), std::string::npos) << error->describe();
}

/// 没有地图就没法重定位：必须说清缺什么，而不是笼统地「失败」。
TEST(TrackingSession, RelocalizeWithoutMapReportsWhichPartIsMissing) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession();

  tracking::TrackInput input = harness.good(1.0);
  input.map = nullptr;
  const SessionOutcome outcome = session.relocalize(input);
  const SessionError* error = sessionErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kRelocalizationUnavailable);
  EXPECT_NE(error->describe().find("地图"), std::string::npos) << error->describe();
}

/// TRACKING 状态下也能调（便于上层主动校对），同样不改状态。
TEST(TrackingSession, RelocalizeIsCallableWhileTracking) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession();
  const SessionOutcome outcome = session.relocalize(harness.good(1.0));
  EXPECT_TRUE(trackResultOf(outcome).has_value());
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(session.consecutiveFailures(), 0u);
}

/// `reset()` 回到 TRACKING 并清零计数，之后正常帧应能继续跟踪。
TEST(TrackingSession, ResetRecoversTracking) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(2);

  advance(session, harness.bad(1.0));
  advance(session, harness.bad(2.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  session.reset();
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(session.consecutiveFailures(), 0);

  const SessionResult result = session.process(harness.good(3.0));
  EXPECT_EQ(result.state, TrackingState::kTracking);
  EXPECT_TRUE(trackResultOf(result.outcome).has_value());
}

// ---------------------------------------------------------------- 文案与配置

/// 状态文本用于日志，必须能区分两个状态。
TEST(TrackingSession, DescribeTrackingStateIsReadable) {
  EXPECT_EQ(describeTrackingState(TrackingState::kTracking), "TRACKING");
  EXPECT_EQ(describeTrackingState(TrackingState::kLost), "LOST");
}

/// 会话错误文案要说明下一步该做什么，而不是只报「出错了」。
TEST(TrackingSession, SessionErrorMessagesExplainTheCause) {
  SessionError lost;
  lost.code = SessionErrorCode::kLost;
  lost.message = "跟踪已丢失，本帧不尝试跟踪，需先重定位";
  EXPECT_NE(lost.describe().find("丢失"), std::string::npos);

  SessionError unavailable;
  unavailable.code = SessionErrorCode::kRelocalizationUnavailable;
  unavailable.message = "重定位尚未实现（P6.4 占位），需上层决定从当前帧重建跟踪";
  EXPECT_NE(unavailable.describe().find("未实现"), std::string::npos);
}

/// 阈值为 0 会让「第一帧就丢」，属配置错误，构造期就该抛。
TEST(TrackingSession, RejectsNonPositiveLostThreshold) {
  TrackingSessionConfig config;
  config.lostAfterConsecutiveFailures = 0;
  EXPECT_THROW(TrackingSession{config}, std::invalid_argument);
}

/// `config()` 必须原样返回构造时的阈值。
TEST(TrackingSession, ConfigIsReturnedVerbatim) {
  SessionHarness harness;
  const TrackingSession session = harness.makeSession(7);
  EXPECT_EQ(session.config().lostAfterConsecutiveFailures, 7);
}

/// 默认阈值应为 3（连续三帧失败才判丢失）。
TEST(TrackingSession, DefaultConfigUsesThreeFailures) {
  const TrackingSession session{tracking::Tracker{lenientTrackerConfig()}};
  EXPECT_EQ(session.config().lostAfterConsecutiveFailures, 3);
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(session.consecutiveFailures(), 0);
}

}  // namespace
}  // namespace sfc_slam
