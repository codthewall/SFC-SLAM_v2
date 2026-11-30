/**
 * @file test_tracking_session_relocalization.cpp
 * @brief 丢失后的重定位恢复：LOST 逐帧重试、阈值内的提前恢复、纯查询接口不改状态。
 *
 * 从 test_tracking_session.cpp 拆出来的子主题（R-002）：这里的每一条都依赖
 * 「地图里有关键帧」这一前提，而状态机本身不需要。混在一起时，改了重定位质量门
 * 会让状态机用例跟着红，看不出是谁坏了。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <optional>
#include <string>

#include "tracking_session_fixture.h"

namespace sfc_slam {
namespace {

using test::advance;
using test::SessionHarness;
using test::sessionErrorOf;
using test::SessionErrorCode;
using test::trackerErrorOf;
using test::trackResultOf;
using test::TrackingSession;
using test::TrackingState;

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

  const tracking::SessionResult afterGood = session.process(harness.good(2.0));
  EXPECT_EQ(afterGood.state, TrackingState::kTracking);
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(afterGood.consecutiveFailures, 0);
  EXPECT_TRUE(afterGood.relocalized);
  const std::optional<tracking::TrackResult> recovered = trackResultOf(afterGood.outcome);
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

  const tracking::SessionResult result = session.process(harness.bad(2.0));
  EXPECT_EQ(result.state, TrackingState::kLost);
  EXPECT_FALSE(result.relocalized);
  EXPECT_EQ(trackerErrorOf(result.outcome), nullptr);
  const auto* error = sessionErrorOf(result.outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kLost);
  // 失败原因要能追到重定位这一层，否则日志里只剩「丢失」两个字。
  EXPECT_NE(error->describe().find("重定位"), std::string::npos);
}

/// 还没到丢失阈值就先试重定位：省掉「必须连丢三帧」的两帧空转。
///
/// 这条是 `relocalizeAfterConsecutiveFailures = 2` 的直接验收：第 2 帧失败后
/// 立即用重定位恢复，因此第 3 帧不必经历「先判 LOST 再恢复」的来回。
TEST(TrackingSession, RecoversBeforeLostThresholdIsReached) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(3);

  advance(session, harness.bad(1.0));
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  advance(session, harness.bad(2.0));
  EXPECT_EQ(session.state(), TrackingState::kTracking);

  const tracking::SessionResult recovered = session.process(harness.good(3.0));
  EXPECT_EQ(recovered.state, TrackingState::kTracking);
  EXPECT_EQ(recovered.consecutiveFailures, 0);
}

/// LOST 下直接调重定位：认得出的帧必须给出位姿，且**不改**会话状态（纯查询）。
TEST(TrackingSession, RelocalizeReturnsPoseForKnownFrame) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession(1);
  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  const tracking::SessionOutcome outcome = session.relocalize(harness.good(2.0));
  const std::optional<tracking::TrackResult> recovered = trackResultOf(outcome);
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
  const tracking::SessionOutcome outcome = session.relocalize(harness.bad(2.0));
  const auto* error = sessionErrorOf(outcome);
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
  const tracking::SessionOutcome outcome = session.relocalize(input);
  const auto* error = sessionErrorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SessionErrorCode::kRelocalizationUnavailable);
  EXPECT_NE(error->describe().find("地图"), std::string::npos) << error->describe();
}

/// TRACKING 状态下也能调（便于上层主动校对），同样不改状态。
TEST(TrackingSession, RelocalizeIsCallableWhileTracking) {
  SessionHarness harness;
  TrackingSession session = harness.makeSession();
  const tracking::SessionOutcome outcome = session.relocalize(harness.good(1.0));
  EXPECT_TRUE(trackResultOf(outcome).has_value());
  EXPECT_EQ(session.state(), TrackingState::kTracking);
  EXPECT_EQ(session.consecutiveFailures(), 0u);
}

/// 关掉重定位开关时，LOST 不可恢复：功能开关必须真的能关掉。
TEST(TrackingSession, DisabledRelocalizationKeepsSessionLost) {
  SessionHarness harness;
  tracking::TrackingSessionConfig config = harness.makeSession(1).config();
  config.relocalizationEnabled = false;
  tracking::TrackingSession session{tracking::Tracker{test::lenientTrackerConfig()}, config};

  advance(session, harness.bad(1.0));
  ASSERT_EQ(session.state(), TrackingState::kLost);

  const tracking::SessionResult result = session.process(harness.good(2.0));
  EXPECT_EQ(result.state, TrackingState::kLost);
  EXPECT_FALSE(result.relocalized);
}

}  // namespace
}  // namespace sfc_slam
