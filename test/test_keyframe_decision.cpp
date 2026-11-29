/**
 * @file test_keyframe_decision.cpp
 * @brief 关键帧插入判定的单测：三条闸门逐条命中 + 阈值边界。
 */

#include "tracking/keyframe_decision.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>

namespace sfc_slam {
namespace {

using tracking::KeyFrameDecider;
using tracking::KeyFrameDecision;
using tracking::KeyFrameDecisionConfig;
using tracking::KeyFrameDecisionInput;
using tracking::KeyFrameDecisionReason;

/// 三条闸门全部通过的输入（默认阈值 20 帧 / 0.9 / 0.25）。
[[nodiscard]] KeyFrameDecisionInput acceptedInput() {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 20;
  input.localMappingIdle = true;
  input.trackedMapPoints = 90;
  input.referenceMapPoints = 100;
  input.inlierCount = 50;
  input.correspondenceCount = 100;
  return input;
}

/// 宽阈值：让「只有被测闸门会拦」这件事成立，避免默认阈值顺带拦住别的。
[[nodiscard]] KeyFrameDecisionConfig lenientConfig() {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 1;
  config.minTrackedRatio = 0.0;
  config.minInlierRatio = 0.0;
  return config;
}

/// 只用默认阈值的判定器。
[[nodiscard]] KeyFrameDecision decideDefault(const KeyFrameDecisionInput& input) {
  return KeyFrameDecider{}.decide(input);
}

// ---------------------------------------------------------------- 正常路径

/// 三条闸门都满足时必须插入。
TEST(KeyFrameDecision, AcceptsWhenAllGatesPass) {
  const KeyFrameDecision decision = decideDefault(acceptedInput());
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
  EXPECT_DOUBLE_EQ(decision.trackedRatio, 0.9);
  EXPECT_DOUBLE_EQ(decision.inlierRatio, 0.5);
}

/// 比例刚好等于阈值（闭区间下界）时应通过——阈值是「不低于」而非「高于」。
TEST(KeyFrameDecision, RatiosEqualThresholdStillAccepted) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 90;   // 0.90 == minTrackedRatio
  input.inlierCount = 25;        // 0.25 == minInlierRatio
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
}

// ---------------------------------------------------------------- 闸门 1：帧数

/// 差一帧不足时必须拦下，且原因必须是 kTooSoon。
TEST(KeyFrameDecision, RejectsWhenOneFrameTooSoon) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 19;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooSoon);
}

/// 帧数闸门优先于建图忙：两条都不满足时报帧数。
TEST(KeyFrameDecision, FrameGateTakesPrecedenceOverMappingBusy) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 0;
  input.localMappingIdle = false;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooSoon);
}

// ---------------------------------------------------------------- 闸门 2：建图忙

/// 帧数够但建图忙时必须拦下。
TEST(KeyFrameDecision, RejectsWhenLocalMappingBusy) {
  KeyFrameDecisionInput input = acceptedInput();
  input.localMappingIdle = false;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kMappingBusy);
}

// ---------------------------------------------------------------- 闸门 3：跟踪质量

/// 跟踪比例差一点不足时必须拦下。
TEST(KeyFrameDecision, RejectsWhenTrackedRatioBelowThreshold) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 89;  // 0.89 < 0.90
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewTracked);
}

/// 参考帧一个可见点都没有时，0/0 不能算作「比例达标」而放行。
TEST(KeyFrameDecision, RejectsWhenReferenceHasNoMapPoints) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 0;
  input.referenceMapPoints = 0;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewTracked);
  EXPECT_DOUBLE_EQ(decision.trackedRatio, 0.0);
}

/// 跟踪比例过了但内点比例差一点时必须拦下。
TEST(KeyFrameDecision, RejectsWhenInlierRatioBelowThreshold) {
  KeyFrameDecisionInput input = acceptedInput();
  input.inlierCount = 24;  // 0.24 < 0.25
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

/// 没有任何 3D-2D 对应时，内点比例无意义，同样不能放行。
TEST(KeyFrameDecision, RejectsWhenNoCorrespondences) {
  KeyFrameDecisionInput input = acceptedInput();
  input.inlierCount = 0;
  input.correspondenceCount = 0;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
  EXPECT_DOUBLE_EQ(decision.inlierRatio, 0.0);
}

/// 跟踪质量闸门先于内点闸门：两条都不满足时报跟踪比例。
TEST(KeyFrameDecision, TrackedGateTakesPrecedenceOverInlierGate) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 10;  // 0.10
  input.inlierCount = 1;        // 0.01
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewTracked);
}

// ---------------------------------------------------------------- 阈值独立性

/// 自定义阈值必须被如实采用：把内点下限提到 0.6，同一输入应从通过变为拦下。
TEST(KeyFrameDecision, CustomThresholdsAreHonored) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 1;
  config.minTrackedRatio = 0.5;
  config.minInlierRatio = 0.6;
  const KeyFrameDecider decider{config};

  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 1;
  const KeyFrameDecision decision = decider.decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

/// 全零阈值的配置下，只要分母非零就应通过——验证闸门确实只比阈值。
TEST(KeyFrameDecision, ZeroThresholdsAcceptAnyNonEmptyInput) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 1;
  input.trackedMapPoints = 1;
  input.referenceMapPoints = 1000;
  input.inlierCount = 1;
  input.correspondenceCount = 1000;
  const KeyFrameDecision decision = KeyFrameDecider{lenientConfig()}.decide(input);
  EXPECT_TRUE(decision.insert);
}

/// `config()` 必须原样返回构造时的阈值（值语义，不做归一化）。
TEST(KeyFrameDecision, ConfigIsReturnedVerbatim) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 7;
  config.minTrackedRatio = 0.33;
  config.minInlierRatio = 0.44;
  const KeyFrameDecider decider{config};
  EXPECT_EQ(decider.config().minFramesBetweenKeyFrames, 7);
  EXPECT_DOUBLE_EQ(decider.config().minTrackedRatio, 0.33);
  EXPECT_DOUBLE_EQ(decider.config().minInlierRatio, 0.44);
}

// ---------------------------------------------------------------- 文案

/// 每条原因都要有可读文案，且文案能区分不同原因（日志要靠它定位）。
TEST(KeyFrameDecision, DescribeMentionsTheReason) {
  KeyFrameDecision accepted;
  accepted.reason = KeyFrameDecisionReason::kAccepted;
  EXPECT_NE(accepted.describe().find("插入"), std::string::npos);

  KeyFrameDecision tooSoon;
  tooSoon.reason = KeyFrameDecisionReason::kTooSoon;
  EXPECT_NE(tooSoon.describe().find("帧数"), std::string::npos);

  KeyFrameDecision busy;
  busy.reason = KeyFrameDecisionReason::kMappingBusy;
  EXPECT_NE(busy.describe().find("建图"), std::string::npos);

  KeyFrameDecision tracked;
  tracked.reason = KeyFrameDecisionReason::kTooFewTracked;
  EXPECT_NE(tracked.describe().find("地图点"), std::string::npos);

  KeyFrameDecision inliers;
  inliers.reason = KeyFrameDecisionReason::kTooFewInliers;
  EXPECT_NE(inliers.describe().find("内点"), std::string::npos);
}

// ---------------------------------------------------------------- 配置校验

/// 帧数下限为 0 会让「每帧都插」，属配置错误，构造期就要抛。
TEST(KeyFrameDecision, RejectsZeroFrameInterval) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 0;
  EXPECT_THROW(KeyFrameDecider{config}, std::invalid_argument);
}

/// 比例越界（含 NaN，用 `!(x >= 0)` 拦下）一律拒绝。
TEST(KeyFrameDecision, RejectsOutOfRangeRatios) {
  KeyFrameDecisionConfig negative;
  negative.minTrackedRatio = -0.1;
  EXPECT_THROW(KeyFrameDecider{negative}, std::invalid_argument);

  KeyFrameDecisionConfig aboveOne;
  aboveOne.minInlierRatio = 1.5;
  EXPECT_THROW(KeyFrameDecider{aboveOne}, std::invalid_argument);
}

/// 默认配置必须可构造（PLAN 要求阈值与 config/tum_rgbd.yaml 一致）。
TEST(KeyFrameDecision, DefaultConfigMatchesSettings) {
  const KeyFrameDecisionConfig config = KeyFrameDecider{}.config();
  EXPECT_EQ(config.minFramesBetweenKeyFrames, 20);
  EXPECT_DOUBLE_EQ(config.minTrackedRatio, 0.9);
  EXPECT_DOUBLE_EQ(config.minInlierRatio, 0.25);
}

}  // namespace
}  // namespace sfc_slam
