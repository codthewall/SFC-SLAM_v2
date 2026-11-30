/**
 * @file test_keyframe_decision.cpp
 * @brief 关键帧插入判定的单测：c1（时间）/ c2（跟踪变弱）/ c3（内点质量）逐条命中 + 阈值边界。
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

/// 三条闸门全部通过的输入（默认阈值 20 帧 / 0.9 / 15 点 / 0.25）。
///
/// 注意「通过」的含义：跟踪比例 **0.5 低于 0.9**——按 c2 的语义，跟踪变弱
/// 才是插入的理由，所以这组数据是「该插」而不是「跟踪很健康」。
[[nodiscard]] KeyFrameDecisionInput acceptedInput() {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 20;
  input.localMappingIdle = true;
  input.trackedMapPoints = 50;
  input.referenceMapPoints = 100;
  input.inlierCount = 50;
  input.correspondenceCount = 100;
  return input;
}

/// 宽阈值：让「只有被测闸门会拦」这件事成立，避免默认阈值顺带拦住别的。
[[nodiscard]] KeyFrameDecisionConfig lenientConfig() {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 1;
  config.maxTrackedRatio = 1.0;
  config.minTrackedPoints = 1;
  config.minInlierRatio = 0.0;
  return config;
}

/// 只用默认阈值的判定器。
[[nodiscard]] KeyFrameDecision decideDefault(const KeyFrameDecisionInput& input) {
  return KeyFrameDecider{}.decide(input);
}

// ---------------------------------------------------------------- 正常路径

/// c1、c2、c3 都满足时必须插入。
TEST(KeyFrameDecision, AcceptsWhenAllGatesPass) {
  const KeyFrameDecision decision = decideDefault(acceptedInput());
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
  EXPECT_DOUBLE_EQ(decision.trackedRatio, 0.5);
  EXPECT_DOUBLE_EQ(decision.inlierRatio, 0.5);
}

// ---------------------------------------------------------------- c2：跟踪变弱

/// 跟踪比例刚好等于阈值时不算「变弱」，不插——阈值是「严格低于」。
///
/// 这条是整组测试里最容易被改坏的一条：把 `<` 写成 `<=`，跟踪健康度刚好
/// 卡在 0.9 的地面上会一直插帧；反过来把方向写反成「>= 才插」，则跟踪一旦
/// 变弱就再也不插，参考帧永远是旧的。
TEST(KeyFrameDecision, DoesNotInsertWhenTrackingExactlyAtThreshold) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 90;  // 0.90 == maxTrackedRatio，不算变弱
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
  EXPECT_DOUBLE_EQ(decision.trackedRatio, 0.9);
}

/// **方向回归**：跟踪越健康越不该插帧。
///
/// 若实现把 c2 读成「跟踪健康才配插帧」，这条会失败：满比例 100/100 会被判插入。
TEST(KeyFrameDecision, HealthyTrackingNeverInsertsByItself) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 100;  // 100%
  input.referenceMapPoints = 100;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
}

/// 跟踪点太少时比例不可信：5/20 = 0.25 看着「变弱」，但 5 个点定不住位姿，不插。
TEST(KeyFrameDecision, IgnoresWeakRatioWhenTooFewPoints) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 5;
  input.referenceMapPoints = 20;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
}

/// 跟踪点数刚好等于下限时已可采信，比例达标就应判「变弱」。
///
/// 参考点取 50（比例 0.3）：既过 `minTrackedPoints`，又不触发 0.25 的紧急通道——
/// 这条用例测的是 c2 的下限，不是紧急通道。
TEST(KeyFrameDecision, AcceptsTrackingCountAtLowerBound) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 15;  // == minTrackedPoints
  input.referenceMapPoints = 50;
  input.inlierCount = 50;
  input.correspondenceCount = 50;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
}

/// 参考帧没有可见地图点时 c2 无从判断，不能当作「变弱」放行。
TEST(KeyFrameDecision, RejectsWhenReferenceHasNoMapPoints) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 0;
  input.referenceMapPoints = 0;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
  EXPECT_DOUBLE_EQ(decision.trackedRatio, 0.0);
}

// ---------------------------------------------------------------- c1：帧数

/// 跟踪确实变弱，但帧数差一帧不足时必须拦下，且原因必须是 kTooSoon。
TEST(KeyFrameDecision, RejectsWhenOneFrameTooSoon) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 19;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooSoon);
}

/// c2 优先于 c1：跟踪仍然健康时，即使帧数早就够了也不插。
///
/// 这钉住的是闸门顺序。若把 c1 判在前面，日志会一直报「帧数不足」，
/// 读日志的人会去调帧数阈值，而真正的原因是跟踪根本不需要新参考帧。
TEST(KeyFrameDecision, WeakTrackingCheckTakesPrecedenceOverFrameCount) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 0;
  input.trackedMapPoints = 100;  // 跟踪健康
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
}

// ---------------------------------------------------------------- c1b：强制上限

/// 跟踪一直健康、c2 永远不成立时，到达强制上限必须兜底插帧。
///
/// 这是 P8.2 端到端跑 TUM desk2 时暴露的真实缺陷：没有这条兜底，只要跟踪
/// 顺畅就永远不插帧，参考帧恒为首帧、视差恒为零，跟踪一滑出首帧视野就永久
/// 丢失（实测只活 49 帧）。
TEST(KeyFrameDecision, ForcesInsertWhenMaxIntervalReached) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 100;  // 跟踪完全健康，c2 不成立
  input.referenceMapPoints = 100;
  input.framesSinceLastKeyFrame = 30;  // == maxFramesBetweenKeyFrames
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kForcedByMaxInterval);
}

/// 差一帧不到上限时仍不插，且原因必须是「跟踪仍然充分」而非「帧数不足」。
TEST(KeyFrameDecision, DoesNotForceOneFrameBeforeMaxInterval) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 100;
  input.referenceMapPoints = 100;
  input.framesSinceLastKeyFrame = 29;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
}

/// 强制插帧不是免检通行证：内点质量不达标时照样拦下。
///
/// 位姿不可靠时插进去的关键帧会把错位观测写进地图，比不插更糟。
TEST(KeyFrameDecision, ForcedInsertStillHonoursInlierQuality) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 100;
  input.referenceMapPoints = 100;
  input.framesSinceLastKeyFrame = 30;
  input.inlierCount = 10;  // 0.1 < 0.25
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

/// 强制插帧也要等建图线程空出来，否则只是把关键帧堆在队列里。
TEST(KeyFrameDecision, ForcedInsertStillWaitsForIdleMapper) {
  KeyFrameDecisionInput input = acceptedInput();
  input.trackedMapPoints = 100;
  input.referenceMapPoints = 100;
  input.framesSinceLastKeyFrame = 30;
  input.localMappingIdle = false;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kMappingBusy);
}

// ---------------------------------------------------------------- 建图忙

/// c1、c2 都过了但建图忙时必须拦下。
TEST(KeyFrameDecision, RejectsWhenLocalMappingBusy) {
  KeyFrameDecisionInput input = acceptedInput();
  input.localMappingIdle = false;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kMappingBusy);
}

// ---------------------------------------------------------------- c3：内点质量

/// 跟踪变弱且帧数够，但内点比例差一点时必须拦下。
TEST(KeyFrameDecision, RejectsWhenInlierRatioBelowThreshold) {
  KeyFrameDecisionInput input = acceptedInput();
  input.inlierCount = 24;  // 0.24 < 0.25
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

/// 内点比例刚好等于阈值应通过——阈值是「不低于」而非「高于」。
TEST(KeyFrameDecision, InlierRatioEqualThresholdStillAccepted) {
  KeyFrameDecisionInput input = acceptedInput();
  input.inlierCount = 25;  // 0.25 == minInlierRatio
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
}

/// 没有任何 3D-2D 对应时，内点比例无意义，不能放行。
TEST(KeyFrameDecision, RejectsWhenNoCorrespondences) {
  KeyFrameDecisionInput input = acceptedInput();
  input.inlierCount = 0;
  input.correspondenceCount = 0;
  const KeyFrameDecision decision = decideDefault(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
  EXPECT_DOUBLE_EQ(decision.inlierRatio, 0.0);
}

// ---------------------------------------------------------------- 阈值独立性

/// 自定义阈值必须被如实采用：把跟踪比例阈值压到 0.2，同一输入（0.5）应从
/// 「变弱」变成「仍然充分」。
TEST(KeyFrameDecision, CustomThresholdsAreHonored) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 1;
  config.maxTrackedRatio = 0.2;
  config.minInlierRatio = 0.1;
  const KeyFrameDecider decider{config};

  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 1;
  const KeyFrameDecision decision = decider.decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
}

/// 全 1 的跟踪比例阈值下，只要比例严格低于 1 就算变弱——验证闸门确实只比阈值。
TEST(KeyFrameDecision, ThresholdOfOneAcceptsAnyDrop) {
  KeyFrameDecisionInput input = acceptedInput();
  input.framesSinceLastKeyFrame = 1;
  input.trackedMapPoints = 99;  // 0.99 < 1.0
  input.referenceMapPoints = 100;
  input.inlierCount = 99;
  input.correspondenceCount = 100;
  const KeyFrameDecision decision = KeyFrameDecider{lenientConfig()}.decide(input);
  EXPECT_TRUE(decision.insert);
}

/// `config()` 必须原样返回构造时的阈值（值语义，不做归一化）。
TEST(KeyFrameDecision, ConfigIsReturnedVerbatim) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 7;
  config.maxFramesBetweenKeyFrames = 11;
  config.maxTrackedRatio = 0.33;
  config.minTrackedPoints = 42;
  config.minInlierRatio = 0.44;
  const KeyFrameDecider decider{config};
  EXPECT_EQ(decider.config().minFramesBetweenKeyFrames, 7);
  EXPECT_EQ(decider.config().maxFramesBetweenKeyFrames, 11);
  EXPECT_DOUBLE_EQ(decider.config().maxTrackedRatio, 0.33);
  EXPECT_EQ(decider.config().minTrackedPoints, 42);
  EXPECT_DOUBLE_EQ(decider.config().minInlierRatio, 0.44);
  EXPECT_DOUBLE_EQ(decider.config().emergencyTrackedRatio, 0.25);
  EXPECT_EQ(decider.config().minInlierCount, 20);
}

// ---------------------------------------------------------------- 文案

/// 每条原因都要有可读文案，且文案能区分不同原因（日志要靠它定位）。
TEST(KeyFrameDecision, DescribeMentionsTheReason) {
  KeyFrameDecision accepted;
  accepted.reason = KeyFrameDecisionReason::kAccepted;
  EXPECT_NE(accepted.describe().find("插入"), std::string::npos);

  KeyFrameDecision forced;
  forced.reason = KeyFrameDecisionReason::kForcedByMaxInterval;
  EXPECT_NE(forced.describe().find("强制上限"), std::string::npos);
  // 强制插帧与常规插入的文案必须能区分，否则日志里看不出这一帧是被兜底塞进来的。
  EXPECT_NE(forced.describe(), accepted.describe());

  KeyFrameDecision strong;
  strong.reason = KeyFrameDecisionReason::kTrackingStillStrong;
  EXPECT_NE(strong.describe().find("充分"), std::string::npos);

  KeyFrameDecision tooSoon;
  tooSoon.reason = KeyFrameDecisionReason::kTooSoon;
  EXPECT_NE(tooSoon.describe().find("帧数"), std::string::npos);

  KeyFrameDecision busy;
  busy.reason = KeyFrameDecisionReason::kMappingBusy;
  EXPECT_NE(busy.describe().find("建图"), std::string::npos);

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

/// 强制上限小于最小间隔时配置自相矛盾：c1a 永远达不到，必须构造期抛。
TEST(KeyFrameDecision, RejectsMaxIntervalBelowMinInterval) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 20;
  config.maxFramesBetweenKeyFrames = 19;
  EXPECT_THROW(KeyFrameDecider{config}, std::invalid_argument);
}

/// 两者相等是允许的：最小间隔与强制间隔重合，等价于「一到最小间隔就插」。
TEST(KeyFrameDecision, AllowsMaxIntervalEqualToMinInterval) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 20;
  config.maxFramesBetweenKeyFrames = 20;
  EXPECT_NO_THROW(KeyFrameDecider{config});
}

/// 跟踪点数下限为 0 等于取消兜底：参考帧只要剩 1 个点就能算出 1% 的比例，
/// 于是每帧都判「变弱」。构造期必须拒绝。
TEST(KeyFrameDecision, RejectsZeroTrackedPointFloor) {
  KeyFrameDecisionConfig config;
  config.minTrackedPoints = 0;
  EXPECT_THROW(KeyFrameDecider{config}, std::invalid_argument);
}

/// 比例越界（含 NaN，用 `!(x >= 0)` 拦下）一律拒绝。
TEST(KeyFrameDecision, RejectsOutOfRangeRatios) {
  KeyFrameDecisionConfig negative;
  negative.maxTrackedRatio = -0.1;
  EXPECT_THROW(KeyFrameDecider{negative}, std::invalid_argument);

  KeyFrameDecisionConfig aboveOne;
  aboveOne.minInlierRatio = 1.5;
  EXPECT_THROW(KeyFrameDecider{aboveOne}, std::invalid_argument);
}

/// 默认配置必须可构造（PLAN 要求阈值与 config/tum_rgbd.yaml 一致）。
TEST(KeyFrameDecision, DefaultConfigMatchesSettings) {
  const KeyFrameDecisionConfig config = KeyFrameDecider{}.config();
  EXPECT_EQ(config.minFramesBetweenKeyFrames, 20);
  EXPECT_EQ(config.maxFramesBetweenKeyFrames, 30);
  EXPECT_DOUBLE_EQ(config.maxTrackedRatio, 0.9);
  EXPECT_EQ(config.minTrackedPoints, 15);
  EXPECT_DOUBLE_EQ(config.minInlierRatio, 0.25);
  EXPECT_DOUBLE_EQ(config.emergencyTrackedRatio, 0.25);
  EXPECT_EQ(config.minInlierCount, 20);
  // c4 视差闸门的默认值（2026-11-30 鲁棒性轮新增）：2° 是「1 m 处基线约 35 mm」
  // 的尺度，低于它三角化不出比深度噪声更准的新点。
  EXPECT_DOUBLE_EQ(config.minParallaxDeg, 2.0);
}

// ---------------------------------------------------------------- 紧急通道

/// 崩塌通道：跟踪点只剩参考帧的一小撮时，不等最小间隔也要插。
///
/// 这一条对应实测里第 60 帧之后的场景：对应数还有 166、内点 29（都过得了
/// `minInlierCount`），但跟踪点比例 29/166 已经掉到 0.17，隔帧照样累加，
/// 而距离上一关键帧只有 3 帧——没有这条通道就只能等到崩成 LOST。
TEST(KeyFrameDecision, EmergencyInsertsDespiteFrameGap) {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 3;  // 远小于 minFramesBetweenKeyFrames
  input.localMappingIdle = true;
  input.trackedMapPoints = 17;
  input.referenceMapPoints = 100;  // 0.17 < 0.25
  input.inlierCount = 29;
  input.correspondenceCount = 166;  // 内点比例 0.17，低于 minInlierRatio——紧急通道不看它

  const KeyFrameDecision decision = KeyFrameDecider{}.decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAcceptedEmergency);
}

/// 紧急通道仍有底线：内点绝对数不够就是位姿不可信，插进去只会污染地图。
TEST(KeyFrameDecision, EmergencyRequiresEnoughInliers) {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 3;
  input.localMappingIdle = true;
  input.trackedMapPoints = 5;
  input.referenceMapPoints = 100;
  input.inlierCount = 12;  // < minInlierCount 20
  input.correspondenceCount = 40;

  const KeyFrameDecision decision = KeyFrameDecider{}.decide(input);
  EXPECT_FALSE(decision.insert);
}

/// 紧急通道也要等局部建图空闲：堆着待处理关键帧时插进去只会越堆越多。
TEST(KeyFrameDecision, EmergencyNeedsMappingIdle) {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 3;
  input.localMappingIdle = false;
  input.trackedMapPoints = 5;
  input.referenceMapPoints = 100;
  input.inlierCount = 40;
  input.correspondenceCount = 100;

  const KeyFrameDecision decision = KeyFrameDecider{}.decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kMappingBusy);
}

/// 常规插入路径也要过内点绝对数：20 个对应里 12 个内点比例好看，但点太少。
TEST(KeyFrameDecision, PlannedInsertRequiresAbsoluteInlierCount) {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 20;
  input.localMappingIdle = true;
  input.trackedMapPoints = 60;
  input.referenceMapPoints = 100;  // 0.6，不是紧急通道
  input.inlierCount = 12;          // < 20
  input.correspondenceCount = 20;  // 比例 0.6，过得了 minInlierRatio

  const KeyFrameDecision decision = KeyFrameDecider{}.decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

}  // namespace
}  // namespace sfc_slam
