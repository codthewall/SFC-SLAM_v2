/**
 * @file test_keyframe_decision_hysteresis.cpp
 * @brief c4 视差闸门的滞回单测：阈值带内沿用历史、带外照常比较。
 *
 * ## 为什么这批用例必须存在
 *
 * 2026-12-02 实测（交接文档 §21）：fr2_desk 的 ATE 对浮点扰动是确定性混沌。
 * `depthScaleCorrection` 只改 ±0.05%，ATE 就从 32.46 mm 跳到 52.73 mm；
 * 13 个相邻取值构成 45.30 ± 4.34 mm 的分布，标定得到的 32.46 mm 落在 −2.96σ。
 * 分叉点定位到 KF19：两个深度系数下同一帧相差 0.036 秒才被判为关键帧，
 * 此后 236 个关键帧的时序整体错开。
 *
 * 直接原因就是这一处的硬比较——视差 1.99° 否决、2.01° 放行，物理上没有区别。
 * 滞回的作用是把 `[min - h, min + h]` 带内的判定交给历史，只有明确跨出带才
 * 翻转。这批用例锁住三件事：
 *
 * 1. 带宽 0 时行为与加滞回之前**逐位一致**（R-034：默认取不改变既有行为的一侧）；
 * 2. 带宽 > 0 时，带内确实沿用 `input.parallaxGateOpen`，而不是重新比较；
 * 3. 带外一定回到「按阈值判」，历史不能把闸门永久钉死。
 *
 * 与 `test_keyframe_decision_parallax.cpp` 分开的原因：那边验证的是闸门本身
 * （该不该拦），这边验证的是闸门的**状态机**（历史怎么参与）。两者的失败
 * 信号完全不同——前者错了是「插帧节奏全错」，后者错了是「某条分支被永久
 * 粘住」，混在一起会看不出是哪种。
 */

#include "tracking/keyframe_decision.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>

namespace sfc_slam {
namespace {

using tracking::KeyFrameDecision;
using tracking::KeyFrameDecisionConfig;
using tracking::KeyFrameDecisionInput;
using tracking::KeyFrameDecisionReason;
using tracking::KeyFrameDecider;

/// 「除视差外全部达标」的输入：走到 c4 才会看到视差这一票。
[[nodiscard]] KeyFrameDecisionInput readyInput() {
  KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = 15;
  input.localMappingIdle = true;
  input.trackedMapPoints = 50;
  input.referenceMapPoints = 100;
  input.inlierCount = 50;
  input.correspondenceCount = 100;
  input.medianParallaxDeg = 3.0;
  return input;
}

/// 与 `config/tum_freiburg2_desk.yaml` 的 Tracking 段一致，额外把滞回带宽打开。
[[nodiscard]] KeyFrameDecisionConfig hysteresisConfig(double bandwidthDeg) {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 10;
  config.maxFramesBetweenKeyFrames = 20;
  config.maxTrackedRatio = 0.9;
  config.minTrackedPoints = 15;
  config.minInlierRatio = 0.25;
  config.emergencyTrackedRatio = 0.25;
  config.minInlierCount = 20;
  config.minParallaxDeg = 2.0;
  config.parallaxHysteresisDeg = bandwidthDeg;
  return config;
}

[[nodiscard]] KeyFrameDecision decide(const KeyFrameDecisionInput& input,
                                     const KeyFrameDecisionConfig& config) {
  return KeyFrameDecider(config).decide(input);
}

/// 带宽 0（默认）时，2.01° 与 1.99° 各自按阈值判，历史状态完全不参与。
///
/// 这条是「旧配置行为不变」的守门用例：`parallaxGateOpen` 传什么都不该影响结果。
TEST(KeyFrameDecisionHysteresis, ZeroBandwidthIgnoresHistory) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.0);

  for (const bool history : {true, false}) {
    KeyFrameDecisionInput above = readyInput();
    above.medianParallaxDeg = 2.01;
    above.parallaxGateOpen = history;
    EXPECT_TRUE(decide(above, config).insert) << "2.01° 应放行，history=" << history;

    KeyFrameDecisionInput below = readyInput();
    below.medianParallaxDeg = 1.99;
    below.parallaxGateOpen = history;
    const KeyFrameDecision decision = decide(below, config);
    EXPECT_FALSE(decision.insert) << "1.99° 应否决，history=" << history;
    EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooLittleParallax);
  }
}

/// 带宽 0.4° 时，1.99° 落在 [1.6, 2.4] 带内，沿用的是历史而不是阈值。
///
/// 这正是 §21.3 那个分叉点：真实序列里 1.99° 与 2.01° 只差 0.02°，
/// 却因为跨过 2.0 而通向两个世界。带内随后即历史，就不会翻转。
TEST(KeyFrameDecisionHysteresis, InBandFollowsHistoryOpen) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 1.99;
  input.parallaxGateOpen = true;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_TRUE(decision.insert) << "带内 + 历史开着 → 应沿用放行";
  EXPECT_TRUE(decision.parallaxGateOpen);
}

/// 带内 + 历史关着 → 沿用否决。两个方向都要测，否则「永远放行」也能过。
TEST(KeyFrameDecisionHysteresis, InBandFollowsHistoryClosed) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 2.01;
  input.parallaxGateOpen = false;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_FALSE(decision.insert) << "带内 + 历史关着 → 应沿用否决";
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooLittleParallax);
  EXPECT_FALSE(decision.parallaxGateOpen);
}

/// 跨出上界 → 一定放行，历史关着也拉不回来。
TEST(KeyFrameDecisionHysteresis, AboveBandAlwaysOpens) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 2.4;  // 恰好在上界
  input.parallaxGateOpen = false;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_TRUE(decision.insert) << "到达上界应放行";
  EXPECT_TRUE(decision.parallaxGateOpen);
}

/// 跨出下界 → 一定否决，历史开着也保不住。
TEST(KeyFrameDecisionHysteresis, BelowBandAlwaysCloses) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 1.59;  // 低于下界 1.6
  input.parallaxGateOpen = true;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_FALSE(decision.insert) << "低于下界应否决";
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooLittleParallax);
  EXPECT_FALSE(decision.parallaxGateOpen);
}

/// 带内结论要能被下一帧回填，形成真正的跨帧状态。
///
/// 模拟一段视差在 1.95–2.05 之间抖动的序列：闸门一旦在某一帧因带外/历史关闭，
/// 后续带内的帧必须一直保持关闭，直到视差明确超过 2.4°。若中间有任何一帧
/// 自行「重新比较」而打开，这条断言就会失败。
TEST(KeyFrameDecisionHysteresis, StateCarriesAcrossFrames) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  bool gate = true;  // 初值与 System::Impl::parallaxGateOpen 一致

  // 先用一个明确低于下界的视差把闸门关掉。
  KeyFrameDecisionInput closing = readyInput();
  closing.medianParallaxDeg = 1.0;
  closing.parallaxGateOpen = gate;
  KeyFrameDecision decision = decide(closing, config);
  ASSERT_FALSE(decision.parallaxGateOpen);
  gate = decision.parallaxGateOpen;

  // 带内抖动：1.95 / 2.05 交替，闸门必须持续关闭。
  for (const double parallax : {1.95, 2.05, 1.98, 2.02, 2.30}) {
    KeyFrameDecisionInput jitter = readyInput();
    jitter.medianParallaxDeg = parallax;
    jitter.parallaxGateOpen = gate;
    decision = decide(jitter, config);
    gate = decision.parallaxGateOpen;
    EXPECT_FALSE(gate) << "带内视差 " << parallax << "° 不应自行打开闸门";
    EXPECT_FALSE(decision.insert) << "带内视差 " << parallax << "° 不应插帧";
  }

  // 明确超过上界，闸门才允许打开。
  KeyFrameDecisionInput opening = readyInput();
  opening.medianParallaxDeg = 2.5;
  opening.parallaxGateOpen = gate;
  decision = decide(opening, config);
  EXPECT_TRUE(decision.parallaxGateOpen);
  EXPECT_TRUE(decision.insert);
}

/// 提前返回的帧（跟踪仍然充分）也必须把闸门状态算出来并带回去。
///
/// 实现上这一条最容易写错：`kTrackingStillStrong` 在 c4 之前就 return 了，
/// 若闸门状态留到 c4 里才算，这些帧会把状态重置成默认 true——带内就永远
/// 读到「上一帧开着」，滞回退化成「永不关闭」。这条用例专门锁这个坑。
TEST(KeyFrameDecisionHysteresis, EarlyReturnStillReportsGateState) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.trackedMapPoints = 95;  // 0.95 > 0.9，跟踪充分 → 走 kTrackingStillStrong
  input.medianParallaxDeg = 2.02;  // 带内
  input.parallaxGateOpen = false;

  const KeyFrameDecision decision = decide(input, config);
  ASSERT_EQ(decision.reason, KeyFrameDecisionReason::kTrackingStillStrong);
  EXPECT_FALSE(decision.insert);
  EXPECT_FALSE(decision.parallaxGateOpen) << "提前返回也要如实带回带内的历史状态";
}

/// 未测视差（0）时闸门恒开，带宽开着也不影响。
TEST(KeyFrameDecisionHysteresis, UnmeasuredParallaxKeepsGateOpen) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 0.0;
  input.parallaxGateOpen = false;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_TRUE(decision.insert) << "没测视差不做否决";
  EXPECT_TRUE(decision.parallaxGateOpen);
}

/// 强制上限那条路不受闸门影响，但仍然要把状态带回去。
TEST(KeyFrameDecisionHysteresis, ForcedIntervalIgnoresClosedGate) {
  const KeyFrameDecisionConfig config = hysteresisConfig(0.4);
  KeyFrameDecisionInput input = readyInput();
  input.framesSinceLastKeyFrame = 20;  // 到 maxFramesBetweenKeyFrames
  input.medianParallaxDeg = 0.5;
  input.parallaxGateOpen = false;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_TRUE(decision.insert) << "强制路径必须留着，否则静止段地图永久停住";
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kForcedByMaxInterval);
  EXPECT_FALSE(decision.parallaxGateOpen) << "闸门本身仍然如实记为关";
}

/// 负带宽是配置错误；0 合法（表示关闭）。
TEST(KeyFrameDecisionHysteresis, RejectsNegativeBandwidth) {
  KeyFrameDecisionConfig config = hysteresisConfig(-0.1);
  EXPECT_THROW(KeyFrameDecider{config}, std::invalid_argument);
}

TEST(KeyFrameDecisionHysteresis, ZeroBandwidthIsValid) {
  EXPECT_NO_THROW(KeyFrameDecider{hysteresisConfig(0.0)});
}

/// 默认配置的带宽必须是 0：R-034 要求代码默认取「不改变既有序列行为」的一侧。
TEST(KeyFrameDecisionHysteresis, DefaultConfigKeepsHysteresisOff) {
  const KeyFrameDecisionConfig config;
  EXPECT_DOUBLE_EQ(config.parallaxHysteresisDeg, 0.0)
      << "默认打开会让所有旧配置的插帧节奏都变，必须先显式配置";
}

}  // namespace
}  // namespace sfc_slam
