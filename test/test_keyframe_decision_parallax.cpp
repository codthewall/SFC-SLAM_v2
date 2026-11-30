/**
 * @file test_keyframe_decision_parallax.cpp
 * @brief c4 视差闸门单测：没有基线的关键帧不许插入，但保底路径要留着。
 *
 * 与 `test_keyframe_decision.cpp` 分开的原因：那边的用例只关心「帧数 / 建图忙 /
 * 内点质量」三条闸门，视差是第四条、且带两条豁免，混在一起会让 448 行的文件再
 * 涨一截（R-012）。这里复用同一套输入构造思路，但把视差单独拎出来验证。
 */

#include "tracking/keyframe_decision.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <string>

namespace sfc_slam {
namespace {

using tracking::KeyFrameDecision;
using tracking::KeyFrameDecisionConfig;
using tracking::KeyFrameDecisionInput;
using tracking::KeyFrameDecisionReason;
using tracking::KeyFrameDecider;

/// 一份「除视差外全部达标」的输入：帧数在 [min, max) 之间、建图空闲、内点充足。
///
/// 跟踪比例 50/100 = 0.5 < maxTrackedRatio(0.9) → 属于「变弱需要新参考帧」，
/// 所以默认会走到 c4，正好用来观察视差这一票。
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

/// 与 `config/tum_freiburg1_desk2.yaml` 的 Tracking 段一致。
[[nodiscard]] KeyFrameDecisionConfig planConfig() {
  KeyFrameDecisionConfig config;
  config.minFramesBetweenKeyFrames = 10;
  config.maxFramesBetweenKeyFrames = 20;
  config.maxTrackedRatio = 0.9;
  config.minTrackedPoints = 15;
  config.minInlierRatio = 0.25;
  config.emergencyTrackedRatio = 0.25;
  config.minInlierCount = 20;
  config.minParallaxDeg = 2.0;
  return config;
}

[[nodiscard]] KeyFrameDecision decide(const KeyFrameDecisionInput& input,
                                      const KeyFrameDecisionConfig& config = planConfig()) {
  return KeyFrameDecider(config).decide(input);
}

/// 视差不足：其余三条都过，仍然不许插。
TEST(KeyFrameDecisionParallax, RejectsWhenMedianParallaxBelowFloor) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 1.0;

  const KeyFrameDecision decision = decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooLittleParallax);
  EXPECT_DOUBLE_EQ(decision.medianParallaxDeg, 1.0);
}

/// 刚好等于下限放行：阈值是闭区间下界，不是「严格大于」。
TEST(KeyFrameDecisionParallax, AcceptsWhenMedianParallaxEqualsFloor) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 2.0;

  const KeyFrameDecision decision = decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
}

/// 视差充足：正常插入，且决策里回带测量值（日志与统计要用）。
TEST(KeyFrameDecisionParallax, AcceptsWhenParallaxIsSufficient) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 5.5;

  const KeyFrameDecision decision = decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
  EXPECT_DOUBLE_EQ(decision.medianParallaxDeg, 5.5);
}

/// `medianParallaxDeg == 0` 表示「上游没测」，不是「视差为零」：不做否决。
///
/// 这条是升级兼容性的保险：任何一个还没接视差测量的调用点都不会因为升级而
/// 突然一帧关键帧都插不出来。
TEST(KeyFrameDecisionParallax, UnmeasuredParallaxDoesNotBlock) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 0.0;

  const KeyFrameDecision decision = decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAccepted);
}

/// 强制路径豁免：相机静止时视差恒为 0，若连保底插帧也拦，地图会永久停在
/// 上一帧，回环与 BA 都没有新数据。
TEST(KeyFrameDecisionParallax, ForcedByMaxIntervalIgnoresParallax) {
  KeyFrameDecisionInput input = readyInput();
  input.framesSinceLastKeyFrame = 20;  // == maxFramesBetweenKeyFrames
  input.medianParallaxDeg = 0.4;

  const KeyFrameDecision decision = decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kForcedByMaxInterval);
}

/// 紧急通道豁免：跟踪即将崩塌时，补参考帧的收益远大于视差不足的代价。
TEST(KeyFrameDecisionParallax, EmergencyInsertIgnoresParallax) {
  KeyFrameDecisionInput input = readyInput();
  input.framesSinceLastKeyFrame = 3;   // 早于 minFramesBetweenKeyFrames
  input.trackedMapPoints = 10;         // 比例 0.1 < emergencyTrackedRatio(0.25)
  input.medianParallaxDeg = 0.2;

  const KeyFrameDecision decision = decide(input);
  EXPECT_TRUE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kAcceptedEmergency);
}

/// 视差闸门排在帧数闸门之后：太早时先报「太早」，读日志的人不会误以为
/// 是视差的问题。
TEST(KeyFrameDecisionParallax, TooSoonTakesPrecedenceOverParallax) {
  KeyFrameDecisionInput input = readyInput();
  input.framesSinceLastKeyFrame = 5;
  input.medianParallaxDeg = 0.5;

  const KeyFrameDecision decision = decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooSoon);
}

/// 内点质量排在视差之前：位姿都定不住的帧不该被记成「视差不足」。
TEST(KeyFrameDecisionParallax, InlierQualityTakesPrecedenceOverParallax) {
  KeyFrameDecisionInput input = readyInput();
  input.inlierCount = 5;  // < minInlierCount(20)
  input.medianParallaxDeg = 0.5;

  const KeyFrameDecision decision = decide(input);
  EXPECT_FALSE(decision.insert);
  EXPECT_EQ(decision.reason, KeyFrameDecisionReason::kTooFewInliers);
}

/// 配置里的 0 表示关闭闸门，此时即使视差接近 0 也照插。
TEST(KeyFrameDecisionParallax, ZeroFloorDisablesTheGate) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 0.01;
  KeyFrameDecisionConfig config = planConfig();
  config.minParallaxDeg = 0.0;

  const KeyFrameDecision decision = decide(input, config);
  EXPECT_TRUE(decision.insert);
}

/// 文案要能自解释：既说清是被视差挡的，也带上实测的视差数值。
TEST(KeyFrameDecisionParallax, DescribeMentionsParallax) {
  KeyFrameDecisionInput input = readyInput();
  input.medianParallaxDeg = 0.8;

  const std::string text = decide(input).describe();
  EXPECT_NE(text.find("视差"), std::string::npos) << text;
  EXPECT_NE(text.find("0.8"), std::string::npos) << text;
}

/// 负的视差下限是配置错误（0 是关闭，负数没有含义）。
TEST(KeyFrameDecisionParallax, RejectsNegativeParallaxFloor) {
  KeyFrameDecisionConfig config = planConfig();
  config.minParallaxDeg = -1.0;
  EXPECT_THROW(KeyFrameDecider{config}, std::invalid_argument);
}

}  // namespace
}  // namespace sfc_slam
