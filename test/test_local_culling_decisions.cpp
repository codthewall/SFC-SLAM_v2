#include "mapping/local_culling.h"

#include <cstddef>
#include <set>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace sfc_slam {
namespace {

// 纯判定部分不需要地图：decideKeyFrameRemoval 只吃一个统计快照，validateLocalCullingConfig
// 只吃配置。把它们与需要搭图的用例分开，既让本文件不依赖夹具，也让「判据错」和
// 「地图改错」两种失败在测试名上就能区分。

mapping::LocalCullingConfig defaultConfig() { return mapping::LocalCullingConfig{}; }

/// 把 minKeyFrameObservations 压到 1，便于用少量点构造比例相关的用例。
mapping::LocalCullingConfig smallRatioConfig() {
  mapping::LocalCullingConfig config;
  config.minKeyFrameObservations = 1;
  return config;
}

mapping::KeyFrameCullingInput inputOf(std::size_t observed, std::size_t redundant) {
  mapping::KeyFrameCullingInput input;
  input.observedMapPoints = observed;
  input.redundantMapPoints = redundant;
  return input;
}

// ---------------------------------------------------------------------------
// 纯判定：每条闸门单独验证
// ---------------------------------------------------------------------------

TEST(LocalCullingDecision, RemovesWhenRatioStrictlyAboveThreshold) {
  const mapping::KeyFrameCullingDecision decision = mapping::decideKeyFrameRemoval(inputOf(20, 19), smallRatioConfig());
  EXPECT_TRUE(decision.remove);
  EXPECT_EQ(decision.reason, mapping::CullingReason::kRemoved);
  EXPECT_NEAR(decision.redundantRatio, 0.95, 1e-12);
}

TEST(LocalCullingDecision, KeepsWhenRatioEqualsThreshold) {
  // 等于阈值时还有 10% 的点是本帧独有的，摘掉就丢了这部分约束，所以判据是严格大于。
  const mapping::KeyFrameCullingDecision decision = mapping::decideKeyFrameRemoval(inputOf(10, 9), smallRatioConfig());
  EXPECT_FALSE(decision.remove);
  EXPECT_EQ(decision.reason, mapping::CullingReason::kRatioBelowThreshold);
  EXPECT_DOUBLE_EQ(decision.redundantRatio, 0.9);
}

TEST(LocalCullingDecision, KeepsCurrentKeyFrameEvenWhenFullyRedundant) {
  mapping::KeyFrameCullingInput input = inputOf(20, 20);
  input.isCurrentKeyFrame = true;
  const mapping::KeyFrameCullingDecision decision = mapping::decideKeyFrameRemoval(input, smallRatioConfig());
  EXPECT_FALSE(decision.remove);
  EXPECT_EQ(decision.reason, mapping::CullingReason::kCurrentKeyFrame);
}

TEST(LocalCullingDecision, KeepsBadKeyFrameForCallerToHandle) {
  mapping::KeyFrameCullingInput input = inputOf(20, 20);
  input.isBad = true;
  const mapping::KeyFrameCullingDecision decision = mapping::decideKeyFrameRemoval(input, smallRatioConfig());
  EXPECT_FALSE(decision.remove);
  EXPECT_EQ(decision.reason, mapping::CullingReason::kAlreadyBad);
}

TEST(LocalCullingDecision, BadFlagOutranksCurrentFlag) {
  // 两个标记同时成立时先报坏帧：调用方若把它当「当前帧保留」就不会清掉这个已失效的帧。
  mapping::KeyFrameCullingInput input = inputOf(20, 20);
  input.isBad = true;
  input.isCurrentKeyFrame = true;
  EXPECT_EQ(mapping::decideKeyFrameRemoval(input, smallRatioConfig()).reason, mapping::CullingReason::kAlreadyBad);
}

TEST(LocalCullingDecision, TooFewObservationsOutranksRatio) {
  // 2 个点全冗余会给出 100%，但样本太小没有统计意义，先按点数判掉。
  const mapping::KeyFrameCullingDecision decision = mapping::decideKeyFrameRemoval(inputOf(2, 2), defaultConfig());
  EXPECT_FALSE(decision.remove);
  EXPECT_EQ(decision.reason, mapping::CullingReason::kTooFewObservations);
  EXPECT_DOUBLE_EQ(decision.redundantRatio, 1.0);
}

TEST(LocalCullingDecision, ZeroObservationsGivesZeroRatio) {
  mapping::KeyFrameCullingInput input = inputOf(0, 0);
  input.isCurrentKeyFrame = true;
  EXPECT_DOUBLE_EQ(mapping::decideKeyFrameRemoval(input, defaultConfig()).redundantRatio, 0.0);
}

TEST(LocalCullingDecision, DescriptionsAreDistinct) {
  mapping::KeyFrameCullingInput bad = inputOf(20, 20);
  bad.isBad = true;
  mapping::KeyFrameCullingInput current = inputOf(20, 20);
  current.isCurrentKeyFrame = true;
  const std::vector<mapping::KeyFrameCullingDecision> decisions = {
      mapping::decideKeyFrameRemoval(bad, smallRatioConfig()),
      mapping::decideKeyFrameRemoval(current, smallRatioConfig()),
      mapping::decideKeyFrameRemoval(inputOf(1, 1), defaultConfig()),
      mapping::decideKeyFrameRemoval(inputOf(20, 19), smallRatioConfig()),
  };
  std::set<std::string> texts;
  for (const mapping::KeyFrameCullingDecision& decision : decisions) {
    texts.insert(decision.describe());
  }
  EXPECT_EQ(texts.size(), decisions.size());
}

// ---------------------------------------------------------------------------
// 配置校验
// ---------------------------------------------------------------------------

TEST(LocalCullingConfig, DefaultsMatchSampleYaml) {
  const mapping::LocalCullingConfig config;
  EXPECT_EQ(config.minObservationsPerPoint, 2u);
  EXPECT_EQ(config.redundantObservationThreshold, 3u);
  EXPECT_DOUBLE_EQ(config.redundantKeyFrameRatio, 0.9);
  EXPECT_TRUE(mapping::validateLocalCullingConfig(config).empty());
}

TEST(LocalCullingConfig, RejectsInvalidValues) {
  mapping::LocalCullingConfig zeroObservations;
  zeroObservations.minObservationsPerPoint = 0;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(zeroObservations).empty());

  mapping::LocalCullingConfig thresholdNotAboveMinimum;
  thresholdNotAboveMinimum.minObservationsPerPoint = 3;
  thresholdNotAboveMinimum.redundantObservationThreshold = 3;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(thresholdNotAboveMinimum).empty());

  mapping::LocalCullingConfig ratioAboveOne;
  ratioAboveOne.redundantKeyFrameRatio = 1.5;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(ratioAboveOne).empty());

  mapping::LocalCullingConfig ratioNegative;
  ratioNegative.redundantKeyFrameRatio = -0.1;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(ratioNegative).empty());

  mapping::LocalCullingConfig emptyFrame;
  emptyFrame.minKeyFrameObservations = 0;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(emptyFrame).empty());

  mapping::LocalCullingConfig noNeighbours;
  noNeighbours.maxCovisibleKeyFrames = 0;
  EXPECT_FALSE(mapping::validateLocalCullingConfig(noNeighbours).empty());
}

}  // namespace
}  // namespace sfc_slam
