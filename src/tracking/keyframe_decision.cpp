/**
 * @file keyframe_decision.cpp
 * @brief 关键帧插入判定的实现。
 */

#include "tracking/keyframe_decision.h"

#include <stdexcept>
#include <string>

namespace sfc_slam::tracking {

namespace {

/// 分母为 0 时返回 0 而不是 NaN：比例会进日志和阈值比较，NaN 会让两边都假。
[[nodiscard]] double ratioOf(std::size_t numerator, std::size_t denominator) {
  if (denominator == 0) {
    return 0.0;
  }
  return static_cast<double>(numerator) / static_cast<double>(denominator);
}

/// 校验比例落在闭区间 [0, 1]。
void requireRatio(double value, const char* name) {
  if (!(value >= 0.0) || !(value <= 1.0)) {
    throw std::invalid_argument(std::string("KeyFrameDecider: ") + name +
                                " 必须落在 [0, 1]，当前 " + std::to_string(value));
  }
}

}  // namespace

std::string KeyFrameDecision::describe() const {
  std::string text;
  switch (reason) {
    case KeyFrameDecisionReason::kAccepted:
      text = "插入关键帧";
      break;
    case KeyFrameDecisionReason::kTooSoon:
      text = "不插入：距上一关键帧的帧数不足";
      break;
    case KeyFrameDecisionReason::kMappingBusy:
      text = "不插入：局部建图正忙";
      break;
    case KeyFrameDecisionReason::kTooFewTracked:
      text = "不插入：跟踪到的地图点比例过低";
      break;
    case KeyFrameDecisionReason::kTooFewInliers:
      text = "不插入：内点比例过低";
      break;
  }
  text += "（跟踪比例 " + std::to_string(trackedRatio) + "，内点比例 " +
          std::to_string(inlierRatio) + "）";
  return text;
}

KeyFrameDecider::KeyFrameDecider(KeyFrameDecisionConfig config) : mConfig(config) {
  if (mConfig.minFramesBetweenKeyFrames < 1) {
    throw std::invalid_argument("KeyFrameDecider: minFramesBetweenKeyFrames 必须大于等于 1");
  }
  requireRatio(mConfig.minTrackedRatio, "minTrackedRatio");
  requireRatio(mConfig.minInlierRatio, "minInlierRatio");
}

KeyFrameDecision KeyFrameDecider::decide(const KeyFrameDecisionInput& input) const {
  KeyFrameDecision decision;
  decision.trackedRatio = ratioOf(input.trackedMapPoints, input.referenceMapPoints);
  decision.inlierRatio = ratioOf(input.inlierCount, input.correspondenceCount);

  // 顺序即优先级：先排除「太近」和「建图忙」这两类与场景无关的拦截，
  // 这样日志里出现质量类原因时，一定不是因为调用节奏问题。
  if (input.framesSinceLastKeyFrame < mConfig.minFramesBetweenKeyFrames) {
    decision.reason = KeyFrameDecisionReason::kTooSoon;
    return decision;
  }
  if (!input.localMappingIdle) {
    decision.reason = KeyFrameDecisionReason::kMappingBusy;
    return decision;
  }
  // 参考帧没有任何可见地图点时不插：这不是「质量刚好达标」而是「无从判断」，
  // 此时插进去的关键帧观测不到东西，只会拖累后续三角化。
  if (input.referenceMapPoints == 0 || decision.trackedRatio < mConfig.minTrackedRatio) {
    decision.reason = KeyFrameDecisionReason::kTooFewTracked;
    return decision;
  }
  if (input.correspondenceCount == 0 || decision.inlierRatio < mConfig.minInlierRatio) {
    decision.reason = KeyFrameDecisionReason::kTooFewInliers;
    return decision;
  }

  decision.insert = true;
  decision.reason = KeyFrameDecisionReason::kAccepted;
  return decision;
}

}  // namespace sfc_slam::tracking
