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

/// c2：跟踪是否已经弱到需要一个新的参考帧。
///
/// 两个条件缺一不可：比例低于阈值**且**跟踪点数够多。只看比例时，参考帧可见点
/// 只有 20 个、跟踪到 1 个也算「5%，变弱了」，可这种帧连位姿都定不下来，
/// 插进地图只是垃圾。
[[nodiscard]] bool trackingIsWeak(const KeyFrameDecisionInput& input, const KeyFrameDecisionConfig& config) {
  if (input.referenceMapPoints == 0 || input.trackedMapPoints < config.minTrackedPoints) {
    return false;
  }
  return ratioOf(input.trackedMapPoints, input.referenceMapPoints) < config.maxTrackedRatio;
}

}  // namespace

std::string KeyFrameDecision::describe() const {
  std::string text;
  switch (reason) {
    case KeyFrameDecisionReason::kAccepted:
      text = "插入关键帧";
      break;
    case KeyFrameDecisionReason::kForcedByMaxInterval:
      text = "插入关键帧：距上一关键帧已达强制上限";
      break;
    case KeyFrameDecisionReason::kAcceptedEmergency:
      text = "插入关键帧：跟踪即将崩，紧急补参考帧";
      break;
    case KeyFrameDecisionReason::kTrackingStillStrong:
      text = "不插入：跟踪仍然充分，暂不需要新参考帧";
      break;
    case KeyFrameDecisionReason::kTooSoon:
      text = "不插入：跟踪已变弱，但距上一关键帧的帧数不足";
      break;
    case KeyFrameDecisionReason::kMappingBusy:
      text = "不插入：局部建图正忙";
      break;
    case KeyFrameDecisionReason::kTooFewInliers:
      text = "不插入：内点比例过低";
      break;
    case KeyFrameDecisionReason::kTooLittleParallax:
      text = "不插入：相对参考帧的视差不足，插帧三角化不出新点";
      break;
  }
  text += "（跟踪比例 " + std::to_string(trackedRatio) + "，内点比例 " +
          std::to_string(inlierRatio) + "，中位视差 " + std::to_string(medianParallaxDeg) + "°）";
  return text;
}

KeyFrameDecider::KeyFrameDecider(KeyFrameDecisionConfig config) : mConfig(config) {
  if (mConfig.minFramesBetweenKeyFrames < 1) {
    throw std::invalid_argument("KeyFrameDecider: minFramesBetweenKeyFrames 必须大于等于 1");
  }
  if (mConfig.maxFramesBetweenKeyFrames < mConfig.minFramesBetweenKeyFrames) {
    throw std::invalid_argument(
        "KeyFrameDecider: maxFramesBetweenKeyFrames 必须大于等于 minFramesBetweenKeyFrames，当前 " +
        std::to_string(mConfig.maxFramesBetweenKeyFrames) + " < " +
        std::to_string(mConfig.minFramesBetweenKeyFrames));
  }
  if (mConfig.minTrackedPoints < 1) {
    throw std::invalid_argument("KeyFrameDecider: minTrackedPoints 必须大于等于 1");
  }
  requireRatio(mConfig.maxTrackedRatio, "maxTrackedRatio");
  requireRatio(mConfig.minInlierRatio, "minInlierRatio");
  requireRatio(mConfig.emergencyTrackedRatio, "emergencyTrackedRatio");
  if (mConfig.minInlierCount < 4) {
    throw std::invalid_argument("KeyFrameDecider: minInlierCount 必须大于等于 4，当前 " +
                                std::to_string(mConfig.minInlierCount));
  }
  // 视差下限只要求非负：0 表示关闭闸门，是合法的调试取值。
  if (!(mConfig.minParallaxDeg >= 0.0)) {
    throw std::invalid_argument("KeyFrameDecider: minParallaxDeg 必须非负（0 表示关闭视差闸门），当前 " +
                                std::to_string(mConfig.minParallaxDeg));
  }
}

KeyFrameDecision KeyFrameDecider::decide(const KeyFrameDecisionInput& input) const {
  KeyFrameDecision decision;
  decision.trackedRatio = ratioOf(input.trackedMapPoints, input.referenceMapPoints);
  decision.inlierRatio = ratioOf(input.inlierCount, input.correspondenceCount);
  decision.medianParallaxDeg = input.medianParallaxDeg;

  // 两个插入理由：c2「跟踪变弱，需要新参考帧」与 c1b「太久没插了，给个保底」。
  const bool trackingWeak = trackingIsWeak(input, mConfig);
  const bool forcedByInterval = input.framesSinceLastKeyFrame >= mConfig.maxFramesBetweenKeyFrames;
  // 紧急通道：跟踪点只剩参考帧可见点的一小撮。它不等最小间隔，因为崩塌是逐帧
  // 加速的——这一次放过去，下一帧内点就掉到 minInliers 以下，连位姿都没有了。
  const bool emergency =
      input.framesSinceLastKeyFrame > 0 && input.referenceMapPoints > 0 &&
      decision.trackedRatio < mConfig.emergencyTrackedRatio &&
      input.inlierCount >= mConfig.minInlierCount;

  // 顺序即优先级：先判「该不该插」，再判「现在能不能插」。
  // 这样日志里出现 kTooSoon 时，读的人立刻知道「跟踪确实弱了，只是还没到点」，
  // 而不是误以为质量有问题。
  if (!trackingWeak && !forcedByInterval && !emergency) {
    decision.reason = KeyFrameDecisionReason::kTrackingStillStrong;
    return decision;
  }
  if (emergency) {
    if (!input.localMappingIdle) {
      decision.reason = KeyFrameDecisionReason::kMappingBusy;
      return decision;
    }
    decision.insert = true;
    decision.reason = KeyFrameDecisionReason::kAcceptedEmergency;
    return decision;
  }
  // c1a 只约束「因为变弱而插」；c1b 强制路径上 framesSinceLastKeyFrame 已经
  // 不小于 maxFramesBetweenKeyFrames >= minFramesBetweenKeyFrames，这个闸门天然通过。
  if (input.framesSinceLastKeyFrame < mConfig.minFramesBetweenKeyFrames) {
    decision.reason = KeyFrameDecisionReason::kTooSoon;
    return decision;
  }
  if (!input.localMappingIdle) {
    decision.reason = KeyFrameDecisionReason::kMappingBusy;
    return decision;
  }
  // c3 排在最后：它是唯一「就算前面都成立也不该插」的否决项。位姿不可靠时
  // 插进去的关键帧会把误差写进地图，比不插更糟——强制插帧也不例外。
  // 内点数与内点比例两条都要过：比例高但只有 5 个内点时位姿同样定不住。
  if (input.inlierCount < mConfig.minInlierCount || input.correspondenceCount == 0 ||
      decision.inlierRatio < mConfig.minInlierRatio) {
    decision.reason = KeyFrameDecisionReason::kTooFewInliers;
    return decision;
  }
  // c4：视差闸门。位姿可信只是「能插」，还得「插了有用」——基线不张开时三角化
  // 出的点深度发散，插进去等于往地图里灌噪声。
  //
  // 两条豁免：
  // - `medianParallaxDeg <= 0`：调用方没测视差（旧调用点/上游没接），不做否决，
  //   否则一升级就把所有调用点的插帧全掐死。
  // - `forcedByInterval`：相机可能真的静止（手持停留、桌面静止段），此时视差
  //   恒为 0；若连强制路径也拦，地图会永久停在一个关键帧上，回环与 BA 都没有
  //   新数据可吃。保底路径必须留着。
  if (!forcedByInterval && input.medianParallaxDeg > 0.0 &&
      input.medianParallaxDeg < mConfig.minParallaxDeg) {
    decision.reason = KeyFrameDecisionReason::kTooLittleParallax;
    return decision;
  }

  decision.insert = true;
  decision.reason =
      forcedByInterval ? KeyFrameDecisionReason::kForcedByMaxInterval : KeyFrameDecisionReason::kAccepted;
  return decision;
}

}  // namespace sfc_slam::tracking
