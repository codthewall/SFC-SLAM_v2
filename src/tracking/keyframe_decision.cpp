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
  const double ratio = ratioOf(input.trackedMapPoints, input.referenceMapPoints);
  if (!(config.trackedRatioHysteresis > 0.0)) {
    return ratio < config.maxTrackedRatio;
  }
  const double low = config.maxTrackedRatio - config.trackedRatioHysteresis;
  const double high = config.maxTrackedRatio + config.trackedRatioHysteresis;
  if (ratio < low) {
    return true;
  }
  if (ratio >= high) {
    return false;
  }
  // 带内：沿用上一帧的结论。c2 的方向与 c4 相反——「变弱」是插入的理由，
  // 所以带内直接保持 input.trackingWeak，不需要翻转。
  return input.trackingWeak;
}

/**
 * c3 的内点质量判定：硬比较 + 可选滞回。
 *
 * 硬比较有三条（内点绝对数、对应数非零、内点比例），滞回只作用于最后一条——
 * 绝对数与「除数非零」不是连续量，软化没有意义。
 */
[[nodiscard]] bool inlierQualityOk(const KeyFrameDecisionInput& input, const KeyFrameDecisionConfig& config,
                                   double inlierRatio) {
  if (input.inlierCount < config.minInlierCount || input.correspondenceCount == 0) {
    return false;
  }
  if (!(config.inlierRatioHysteresis > 0.0)) {
    return inlierRatio >= config.minInlierRatio;
  }
  const double low = config.minInlierRatio - config.inlierRatioHysteresis;
  const double high = config.minInlierRatio + config.inlierRatioHysteresis;
  if (inlierRatio >= high) {
    return true;
  }
  if (inlierRatio < low) {
    return false;
  }
  return input.inlierQualityOk;
}

/**
 * c4 的视差闸门：硬比较 + 可选滞回。
 *
 * 硬比较的语义是「视差低于阈值就否决」。带宽为 0 时就是这一条，行为与加滞回
 * 之前逐位一致（旧配置不受影响）。
 *
 * 带宽 > 0 时把阈值两侧 `±hysteresis` 的带内区域交给历史状态：
 * 落在带内就沿用 `previousOpen`，只有明确跨出带才翻转。这样 1.99° 与 2.01°
 * 不再通向两个世界——实测（交接文档 §21）那正是 fr2 上 KF19 分叉的直接原因。
 *
 * 三种「不做否决」的豁免必须保留，否则一升级就把插帧全掐死：
 * - `medianParallaxDeg <= 0`：调用方没测视差，不是「确实没有视差」；
 * - `minParallaxDeg <= 0`：闸门本身就关掉了；
 * - `forcedByInterval`：相机真的静止时视差恒为 0，保底路径必须留着。
 */
[[nodiscard]] bool parallaxGateOpen(const KeyFrameDecisionInput& input, const KeyFrameDecisionConfig& config) {
  if (!(input.medianParallaxDeg > 0.0) || !(config.minParallaxDeg > 0.0)) {
    return true;
  }
  if (!(config.parallaxHysteresisDeg > 0.0)) {
    return input.medianParallaxDeg >= config.minParallaxDeg;
  }
  const double low = config.minParallaxDeg - config.parallaxHysteresisDeg;
  const double high = config.minParallaxDeg + config.parallaxHysteresisDeg;
  if (input.medianParallaxDeg >= high) {
    return true;
  }
  if (input.medianParallaxDeg < low) {
    return false;
  }
  // 带内：沿用上一帧的结论。这是唯一与「直接比较」不同的一条路径。
  return input.parallaxGateOpen;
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
  // 滞回带宽同样只要求非负：0 = 关闭，回到原来的硬比较行为。
  if (!(mConfig.parallaxHysteresisDeg >= 0.0)) {
    throw std::invalid_argument("KeyFrameDecider: parallaxHysteresisDeg 必须非负（0 表示关闭滞回），当前 " +
                                std::to_string(mConfig.parallaxHysteresisDeg));
  }
  if (!(mConfig.trackedRatioHysteresis >= 0.0)) {
    throw std::invalid_argument(
        "KeyFrameDecider: trackedRatioHysteresis 必须非负（0 表示关闭滞回），当前 " +
        std::to_string(mConfig.trackedRatioHysteresis));
  }
  if (!(mConfig.inlierRatioHysteresis >= 0.0)) {
    throw std::invalid_argument(
        "KeyFrameDecider: inlierRatioHysteresis 必须非负（0 表示关闭滞回），当前 " +
        std::to_string(mConfig.inlierRatioHysteresis));
  }
}

KeyFrameDecision KeyFrameDecider::decide(const KeyFrameDecisionInput& input) const {
  KeyFrameDecision decision;
  decision.trackedRatio = ratioOf(input.trackedMapPoints, input.referenceMapPoints);
  decision.inlierRatio = ratioOf(input.inlierCount, input.correspondenceCount);
  decision.medianParallaxDeg = input.medianParallaxDeg;
  // 闸门状态必须在任何 early return 之前算出来。绝大多数帧走的是
  // `kTrackingStillStrong`（跟踪健康，不该插），它们在 c4 之前就返回了；
  // 若把计算留在 c4 那里，这些帧会把滞回状态重置成默认值 true，
  // 等于带内永远读到「上一帧开着」——滞回就退化成了「永不关闭」。
  const bool parallaxOk = parallaxGateOpen(input, mConfig);
  decision.parallaxGateOpen = parallaxOk;
  // c3 的结论也在 early return 之前算：理由同 c4——绝大多数帧走
  // kTrackingStillStrong 或 kTooSoon，它们同样要带回滞回状态。
  const bool inliersOk = inlierQualityOk(input, mConfig, decision.inlierRatio);
  decision.inlierQualityOk = inliersOk;

  // 两个插入理由：c2「跟踪变弱，需要新参考帧」与 c1b「太久没插了，给个保底」。
  const bool trackingWeak = trackingIsWeak(input, mConfig);
  decision.trackingWeak = trackingWeak;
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
  //
  // 加滞回后比例那条由 inlierQualityOk 负责：比例落在阈值 ±h 带内时沿用上一帧
  // 的结论。带宽 0.02 意味着最坏情况放进来的帧内点比例是 0.23（阈值 0.25），
  // 仍在「能定住位姿」的范围里；绝对内点数那条没有软化，15 个点的硬底线不变。
  if (!inliersOk) {
    decision.reason = KeyFrameDecisionReason::kTooFewInliers;
    return decision;
  }
  // c4：视差闸门。位姿可信只是「能插」，还得「插了有用」——基线不张开时三角化
  // 出的点深度发散，插进去等于往地图里灌噪声。
  //
  // 三条豁免（`forcedByInterval`、未测视差、闸门自身关闭）都在 parallaxGateOpen
  // 里处理，这里只负责「闸门关了就不插入」。
  if (!forcedByInterval && !parallaxOk) {
    decision.reason = KeyFrameDecisionReason::kTooLittleParallax;
    return decision;
  }

  decision.insert = true;
  decision.reason =
      forcedByInterval ? KeyFrameDecisionReason::kForcedByMaxInterval : KeyFrameDecisionReason::kAccepted;
  return decision;
}

}  // namespace sfc_slam::tracking
