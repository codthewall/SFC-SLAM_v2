/**
 * @file keyframe_decision.h
 * @brief 关键帧插入判定：帧数间隔、局部建图空闲、跟踪质量三条闸门。
 */

#pragma once

#include <cstddef>
#include <string>

namespace sfc_slam::tracking {

/// 判定结论的原因。命中第一条不满足的闸门即返回，顺序与 `KeyFrameDecisionInput` 的字段一致。
enum class KeyFrameDecisionReason {
  /// 三条闸门全部通过。
  kAccepted,
  /// 距上一个关键帧的帧数还不到下限。
  kTooSoon,
  /// 局部建图线程正忙，此时插入只会堆积待处理关键帧。
  kMappingBusy,
  /// 成功跟踪到的地图点占参考帧可见点的比例过低。
  kTooFewTracked,
  /// 内点占 3D-2D 对应的比例过低。
  kTooFewInliers,
};

/// 判定的阈值。
struct KeyFrameDecisionConfig {
  /// 两个关键帧之间至少要隔多少帧。
  int minFramesBetweenKeyFrames = 20;
  /// 跟踪到的地图点占参考帧可见地图点的最低比例。
  double minTrackedRatio = 0.9;
  /// 内点占 3D-2D 对应的最低比例。
  double minInlierRatio = 0.25;
};

/// 一次判定的输入。
///
/// 全部用「计数」而非「比例」传入，比例在这里算：调用方各处若各算一遍，
/// 分母取谁（参考帧可见点数？上一帧跟踪成功数？）很容易不一致，
/// 而比例算错只会表现为「插入节奏不对」，很难定位。
struct KeyFrameDecisionInput {
  /// 自上一个关键帧以来经过的帧数（不含当前帧）。
  int framesSinceLastKeyFrame = 0;
  /// 局部建图是否空闲。
  bool localMappingIdle = true;
  /// 当前帧成功跟踪到的地图点数。
  std::size_t trackedMapPoints = 0;
  /// 参考帧可见的地图点总数（跟踪比例的分母）。
  std::size_t referenceMapPoints = 0;
  /// PnP 内点数。
  std::size_t inlierCount = 0;
  /// 参与 PnP 的 3D-2D 对应数（内点比例的分母）。
  std::size_t correspondenceCount = 0;
};

/// 判定结果。除了「插不插」还带上算出的两个比例与实际命中的闸门，
/// 便于日志定位是哪一条拦下的。
struct KeyFrameDecision {
  /// 是否插入关键帧。
  bool insert = false;
  /// 命中的闸门（`kAccepted` 表示插入）。
  KeyFrameDecisionReason reason = KeyFrameDecisionReason::kTooSoon;
  /// 跟踪到的地图点比例，分母为 0 时记 0。
  double trackedRatio = 0.0;
  /// 内点比例，分母为 0 时记 0。
  double inlierRatio = 0.0;
  /// 人类可读的一句话结论，用于日志。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 关键帧插入判定器。
 *
 * 三条闸门取合取（全部满足才插入）：帧数够、建图空闲、跟踪质量达标。
 *
 * 与 ORB-SLAM3 `NeedNewKeyFrame()` 的差别：原版是 `(c1 || c2) && c3` 的析取形式，
 * 其中 c2 允许在「跟踪变弱」时无视帧数间隔强行插帧。首版没有那一路信号
 * （跟踪强弱要到 P6.4 的 LOST 状态才成型），按 PLAN 的显式描述取合取。
 * 少了强行插帧，代价是快速运动时可能插得偏晚；这条留到 P8 评测时再看是否需要补。
 */
class KeyFrameDecider {
 public:
  /**
   * @param config 判定阈值。
   * @throw std::invalid_argument 阈值非法（帧数下限 < 1、比例不在 [0, 1]）。
   */
  explicit KeyFrameDecider(KeyFrameDecisionConfig config = {});

  /// 当前阈值。
  [[nodiscard]] KeyFrameDecisionConfig config() const { return mConfig; }

  /// 做一次判定。纯函数，不改内部状态——「距上一关键帧多少帧」由调用方持有。
  [[nodiscard]] KeyFrameDecision decide(const KeyFrameDecisionInput& input) const;

 private:
  KeyFrameDecisionConfig mConfig;
};

}  // namespace sfc_slam::tracking
