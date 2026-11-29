/**
 * @file keyframe_decision.h
 * @brief 关键帧插入判定：时间触发（c1）与跟踪变弱（c2）的合取，外加内点质量闸门（c3）。
 */

#pragma once

#include <cstddef>
#include <string>

namespace sfc_slam::tracking {

/// 判定结论的原因。命中第一条不满足的闸门即返回。
enum class KeyFrameDecisionReason {
  /// c1a（时间到）与 c2（跟踪变弱）同时成立，内点质量达标——插入。
  kAccepted,
  /// 距上一关键帧已到强制上限，即使跟踪健康也插入（保底）。
  kForcedByMaxInterval,
  /// 紧急通道：跟踪点已掉到参考帧的很小一部分（且内点绝对数仍够），
  /// 不等最小间隔立刻插入——此时再等几帧就没有可用参考帧了。
  kAcceptedEmergency,
  /// 跟踪相对参考帧仍然充分，且未到强制上限——没有插入的理由。
  kTrackingStillStrong,
  /// 跟踪确实变弱，但距上一关键帧还不够久。
  kTooSoon,
  /// 局部建图线程正忙，此时插入只会堆积待处理关键帧。
  kMappingBusy,
  /// 内点比例过低：本帧位姿本身不可靠，插进去会让三角化吃到错位观测。
  kTooFewInliers,
};

/// 判定的阈值。
struct KeyFrameDecisionConfig {
  /// c1a：跟踪变弱时，两个关键帧之间至少要隔多少帧。
  int minFramesBetweenKeyFrames = 20;
  /// c1b：强制上限——无论跟踪多健康，隔这么多帧也要插一个。
  ///
  /// 少了这一条，只要跟踪一直顺畅（合成匀速序列、贴桌面慢移）就永远不插帧，
  /// 地图停止增长、视差恒为零，退化成一个只认首帧的 VO。原版 ORB-SLAM3 同样
  /// 有 `mMaxFrames` 兜底。
  int maxFramesBetweenKeyFrames = 30;
  /// c2：跟踪到的地图点占参考帧可见点的比例**低于**此值才算「跟踪变弱」。
  ///
  /// 方向必须记牢：这是「变弱才插」，不是「健康才插」。写成「健康才插」会让
  /// 跟踪顺利时永不插帧（参考帧一直是同一张，视差始终为零），而真正需要新
  /// 参考帧时又被质量闸门拦下——跟踪一旦滑出首帧视野就再也对不上。
  double maxTrackedRatio = 0.9;
  /// c2 的兜底：跟踪点少于这个数时比例已经不可信（几个点也能算出很小的比例）。
  std::size_t minTrackedPoints = 15;
  /// c3：内点占 3D-2D 对应的最低比例。
  double minInlierRatio = 0.25;
  /// 紧急通道阈值：跟踪点占参考帧可见点的比例低于此值，判定「跟踪正在崩」。
  ///
  /// 0.25 与原版 ORB-SLAM `nTrackedMapPoints < nRefMatches * 0.25` 一致。它比
  /// `maxTrackedRatio` 苛刻得多，正是这个「苛刻」让它能区分「需要换参考帧」和
  /// 「马上就没了」：前者还能等最小间隔，后者一秒都等不了。
  double emergencyTrackedRatio = 0.25;
  /// 紧急通道的内点绝对数下限：位姿可信要数内点个数，不看比例。
  ///
  /// 崩塌时比例天然很低（29/166 = 0.17），用比例当闸门等于在北风里关窗——
  /// 越是需要插帧的时刻，比例越难看。
  std::size_t minInlierCount = 20;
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
  /// 当前帧成功跟踪到的地图点数（c2 的分子）。
  std::size_t trackedMapPoints = 0;
  /// 参考帧可见的地图点总数（c2 的分母）。
  std::size_t referenceMapPoints = 0;
  /// PnP 内点数。
  std::size_t inlierCount = 0;
  /// 参与 PnP 的 3D-2D 对应数（c3 的分母）。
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
 * 与 ORB-SLAM3 `NeedNewKeyFrame()` 的对应关系（纯 RGB-D，无 IMU，故 c1c 不参与）：
 * - `c1` 时间触发：距上一关键帧 ≥ `minFramesBetweenKeyFrames` 帧。
 * - `c2` 跟踪变弱：`trackedMapPoints / referenceMapPoints < maxTrackedRatio`，
 *   且 `trackedMapPoints` 超过 `minTrackedPoints` 才有意义。
 * - `c3` 位姿可靠：`inlierCount / correspondenceCount ≥ minInlierRatio`。
 *
 * 插入条件为 `c1 && c2 && c3`（另需局部建图空闲）。
 *
 * 另有一条**紧急通道**：跟踪点掉到 `emergencyTrackedRatio` 以下且内点数仍达
 * `minInlierCount` 时，跳过 `c1` 的间隔闸门与 `c3` 的比例闸门直接插入。少了它，
 * 跟踪崩塌的那几帧会先被记成 `kTooSoon`，等间隔够了跟踪点已经掉到
 * `minTrackedPoints` 以下，`c2` 连「变弱」都不再成立，随即整段丢失。
 *
 * **`c2` 的方向是这里最容易写反的一处**。原版 `thRefRatio = 0.9` 是拿来判
 * 「相对参考帧丢了多少点」，属于「需要新参考帧」的信号；把它读成「跟踪要
 * 保持 90% 以上才配插帧」会让逻辑整个倒过来：跟踪越顺利越不插帧，参考帧
 * 永远是同一张，视差恒为零，一旦滑出视野就直接丢失。
 */
class KeyFrameDecider {
 public:
  /**
   * @param config 判定阈值。
   * @throw std::invalid_argument 阈值非法（帧数下限 < 1、比例不在 [0, 1]、
   *        `minTrackedPoints` 为 0）。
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
