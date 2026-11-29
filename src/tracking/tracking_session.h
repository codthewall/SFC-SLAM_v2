/**
 * @file tracking_session.h
 * @brief 跟踪状态机：TRACKING / LOST，以及重定位占位接口。
 *
 * 为什么状态机不回并进 `Tracker`：`Tracker::track` 是纯函数（同一位姿初值
 * 必得同一结果，可并发调用），而状态机天然带「连续失败计数」这种可变状态。
 * 两者合成一个类，`track` 就不再可重放，单帧精度测试也得先喂一串历史。
 * 因此：`Tracker` 保持无状态，`TrackingSession` 负责计数与状态迁移。
 *
 * 首版没有重定位（PLAN P6.4 明确只做占位）。进入 LOST 后不再尝试跟踪，
 * 也不猜位姿——猜出来的位姿会被上层当作真实轨迹写进地图，比丢帧危害大得多。
 */

#pragma once

#include <cstddef>
#include <string>
#include <variant>

#include "tracking/tracker.h"

namespace sfc_slam::tracking {

/// 会话状态。
enum class TrackingState {
  kTracking,  ///< 正常跟踪（含偶发单帧失败，尚未达到丢失阈值）
  kLost,      ///< 已判定丢失，需重定位才能恢复
};

/// 会话级错误（与单帧跟踪失败 `TrackingError` 区分：这里的问题不在这一帧）。
enum class SessionErrorCode {
  kLost,                       ///< 会话处于 LOST，本帧不尝试跟踪
  kRelocalizationUnavailable,  ///< 重定位尚未实现（P6.4 占位）
};

/// 会话级错误。
struct SessionError {
  SessionErrorCode code = SessionErrorCode::kLost;
  std::string message;

  /// 拼成一句可读的错误文本。
  [[nodiscard]] std::string describe() const;
};

/// 一帧的处理结果：成功跟踪、单帧失败、或会话拒绝，三者取一。
using SessionOutcome = std::variant<TrackResult, TrackingError, SessionError>;

/**
 * @brief 会话参数。
 *
 * 丢失判定用「连续失败帧数」而不是「单帧失败」：遮挡、模糊、运动过快都会
 * 造成孤立的一两帧失败，若立刻判丢失，状态会在 TRACKING/LOST 之间反复跳，
 * 上层拿到的轨迹也随之断裂。
 */
struct TrackingSessionConfig {
  /// 连续多少帧失败判定为丢失。必须 ≥ 1。
  int lostAfterConsecutiveFailures = 3;
};

/// `process()` 的返回值：无论成败都带上迁移后的状态。
struct SessionResult {
  /// 本帧处理完之后的会话状态。
  TrackingState state = TrackingState::kTracking;
  /// 当前连续失败帧数（LOST 后保持在上限值，不再累加）。
  std::size_t consecutiveFailures = 0;
  /// 本帧是否「刚刚」转入 LOST（只在迁移发生的那一帧为 true，供上层打日志）。
  bool enteredLost = false;
  /// 本帧结果。
  SessionOutcome outcome;
};

/**
 * @brief 带状态的跟踪会话。
 *
 * 用法：每帧调 `process()`；`state()` 为 `kLost` 后调用 `relocalize()`（首版
 * 恒返回「未实现」），或由上层调 `reset()` 从当前帧重新开始。
 */
class TrackingSession {
 public:
  /**
   * @param tracker 单帧跟踪器（按值持有，便于测试注入关闭 BA 的实例）。
   * @param config 会话参数。
   * @throw std::invalid_argument `lostAfterConsecutiveFailures < 1`。
   */
  explicit TrackingSession(Tracker tracker, TrackingSessionConfig config = {});

  /// 用默认跟踪器构造。
  explicit TrackingSession(TrackingSessionConfig config = {});

  /// 当前状态。
  [[nodiscard]] TrackingState state() const { return mState; }

  /// 当前连续失败帧数。
  [[nodiscard]] std::size_t consecutiveFailures() const { return mConsecutiveFailures; }

  /// 当前会话参数。
  [[nodiscard]] TrackingSessionConfig config() const { return mConfig; }

  /**
   * @brief 处理一帧。
   *
   * TRACKING 下调用 `Tracker::track`：成功清零计数，失败累加，达到阈值转入 LOST
   * 并记一条 error 级日志。LOST 下直接返回 `kLost` 错误，**不调用跟踪器**——
   * 丢失期间的地图点与参考帧已经对不上，继续用旧参考帧跟踪只会产出错误位姿。
   *
   * @param input 帧数据、位姿初值与参考关键帧。
   * @return 迁移后的状态与本帧结果。
   */
  [[nodiscard]] SessionResult process(const TrackInput& input);

  /**
   * @brief 重定位占位。
   *
   * 首版恒返回 `kRelocalizationUnavailable`。写成「能调用但明确返回未实现」而不是
   * 不提供接口：上层 `System` 的状态机需要这个分支存在，否则 P8 编排时还得回头
   * 改接口签名。
   *
   * @param input 保留形参，将来实现时用它做候选关键帧检索。
   * @return 恒为会话级错误。
   */
  [[nodiscard]] SessionOutcome relocalize(const TrackInput& input) const;

  /// 回到 TRACKING 并清零失败计数（用于上层确认需要从当前帧重建跟踪）。
  void reset();

 private:
  Tracker mTracker;
  TrackingSessionConfig mConfig;
  TrackingState mState = TrackingState::kTracking;
  std::size_t mConsecutiveFailures = 0;
};

/// 把状态转成可读文本，用于日志。
[[nodiscard]] std::string describeTrackingState(TrackingState state);

}  // namespace sfc_slam::tracking
