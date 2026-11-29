/**
 * @file tracking_session.cpp
 * @brief 跟踪状态机的实现。
 */

#include "tracking/tracking_session.h"

#include <spdlog/spdlog.h>

#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

namespace sfc_slam::tracking {

namespace {

/// 从跟踪结果或错误里取出「这一帧成功了没有」。
[[nodiscard]] bool isSuccess(const TrackOutcome& outcome) {
  return std::holds_alternative<TrackResult>(outcome);
}

}  // namespace

std::string SessionError::describe() const { return message; }

std::string describeTrackingState(TrackingState state) {
  switch (state) {
    case TrackingState::kTracking:
      return "TRACKING";
    case TrackingState::kLost:
      return "LOST";
  }
  return "UNKNOWN";
}

TrackingSession::TrackingSession(Tracker tracker, TrackingSessionConfig config)
    : mTracker(std::move(tracker)), mConfig(config) {
  if (mConfig.lostAfterConsecutiveFailures < 1) {
    throw std::invalid_argument("TrackingSession: lostAfterConsecutiveFailures 必须大于等于 1");
  }
}

TrackingSession::TrackingSession(TrackingSessionConfig config) : TrackingSession(Tracker{}, config) {}

SessionResult TrackingSession::process(const TrackInput& input) {
  SessionResult result;
  result.state = mState;
  result.consecutiveFailures = mConsecutiveFailures;
  result.enteredLost = false;

  if (mState == TrackingState::kLost) {
    // 丢失期间不调跟踪器：参考帧与当前视野已经对不上，继续拿旧参考帧求解
    // 只会产出「看起来成功但位置完全错误」的位姿，那种位姿进了地图就再也
    // 纠不回来。
    SessionError error;
    error.code = SessionErrorCode::kLost;
    error.message = "跟踪已丢失，本帧不尝试跟踪，需先重定位";
    result.outcome = error;
    return result;
  }

  const TrackOutcome outcome = mTracker.track(input);
  if (isSuccess(outcome)) {
    mConsecutiveFailures = 0;
    result.consecutiveFailures = 0;
    result.outcome = std::get<TrackResult>(outcome);
    return result;
  }

  ++mConsecutiveFailures;
  if (mConsecutiveFailures >= static_cast<std::size_t>(mConfig.lostAfterConsecutiveFailures)) {
    mState = TrackingState::kLost;
    result.state = TrackingState::kLost;
    result.enteredLost = true;
    // 只在迁移这一帧打日志：后续每帧都打会把日志刷满，反而看不见真正的事件点。
    spdlog::error("TrackingSession: 连续 {} 帧跟踪失败，转入 LOST", mConsecutiveFailures);
  } else {
    spdlog::warn("TrackingSession: 时间戳 {:.3f} 的帧跟踪失败（连续失败 {} 次）：{}",
                 input.timestamp, mConsecutiveFailures,
                 std::get<TrackingError>(outcome).describe());
  }
  result.consecutiveFailures = mConsecutiveFailures;
  result.outcome = std::get<TrackingError>(outcome);
  return result;
}

SessionOutcome TrackingSession::relocalize(const TrackInput& input) const {
  // 形参保留：将来实现时要用它检索候选关键帧、做特征匹配与 PnP。
  static_cast<void>(input);
  SessionError error;
  error.code = SessionErrorCode::kRelocalizationUnavailable;
  error.message = "重定位尚未实现（P6.4 占位），需上层决定从当前帧重建跟踪";
  return error;
}

void TrackingSession::reset() {
  mState = TrackingState::kTracking;
  mConsecutiveFailures = 0;
}

}  // namespace sfc_slam::tracking
