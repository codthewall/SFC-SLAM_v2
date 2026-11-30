/**
 * @file tracking_session.cpp
 * @brief 跟踪状态机的实现。
 */

#include "tracking/tracking_session.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sfc_slam::tracking {

namespace {

/// 从跟踪结果或错误里取出「这一帧成功了没有」。
[[nodiscard]] bool isSuccess(const TrackOutcome& outcome) {
  return std::holds_alternative<TrackResult>(outcome);
}

/// 会话级结果的成功判定：`SessionOutcome` 是 `TrackOutcome` 的超集，
/// 多出来的只有 `SessionError`。两个重载共存是为了让 process() 的两个分支
/// 用同一个谓词，读起来不必区分「这一层的结果类型是哪个」。
[[nodiscard]] bool isSuccess(const SessionOutcome& outcome) {
  return std::holds_alternative<TrackResult>(outcome);
}

/**
 * @brief 这次失败是否「换个位姿初值就可能救回来」。
 *
 * kTooFewProjected：初值偏了，候选地图点整批投到视野外，或者投影落点离真实
 * 特征超过搜索半径——这类失败换初值重试收益最大，实测差 20 像素就能让对应数
 * 从几百降到个位数。
 * kPnpFailure / kTooFewInliers：对应已经拿到但几何不自洽，说明这批对应里混进了
 * 错配；换初值会换一批对应，因此也值得重试。
 * 其余（输入冲突、参考帧为空、BA 失败）与初值无关，重试只会白算一遍。
 */
[[nodiscard]] bool isPoseDependentFailure(const TrackingError& error) {
  switch (error.code) {
    case TrackingErrorCode::kTooFewProjected:
    case TrackingErrorCode::kPnpFailure:
    case TrackingErrorCode::kTooFewInliers:
      return true;
    case TrackingErrorCode::kInvalidInput:
    case TrackingErrorCode::kNoReferenceFrame:
    case TrackingErrorCode::kOptimizationFailure:
      return false;
  }
  return false;
}

/// 两个位姿是否视为同一个初始假设（平移 1 mm、旋转 0.001 rad 以内）。
///
/// 直接比矩阵元素而不是分解成平移/旋转：这里只用来避免重复计算同一个假设，
/// 元素级差异已经足够，省掉一次 SVD 的开销。
[[nodiscard]] bool posesAreClose(const utils::Mat4& lhs, const utils::Mat4& rhs) {
  double worst = 0.0;
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      worst = std::max(worst, std::fabs(lhs(row, col) - rhs(row, col)));
    }
  }
  return worst < 1e-3;
}

/// 新假设是否已经被前面的假设覆盖。
[[nodiscard]] bool alreadyTried(const std::vector<utils::Mat4>& tried,
                                const utils::Mat4& candidate) {
  return std::any_of(tried.begin(), tried.end(), [&candidate](const utils::Mat4& existing) {
    return posesAreClose(existing, candidate);
  });
}

/// 把重定位结果包成 `TrackResult`：上层只认这一种成功产物，不必分两套分支。
///
/// 字段口径说明：重定位没有「候选点投影」这一步，所以 `candidateCount` 与
/// `referenceVisibleCount` 都取描述子匹配上的点数、`skippedProjection` 记 0——
/// 于是「可见参考点数」等于匹配数，关键帧判定看到的比例就是「内点/匹配数」，
/// 与帧间跟踪的语义一致。
[[nodiscard]] TrackResult toTrackResult(const RelocalizeResult& relocalized) {
  TrackResult result;
  result.pose = relocalized.pose;
  result.inlierCount = relocalized.inlierCount;
  result.correspondenceCount = relocalized.correspondenceCount;
  result.candidateCount = relocalized.correspondenceCount;
  result.referenceVisibleCount = relocalized.correspondenceCount;
  result.relocalized = true;
  result.relocalizedKeyFrameId = relocalized.keyFrameId;
  return result;
}

/// 重定位无法执行的会话级错误。
[[nodiscard]] SessionError relocalizationError(std::string message) {
  SessionError error;
  error.code = SessionErrorCode::kRelocalizationUnavailable;
  error.message = std::move(message);
  return error;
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
    : mTracker(std::move(tracker)), mRelocalizer(config.relocalizer), mConfig(config) {
  if (mConfig.lostAfterConsecutiveFailures < 1) {
    throw std::invalid_argument("TrackingSession: lostAfterConsecutiveFailures 必须大于等于 1");
  }
  if (mConfig.relocalizeAfterConsecutiveFailures < 1) {
    throw std::invalid_argument(
        "TrackingSession: relocalizeAfterConsecutiveFailures 必须大于等于 1");
  }
}

TrackingSession::TrackingSession(TrackingSessionConfig config) : TrackingSession(Tracker{}, config) {}

SessionResult TrackingSession::process(const TrackInput& input) {
  SessionResult result;
  result.state = mState;
  result.consecutiveFailures = mConsecutiveFailures;
  result.enteredLost = false;
  result.relocalized = false;

  if (mState == TrackingState::kLost) {
    // 丢失期间不调跟踪器：参考帧与当前视野已经对不上，继续拿旧参考帧求解
    // 只会产出「看起来成功但位置完全错误」的位姿，那种位姿进了地图就再也
    // 纠不回来。但**每帧**都要试一次重定位：丢失段落里总有一帧会重新看到
    // 地图里认得出的地方，那帧就是恢复点。
    const SessionOutcome recovered = tryRelocalize(input);
    if (isSuccess(recovered)) {
      result.state = mState;  // tryRelocalize 已把状态置回 kTracking
      result.consecutiveFailures = mConsecutiveFailures;
      result.relocalized = true;
      result.outcome = recovered;
      return result;
    }
    SessionError error;
    error.code = SessionErrorCode::kLost;
    const SessionError* reason = std::get_if<SessionError>(&recovered);
    error.message = "跟踪已丢失，本帧重定位未认回";
    if (reason != nullptr && !reason->message.empty()) {
      error.message += "：" + reason->message;
    }
    result.outcome = error;
    return result;
  }

  const TrackOutcome outcome = trackWithFallback(input);
  if (isSuccess(outcome)) {
    mConsecutiveFailures = 0;
    result.consecutiveFailures = 0;
    result.outcome = std::get<TrackResult>(outcome);
    return result;
  }

  ++mConsecutiveFailures;
  // 连续失败到阈值时先给重定位一次机会，认回就不算丢失：此时地图完好、当前帧
  // 也没被写进地图，正是最该认位置的时刻。等到转入 LOST 再试，上层已经断了一帧。
  if (mConfig.relocalizationEnabled &&
      mConsecutiveFailures >= static_cast<std::size_t>(mConfig.relocalizeAfterConsecutiveFailures)) {
    const SessionOutcome recovered = tryRelocalize(input);
    if (isSuccess(recovered)) {
      result.state = mState;
      result.consecutiveFailures = 0;
      result.relocalized = true;
      result.outcome = recovered;
      return result;
    }
  }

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
  return attemptRelocalize(input);
}

SessionOutcome TrackingSession::attemptRelocalize(const TrackInput& input) const {
  if (!mConfig.relocalizationEnabled) {
    return relocalizationError("重定位已关闭（relocalizationEnabled=false）");
  }
  if (input.map == nullptr) {
    return relocalizationError("重定位需要地图（input.map 为空），无法检索候选关键帧");
  }
  if (input.camera == nullptr) {
    return relocalizationError("重定位需要相机模型（input.camera 为空），无法做 PnP");
  }

  const RelocalizeOutcome outcome = mRelocalizer.relocalize(input.features, *input.map, *input.camera);
  if (const RelocalizeError* error = std::get_if<RelocalizeError>(&outcome)) {
    return relocalizationError("重定位未认回：" + error->describe());
  }
  return toTrackResult(std::get<RelocalizeResult>(outcome));
}

SessionOutcome TrackingSession::tryRelocalize(const TrackInput& input) {
  const SessionOutcome outcome = attemptRelocalize(input);
  if (!isSuccess(outcome)) {
    return outcome;
  }
  const TrackResult& recovered = std::get<TrackResult>(outcome);
  // 认回即恢复：状态、计数一起清，位姿历史换成新位姿——重定位等于「从别处接上」，
  // 沿用旧速度当零速假设会把错误的位移带进下一帧。
  mState = TrackingState::kTracking;
  mConsecutiveFailures = 0;
  rememberPose(recovered);
  spdlog::info("TrackingSession: 重定位成功，认回关键帧 {}（对应 {}，内点 {}），恢复跟踪",
               recovered.relocalizedKeyFrameId, recovered.correspondenceCount,
               recovered.inlierCount);
  return outcome;
}

TrackOutcome TrackingSession::trackWithFallback(const TrackInput& input) {
  const TrackOutcome predicted = mTracker.track(input);
  if (isSuccess(predicted)) {
    rememberPose(std::get<TrackResult>(predicted));
    return predicted;
  }
  const TrackingError& firstError = std::get<TrackingError>(predicted);
  if (!mConfig.retryWithFallbackPoses || !isPoseDependentFailure(firstError)) {
    return predicted;
  }

  // 阶梯：预测位姿已试过，接着试「上一帧成功位姿」（零速）与「参考帧位姿」（零位移）。
  std::vector<utils::Mat4> tried{input.initialPose};
  std::vector<utils::Mat4> candidates;
  if (mLastPose.has_value()) {
    candidates.push_back(*mLastPose);
  }
  if (input.reference != nullptr) {
    candidates.push_back(input.reference->pose());
  }

  for (const utils::Mat4& candidate : candidates) {
    if (alreadyTried(tried, candidate)) {
      continue;
    }
    tried.push_back(candidate);
    const TrackOutcome retry = mTracker.track(input, candidate);
    if (!isSuccess(retry)) {
      continue;
    }
    const TrackResult& recovered = std::get<TrackResult>(retry);
    rememberPose(recovered);
    // 用 debug 而不是 warn：单帧靠后备初值救回来是预期内的正常路径，记成告警会
    // 让真正的地图问题淹没在重试噪声里；但排查抖动时又需要这条证据。
    spdlog::debug("TrackingSession: 时间戳 {:.3f} 的帧靠备用初值恢复跟踪（第 {} 个假设，内点 {}，首轮失败原因：{}）",
                  input.timestamp, tried.size() - 1, recovered.inlierCount,
                  firstError.describe());
    return retry;
  }
  return predicted;
}

void TrackingSession::rememberPose(const TrackResult& result) { mLastPose = result.pose; }

void TrackingSession::reset() {
  mState = TrackingState::kTracking;
  mConsecutiveFailures = 0;
  // 位姿历史一并清空：上层调 reset() 表示参考系可能已经换了（例如从当前帧重建），
  // 沿用旧位姿当零速假设会把错误的位移引进第一帧。
  mLastPose.reset();
}

}  // namespace sfc_slam::tracking
