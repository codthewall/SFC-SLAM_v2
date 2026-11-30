/**
 * @file tracking_session.h
 * @brief 跟踪状态机：TRACKING / LOST，以及丢失后的重定位恢复。
 *
 * 为什么状态机不回并进 `Tracker`：`Tracker::track` 是纯函数（同一位姿初值
 * 必得同一结果，可并发调用），而状态机天然带「连续失败计数」这种可变状态。
 * 两者合成一个类，`track` 就不再可重放，单帧精度测试也得先喂一串历史。
 * 因此：`Tracker` 保持无状态，`TrackingSession` 负责计数与状态迁移。
 *
 * 重定位（P0-1）：连续失败到 `relocalizeAfterConsecutiveFailures` 时先不判丢失，
 * 而是拿当前帧去**全部关键帧**里认回一个位姿（`tracking/relocalizer.h`）。认回来
 * 就清零计数继续跟踪，认不回才走原路径计入失败、转 LOST。这么排的原因：连续
 * 两帧失败往往只是初值跑飞，此刻直接判 LOST 会把「一次抖动」放大成「整段轨迹
 * 断掉」，而这时地图还是完整的、当前帧也没被污染，正是重定位最该出场的时刻。
 */

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>
#include <variant>

#include "tracking/relocalizer.h"
#include "tracking/tracker.h"

namespace sfc_slam::tracking {

/// 会话状态。
enum class TrackingState {
  kTracking,  ///< 正常跟踪（含偶发单帧失败，尚未达到丢失阈值）
  kLost,      ///< 已判定丢失，需重定位才能恢复
};

/// 会话级错误（与单帧跟踪失败 `TrackingError` 区分：这里的问题不在这一帧）。
enum class SessionErrorCode {
  kLost,                       ///< 会话处于 LOST 且本帧重定位未认回
  kRelocalizationUnavailable,  ///< 重定位无法执行（缺地图/相机模型，或未认回）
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
  /**
   * 首轮跟踪失败后，是否按「上一帧成功位姿 → 参考帧位姿」再试一次。
   *
   * 为什么需要：投影匹配的成败几乎完全由位姿初值决定。恒速模型健康时预测误差
   * 只有几像素，一旦上一帧失败（或运动突然改变方向），外推会把初值推到几十像素
   * 之外，半径 20 内的候选整批换掉——实测会从几百个对应急降到 1 个，下一帧必然
   * 也是失败，于是连续 3 帧拉满直接 LOST。换一个初值重试的成本只有一次匹配
   * （约几毫秒），却能把「一次抖动 → 整段丢失」压回「单帧重试成功」。
   */
  bool retryWithFallbackPoses = true;
  /**
   * 连续失败多少帧后先尝试重定位（而不是直接计入失败）。
   *
   * 取 2 而不是等于丢失阈值 3：留出一帧余量，让重定位在「还来得及」的时候出场。
   * 若等到第 3 帧，进入 LOST 后本帧已经不再跟踪，重定位必须在 LOST 分支里做，
   * 那时若也认不回，上层看到的就是「刚进 LOST 就已经没有可用信息」。
   */
  int relocalizeAfterConsecutiveFailures = 2;
  /// 是否启用重定位。关掉后行为回到「LOST 只能靠 reset() 恢复」，便于对照实验。
  bool relocalizationEnabled = true;
  /// 重定位自身的参数（候选关键帧数、内点下限、歧义余量等）。
  RelocalizerConfig relocalizer;
};

/// `process()` 的返回值：无论成败都带上迁移后的状态。
struct SessionResult {
  /// 本帧处理完之后的会话状态。
  TrackingState state = TrackingState::kTracking;
  /// 当前连续失败帧数（LOST 后保持在上限值，不再累加）。
  std::size_t consecutiveFailures = 0;
  /// 本帧是否「刚刚」转入 LOST（只在迁移发生的那一帧为 true，供上层打日志）。
  bool enteredLost = false;
  /// 本帧是否靠重定位认回来（true 时 `outcome` 里的 `TrackResult::relocalized` 也为 true）。
  ///
  /// 上层拿它决定要不要重置运动模型、把参考关键帧切到认回的那一帧：重定位等于
  /// 「从别处接上」，之前的速度估计已经无意义。
  bool relocalized = false;
  /// 本帧结果。
  SessionOutcome outcome;
};

/**
 * @brief 带状态的跟踪会话。
 *
 * 用法：每帧调 `process()`。TRACKING 下正常跟踪；连续失败到重定位阈值时先尝试
 * 重定位，认不回则计入失败，达到 `lostAfterConsecutiveFailures` 转入 LOST；
 * LOST 下**每帧**都尝试重定位，认回即恢复 TRACKING，认不回则继续等下一帧。
 */
class TrackingSession {
 public:
  /**
   * @param tracker 单帧跟踪器（按值持有，便于测试注入关闭 BA 的实例）。
   * @param config 会话参数。
   * @throw std::invalid_argument `lostAfterConsecutiveFailures < 1`、
   *        `relocalizeAfterConsecutiveFailures < 1`，或重定位参数非法。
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
   * TRACKING 下调用 `Tracker::track`（含备用初值阶梯）：成功清零计数；失败时若
   * 连续失败已达 `relocalizeAfterConsecutiveFailures` 就先试重定位，认回则清零
   * 计数、置 `relocalized`；否则累加计数，达到 `lostAfterConsecutiveFailures`
   * 转入 LOST 并记一条 error 级日志。
   *
   * LOST 下**不**调用跟踪器（参考帧与当前视野已经对不上），而是每帧尝试重定位：
   * 认回即恢复 TRACKING，认不回返回 `kLost` 错误。丢失期间不猜位姿——猜出来的
   * 位姿会被上层当作真实轨迹写进地图，比丢帧危害大得多。
   *
   * @param input 帧数据、位姿初值与参考关键帧；重定位还需要 `input.map` 与
   *        `input.camera`，缺任一个都只能判定「无法重定位」。
   * @return 迁移后的状态与本帧结果。
   */
  [[nodiscard]] SessionResult process(const TrackInput& input);

  /**
   * @brief 用当前帧在地图里重定位（不改会话状态，纯查询）。
   *
   * 单独暴露出来是为了让上层能在「自认为健康但其实跑飞」时主动校对，也让单测
   * 可以直接验证重定位的判定口径而不用先制造一串失败帧。状态迁移仍由
   * `process()` 独占——两个入口都能改状态的话，「谁把状态改回去的」会变成
   * 只有日志能回答的问题。
   *
   * @param input 至少需要 `features`、`map`、`camera`。
   * @return 成功时为 `TrackResult`（`relocalized` 为 true，并带认回的关键帧编号）；
   *         失败时为 `SessionError`：缺地图/相机模型或未认回都记
   *         `kRelocalizationUnavailable`，具体原因在 `message` 里。
   */
  [[nodiscard]] SessionOutcome relocalize(const TrackInput& input) const;

  /// 回到 TRACKING 并清零失败计数（用于上层确认需要从当前帧重建跟踪）。
  void reset();

 private:
  /**
   * @brief 带备用初值的跟踪：预测初值失败后按阶梯重试。
   *
   * 阶梯顺序：预测初值（调用方给的 `input.initialPose`）→ 上一帧成功位姿
   * （零速假设）→ 参考关键帧位姿（零位移假设）。后两者与前面的位姿几乎相同时
   * 跳过，避免对同一假设重复计算。只在几何型失败（对应太少、PnP 无解、内点不足）
   * 上重试：输入错误或参考帧为空换初值也救不回来。
   *
   * @param input 本帧输入。
   * @return 第一个成功的尝试；全部失败时返回预测初值那一次的错误（口径与关闭
   *         重试时一致，日志和计数才可比）。
   */
  [[nodiscard]] TrackOutcome trackWithFallback(const TrackInput& input);

  /**
   * @brief 尝试一次重定位，成功时把状态清回 TRACKING。
   *
   * @param input 本帧输入（需要 features / map / camera）。
   * @return 成功时的跟踪结果；失败时的会话级错误（具体原因写在 message 里）。
   */
  [[nodiscard]] SessionOutcome tryRelocalize(const TrackInput& input);

  /**
   * @brief 只做重定位计算，不碰任何成员状态。
   *
   * 拆出来的理由：`relocalize()`（公开，const）与 `tryRelocalize()`（内部，改状态）
   * 的判定口径必须完全一致，否则单测验证的口径和实际跑的口径会悄悄分叉。
   *
   * @return 成功时为 `TrackResult`，失败时为 `SessionError`。
   */
  [[nodiscard]] SessionOutcome attemptRelocalize(const TrackInput& input) const;

  /// 记住成功位姿，供下一帧当后备初值。
  void rememberPose(const TrackResult& result);

  Tracker mTracker;
  Relocalizer mRelocalizer;
  TrackingSessionConfig mConfig;
  TrackingState mState = TrackingState::kTracking;
  std::size_t mConsecutiveFailures = 0;
  /// 最近一次成功跟踪的位姿；零速假设的后备初值。
  std::optional<utils::Mat4> mLastPose;
};

/// 把状态转成可读文本，用于日志。
[[nodiscard]] std::string describeTrackingState(TrackingState state);

}  // namespace sfc_slam::tracking
