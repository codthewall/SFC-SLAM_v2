#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "mapping/local_ba.h"
#include "optimization/optimizer.h"

namespace sfc_slam::mapping {

/**
 * @brief 异步局部 BA 的累计统计，进程结束时打一行日志用。
 */
struct AsyncLocalBaStats {
  std::size_t submitted = 0;        ///< 成功入队的快照数
  std::size_t droppedWhileBusy = 0; ///< 入队时后台还在算上一份，这次覆盖了排队中的旧请求
  std::size_t applied = 0;          ///< 成功写回地图的解数
  std::size_t discarded = 0;        ///< 被更新的解覆盖、或写回时发现已过期而丢掉的解数
  std::size_t solverFailures = 0;   ///< 求解失败次数
  double totalSolveMillis = 0.0;    ///< 后台线程累计求解耗时
};

/**
 * @brief 把局部 BA 挪到后台线程，主线程不再为它停住。
 *
 * 设计约束（很重要，改动前先读）：`map::Map` / `KeyFrame` / `MapPoint` **没有任何锁**，
 * 因此这个类绝不共享它们。分工是：
 * 1. 主线程调用 `mapping::captureLocalBaSnapshot()` 把窗口冻结成纯数据；
 * 2. 后台线程只读这份快照、只调优化器，产出 `OptimizationResult`；
 * 3. 主线程调用 `applyReady()`，由 `mapping::applyLocalBaSolution()` 逐项校验后写回地图。
 *
 * 排队策略是「最新的赢」：同一时刻最多一个请求在算、一个在排队。排队中的旧请求被
 * 新请求覆盖时计入 `droppedWhileBusy`——旧快照已经指不回最新地图状态，算它没有意义。
 */
class AsyncLocalBa {
 public:
  /// @param optimizer 求解器；必须是线程安全的只读对象（不持有可变状态）。
  explicit AsyncLocalBa(std::shared_ptr<const optimization::Optimizer> optimizer);
  ~AsyncLocalBa();

  AsyncLocalBa(const AsyncLocalBa&) = delete;
  AsyncLocalBa& operator=(const AsyncLocalBa&) = delete;
  AsyncLocalBa(AsyncLocalBa&&) = delete;
  AsyncLocalBa& operator=(AsyncLocalBa&&) = delete;

  /// @brief 启动后台线程。
  /// @return 成功启动返回 true；已启动或线程创建失败返回 false。
  bool start();

  /// @brief 停止后台线程：等在算的那一份结束，未写回的结果直接丢弃。
  void stop();

  /// @brief 后台是否有活儿（正在算或排着队）。已算完待写回的结果不算。
  [[nodiscard]] bool busy() const;

  /**
   * @brief 提交一份快照（按值移动进去）。
   * @param snapshot `captureLocalBaSnapshot()` 的产物。
   * @param keyFrameId 触发这次优化的关键帧，只用于日志。
   * @return 入队成功返回 true；后台已停止返回 false。
   */
  bool submit(LocalBaSnapshot&& snapshot, std::uint64_t keyFrameId);

  /**
   * @brief 主线程调用：把已完成的结果写回地图。
   *
   * 必须在主线程、且在地图结构可能被改动之前调用（例如局部建图入口）。
   * @return 本次写回的统计；没有待写回的解时返回 `accepted == false` 的空报告。
   */
  LocalBaApplyReport applyReady();

  /// @brief 累计统计（线程安全，返回副本）。
  [[nodiscard]] AsyncLocalBaStats stats() const;

 private:
  struct Request {
    LocalBaSnapshot snapshot;
    std::uint64_t keyFrameId = 0;
  };
  struct Completed {
    LocalBaSnapshot snapshot;
    optimization::BaOutcome outcome;
    std::uint64_t keyFrameId = 0;
  };

  void runLoop();
  /// 结算一份结果：写回成功/失败都算「已消费」。
  LocalBaApplyReport consume(Completed&& completed);

  std::shared_ptr<const optimization::Optimizer> mOptimizer;

  mutable std::mutex mMutex;
  std::condition_variable mWorkAvailable;
  std::deque<Request> mPending;
  std::optional<Completed> mReady;
  bool mStop = false;
  bool mRunning = false;

  std::thread mWorker;
  std::atomic<std::size_t> mInFlight{0};
  mutable std::mutex mStatsMutex;
  AsyncLocalBaStats mStats;
};

}  // namespace sfc_slam::mapping
