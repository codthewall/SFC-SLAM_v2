#include "mapping/async_local_ba.h"

#include <chrono>
#include <utility>

#include <spdlog/spdlog.h>

namespace sfc_slam::mapping {

namespace {
/// 排队上限：一个在算 + 两个在排。再多就只是在给过期快照排队了。
constexpr std::size_t kMaxPendingRequests = 2;
}  // namespace

AsyncLocalBa::AsyncLocalBa(std::shared_ptr<const optimization::Optimizer> optimizer)
    : mOptimizer(std::move(optimizer)) {}

AsyncLocalBa::~AsyncLocalBa() { stop(); }

bool AsyncLocalBa::start() {
  std::lock_guard<std::mutex> lock(mMutex);
  if (mRunning) {
    return false;
  }
  if (mOptimizer == nullptr) {
    spdlog::error("AsyncLocalBA: 没有求解器，后台线程不启动");
    return false;
  }
  mStop = false;
  mRunning = true;
  mWorker = std::thread(&AsyncLocalBa::runLoop, this);
  return true;
}

void AsyncLocalBa::stop() {
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mRunning) {
      return;
    }
    mStop = true;
    // 排队中的请求作废：它指的那批地图状态随时会变。
    if (!mPending.empty()) {
      mPending.clear();
      std::lock_guard<std::mutex> statsLock(mStatsMutex);
      ++mStats.discarded;
    }
  }
  mWorkAvailable.notify_all();
  if (mWorker.joinable()) {
    mWorker.join();
  }
  {
    std::lock_guard<std::mutex> lock(mMutex);
    mRunning = false;
    if (mReady.has_value()) {
      mReady.reset();
      std::lock_guard<std::mutex> statsLock(mStatsMutex);
      ++mStats.discarded;
    }
  }
}

bool AsyncLocalBa::busy() const {
  std::lock_guard<std::mutex> lock(mMutex);
  return !mPending.empty() || mInFlight.load() > 0;
}

bool AsyncLocalBa::submit(LocalBaSnapshot&& snapshot, std::uint64_t keyFrameId) {
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mRunning || mStop) {
      return false;
    }
    if (mPending.size() >= kMaxPendingRequests) {
      // 队列满了：丢掉最旧的那份，它离当前地图状态最远。
      mPending.pop_front();
      std::lock_guard<std::mutex> statsLock(mStatsMutex);
      ++mStats.droppedWhileBusy;
    }
    mPending.push_back(Request{std::move(snapshot), keyFrameId});
    std::lock_guard<std::mutex> statsLock(mStatsMutex);
    ++mStats.submitted;
  }
  mWorkAvailable.notify_one();
  return true;
}

LocalBaApplyReport AsyncLocalBa::applyReady() {
  std::optional<Completed> completed;
  {
    std::lock_guard<std::mutex> lock(mMutex);
    if (!mReady.has_value()) {
      return {};
    }
    completed.emplace(std::move(*mReady));
    mReady.reset();
  }
  return consume(std::move(*completed));
}

AsyncLocalBaStats AsyncLocalBa::stats() const {
  std::lock_guard<std::mutex> lock(mStatsMutex);
  return mStats;
}

void AsyncLocalBa::runLoop() {
  for (;;) {
    std::optional<Request> request;
    {
      std::unique_lock<std::mutex> lock(mMutex);
      mWorkAvailable.wait(lock, [this] { return mStop || !mPending.empty(); });
      if (mStop) {
        return;
      }
      request.emplace(std::move(mPending.front()));
      mPending.pop_front();
    }

    mInFlight.store(1);

    const LocalBaSnapshot& snapshot = request->snapshot;
    const auto started = std::chrono::steady_clock::now();
    optimization::BaOutcome outcome = mOptimizer->localBundleAdjustment(
        *snapshot.camera, snapshot.frames, snapshot.points, snapshot.observations,
        snapshot.gravity.has_value() ? &*snapshot.gravity : nullptr);
    const double elapsedMillis =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count();

    mInFlight.store(0);

    {
      std::lock_guard<std::mutex> statsLock(mStatsMutex);
      mStats.totalSolveMillis += elapsedMillis;
      if (std::holds_alternative<optimization::OptimizationError>(outcome)) {
        ++mStats.solverFailures;
      }
    }

    {
      std::lock_guard<std::mutex> lock(mMutex);
      if (mStop) {
        return;
      }
      if (mReady.has_value()) {
        // 上一份没来得及写回就被新的顶掉：旧解基于更早的地图状态，丢掉。
        mReady.reset();
        std::lock_guard<std::mutex> statsLock(mStatsMutex);
        ++mStats.discarded;
      }
      mReady.emplace(Completed{std::move(request->snapshot), std::move(outcome),
                               request->keyFrameId});
    }
  }
}

LocalBaApplyReport AsyncLocalBa::consume(Completed&& completed) {
  if (const auto* error = std::get_if<optimization::OptimizationError>(&completed.outcome)) {
    spdlog::warn("AsyncLocalBA: 关键帧 {} 的后台局部优化失败：{}", completed.keyFrameId,
                 error->describe());
    return LocalBaApplyReport{false, error->describe(), {}, 0, 0, 0, 0};
  }
  LocalBaApplyReport report = applyLocalBaSolution(
      completed.snapshot, std::get<optimization::OptimizationResult>(completed.outcome),
      completed.keyFrameId);
  {
    std::lock_guard<std::mutex> statsLock(mStatsMutex);
    if (report.accepted) {
      ++mStats.applied;
    } else {
      ++mStats.discarded;
    }
  }
  return report;
}

}  // namespace sfc_slam::mapping
