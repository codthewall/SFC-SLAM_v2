#include "mapping/async_local_ba.h"

#include <chrono>
#include <condition_variable>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "local_ba_fixture.h"

namespace sfc_slam {
namespace {

using mapping::AsyncLocalBa;
using mapping::AsyncLocalBaStats;
using mapping::LocalBaApplyReport;
using mapping::LocalBaConfig;
using mapping::LocalBaSnapshot;
using mapping::LocalBaSnapshotOutcome;
using optimization::BaOutcome;
using optimization::OptimizationError;
using optimization::OptimizationErrorCode;
using test::buildTimelineMap;
using test::makeTimelineRig;
using test::pointDriftFrom;
using test::pointPairs;
using test::TimelineHandles;
using test::TimelineRig;

constexpr std::size_t kFrameCount = 6;
constexpr std::size_t kPointCount = 40;
constexpr double kFrameStepMeters = 0.06;

/// 真的会求解、但可以卡在门口不放行的优化器：用来把「后台正在算」这一刻固定住。
class GatedOptimizer final : public optimization::Optimizer {
 public:
  [[nodiscard]] const optimization::OptimizerConfig& config() const override {
    return mInner.config();
  }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
    return mInner.refinePose(camera, initialPose, observations, prior);
  }

  [[nodiscard]] BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<optimization::BaFrame>& frames,
      const std::vector<optimization::BaPoint>& points,
      const std::vector<optimization::BaObservation>& observations,
      const optimization::GravityPrior* /*gravity*/) const override {
    {
      std::unique_lock<std::mutex> lock(mMutex);
      ++mStarted;
      mChanged.notify_all();
      mChanged.wait(lock, [this] { return mReleased; });
    }
    return mInner.localBundleAdjustment(camera, frames, points, observations);
  }

  /// 放行所有被卡住的求解；之后来的求解立刻通过。
  void release() {
    std::lock_guard<std::mutex> lock(mMutex);
    mReleased = true;
    mChanged.notify_all();
  }

  /// 等后台真的进到求解函数里。
  void waitUntilStarted() const {
    std::unique_lock<std::mutex> lock(mMutex);
    mChanged.wait(lock, [this] { return mStarted > 0; });
  }

  [[nodiscard]] std::size_t startedCount() const {
    std::lock_guard<std::mutex> lock(mMutex);
    return mStarted;
  }

 private:
  optimization::G2oOptimizer mInner;
  mutable std::mutex mMutex;
  mutable std::condition_variable mChanged;
  mutable std::size_t mStarted = 0;
  bool mReleased = false;
};

/// 每次都直接报错，用来验证失败会被计数而不是崩掉。
class FailingOptimizer final : public optimization::Optimizer {
 public:
  [[nodiscard]] const optimization::OptimizerConfig& config() const override {
    return mInner.config();
  }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
    return mInner.refinePose(camera, initialPose, observations, prior);
  }

  [[nodiscard]] BaOutcome localBundleAdjustment(
      const camera::Camera&, const std::vector<optimization::BaFrame>&,
      const std::vector<optimization::BaPoint>&,
      const std::vector<optimization::BaObservation>&,
      const optimization::GravityPrior*) const override {
    return optimization::OptimizationError{OptimizationErrorCode::kSolverFailure,
                                           "假优化器：故意失败"};
  }

 private:
  optimization::G2oOptimizer mInner;
};

struct AsyncHarness {
  TimelineRig rig = makeTimelineRig(kFrameCount, kPointCount, kFrameStepMeters);
  map::Map map;
  TimelineHandles handles;

  AsyncHarness() {
    handles = buildTimelineMap(map, rig);
    // 没有任何漂移时 BA 无事可做，「误差下降」这条断言也就没有意义。
    test::perturbTimeline(handles, 0.02, 0.02, 7, 0.03);
  }

  [[nodiscard]] map::KeyFrame& current() const { return *handles.frames.back(); }

  [[nodiscard]] LocalBaSnapshot capture() {
    LocalBaSnapshotOutcome outcome =
        mapping::captureLocalBaSnapshot(map, current(), LocalBaConfig{});
    EXPECT_TRUE(std::holds_alternative<LocalBaSnapshot>(outcome));
    return std::get<LocalBaSnapshot>(std::move(outcome));
  }

  [[nodiscard]] double pointDrift() const {
    return pointDriftFrom(pointPairs(handles.points, rig.points));
  }
};

/// 轮询等待后台把结果放进完成槽（不依赖内部实现，只看 busy()）。
bool waitUntilIdle(const AsyncLocalBa& worker, int budgetMillis = 5000) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budgetMillis);
  while (std::chrono::steady_clock::now() < deadline) {
    if (!worker.busy()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return false;
}

TEST(AsyncLocalBa, AppliesCompletedSolutionOnMainThread) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncHarness harness;
  const double before = harness.pointDrift();
  ASSERT_GT(before, 0.0);

  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));

  gated->waitUntilStarted();
  gated->release();
  ASSERT_TRUE(waitUntilIdle(worker));

  const LocalBaApplyReport report = worker.applyReady();
  EXPECT_TRUE(report.accepted) << report.message;
  EXPECT_GT(report.appliedFrames, 0U);
  EXPECT_GT(report.appliedPoints, 0U);
  EXPECT_LT(harness.pointDrift(), before);
  EXPECT_EQ(worker.stats().applied, 1U);
}

TEST(AsyncLocalBa, ApplyWithoutResultIsNoOp) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());

  const LocalBaApplyReport report = worker.applyReady();
  EXPECT_FALSE(report.accepted);
  EXPECT_EQ(report.appliedFrames, 0U);
  EXPECT_FALSE(worker.busy());
  EXPECT_EQ(worker.stats().submitted, 0U);
}

TEST(AsyncLocalBa, SubmitBeyondQueueCapacityDropsOldest) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncHarness harness;
  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());

  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));
  gated->waitUntilStarted();
  // 后台被卡在第一次求解上：队列容量 2，再提交三次必然丢掉最旧的一份。
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));
  EXPECT_EQ(worker.stats().droppedWhileBusy, 0U);
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));

  const AsyncLocalBaStats stats = worker.stats();
  EXPECT_EQ(stats.submitted, 4U);
  EXPECT_EQ(stats.droppedWhileBusy, 1U);
  EXPECT_EQ(gated->startedCount(), 1U);

  gated->release();
  ASSERT_TRUE(waitUntilIdle(worker));
  // 排队的两份都会被算掉；被丢掉的那份从没开始。
  EXPECT_EQ(gated->startedCount(), 3U);
}

TEST(AsyncLocalBa, SkipsPointsChangedUnderneathButAppliesTheRest) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncHarness harness;
  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));

  gated->waitUntilStarted();
  gated->release();
  ASSERT_TRUE(waitUntilIdle(worker));

  // 求解完成、还没写回的这段时间里有人动了这个点：写回必须跳过它，其余照常。
  map::MapPoint* moved = harness.handles.points.front();
  ASSERT_NE(moved, nullptr);
  const Eigen::Vector3d shifted = moved->position() + Eigen::Vector3d(0.0, 0.3, 0.0);
  moved->setPosition(shifted);

  const LocalBaApplyReport report = worker.applyReady();
  EXPECT_GE(report.stalePoints, 1U);
  EXPECT_GT(report.appliedPoints, 0U) << report.message;
  // 被改动的点保留外部写入的值，没有被这份稍早的解覆盖回去。
  EXPECT_NEAR(moved->position().y(), shifted.y(), 1e-9);
}

TEST(AsyncLocalBa, SolverFailureIsCountedAndSurfaced) {
  auto failing = std::make_shared<FailingOptimizer>();
  AsyncHarness harness;
  AsyncLocalBa worker(failing);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));
  ASSERT_TRUE(waitUntilIdle(worker));

  const double before = harness.pointDrift();
  const LocalBaApplyReport report = worker.applyReady();
  EXPECT_FALSE(report.accepted);
  EXPECT_NE(report.message.find("假优化器"), std::string::npos) << report.message;
  EXPECT_DOUBLE_EQ(harness.pointDrift(), before);
  const AsyncLocalBaStats stats = worker.stats();
  EXPECT_EQ(stats.solverFailures, 1U);
  EXPECT_EQ(stats.applied, 0U);
}

TEST(AsyncLocalBa, StopDiscardsPendingWork) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncHarness harness;
  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));
  gated->waitUntilStarted();
  // 再排一份，停线程时它应该直接作废。
  ASSERT_TRUE(worker.submit(harness.capture(), harness.current().id()));

  const double before = harness.pointDrift();
  gated->release();
  worker.stop();

  EXPECT_FALSE(worker.applyReady().accepted);
  EXPECT_DOUBLE_EQ(harness.pointDrift(), before);
  EXPECT_GE(worker.stats().discarded, 1U);
}

TEST(AsyncLocalBa, SubmitAfterStopIsRejected) {
  auto gated = std::make_shared<GatedOptimizer>();
  AsyncHarness harness;
  AsyncLocalBa worker(gated);
  ASSERT_TRUE(worker.start());
  worker.stop();

  EXPECT_FALSE(worker.submit(harness.capture(), harness.current().id()));
  EXPECT_EQ(worker.stats().submitted, 0U);
}

}  // namespace
}  // namespace sfc_slam
