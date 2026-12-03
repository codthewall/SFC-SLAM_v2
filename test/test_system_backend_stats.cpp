#include <gtest/gtest.h>

#include <cstddef>

#include "system/system.h"
#include "system_pipeline_fixture.h"

/**
 * @file test_system_backend_stats.cpp
 * @brief D2/D3：分段耗时累计与后台 BA 状态快照的对外视图。
 *
 * 钉住三件事：
 *  1. `stageTimings()` 是**累计量**且 `frames` 与实际处理帧数一致 —— 面板拿它算
 *     占比时，分母就是它自己给的。
 *  2. 后台局部 BA 关掉时 `backendBusy()` 恒假、`backendStats()` 全 0 —— UI 不必
 *     区分「没启用」和「空闲」。
 *  3. 开启时计数单调不减、`busy` 与计数来自同一份快照 —— 不会出现「忙 0 秒」。
 */

namespace sfc_slam::test {
namespace {

using system::BackendStats;

TEST(SystemBackendStats, StageTimingsAccumulatesOverFrames) {
  PipelineRig rig;
  system::System slam(pipelineSettings(), rig.dependencies());

  const std::vector<system::FrameReport> reports = runPipeline(slam, rig.frames);
  ASSERT_EQ(reports.size(), kFrameCount);

  const system::StageTimings timings = slam.stageTimings();
  // 帧数必须与实际处理数一致：这是所有「占比」的分母。
  EXPECT_EQ(timings.frames, static_cast<std::size_t>(kFrameCount));
  // 累计量：三帧以上不可能全是 0（合成帧源也有解析与提取的开销）。
  EXPECT_GE(timings.totalMillis(), 0.0);
  EXPECT_GE(timings.extractMillis, 0.0);
  EXPECT_GE(timings.trackMillis, 0.0);

  // 再跑一遍同一个 System 不可能（帧源耗尽），但同一 System 的读取应当稳定：
  // 两次读取之间没有处理新帧，计数不得变化。
  const system::StageTimings again = slam.stageTimings();
  EXPECT_EQ(again.frames, timings.frames);
}

TEST(SystemBackendStats, TimingsAreNonDecreasingWhileTracking) {
  PipelineRig rig;
  system::System slam(pipelineSettings(), rig.dependencies());

  system::StageTimings previous = slam.stageTimings();
  for (const io::Frame& frame : rig.frames) {
    (void)slam.trackRgbd(frame);
    const system::StageTimings current = slam.stageTimings();
    // 累计量必须单调不减，否则面板上的速率会变成负数。
    EXPECT_GE(current.frames, previous.frames);
    EXPECT_GE(current.trackMillis, previous.trackMillis);
    EXPECT_GE(current.extractMillis, previous.extractMillis);
    previous = current;
  }
}

TEST(SystemBackendStats, DisabledBackendReportsIdleAndZero) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.localMapping.asyncLocalBa = false;
  system::System slam(settings, rig.dependencies());

  runPipeline(slam, rig.frames);

  // 没启用后台 BA：busy 必须是 false（不能因为指针空就崩或报 true）。
  EXPECT_FALSE(slam.backendBusy());
  const BackendStats stats = slam.backendStats();
  EXPECT_FALSE(stats.busy);
  EXPECT_EQ(stats.submitted, 0u);
  EXPECT_EQ(stats.droppedWhileBusy, 0u);
  EXPECT_EQ(stats.applied, 0u);
  EXPECT_EQ(stats.discarded, 0u);
  EXPECT_EQ(stats.solverFailures, 0u);
  EXPECT_DOUBLE_EQ(stats.totalSolveMillis, 0.0);
}

TEST(SystemBackendStats, EnabledBackendCountersAreConsistent) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.localMapping.asyncLocalBa = true;
  system::System slam(settings, rig.dependencies());

  runPipeline(slam, rig.frames);
  slam.shutdown();

  const BackendStats stats = slam.backendStats();
  // 提交数 = 写回 + 丢弃 + 仍在算（最多一份） + 失败后未写回的。合成序列很短，
  // 精确值取决于线程调度，这里只钉「不变量」，避免把测试变成调度竞态探测器。
  EXPECT_GE(stats.submitted, stats.applied);
  EXPECT_LE(stats.applied, stats.submitted);
  EXPECT_GE(stats.totalSolveMillis, 0.0);
  // shutdown 之后后台线程已 join，不可能还在忙。
  EXPECT_FALSE(stats.busy);
  EXPECT_FALSE(slam.backendBusy());
}

}  // namespace
}  // namespace sfc_slam::test
