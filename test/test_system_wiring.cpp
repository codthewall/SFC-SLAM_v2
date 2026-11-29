/**
 * @file test_system_wiring.cpp
 * @brief P8.1/P8.2 集成测试（接线与替换性）：模块之间只通过抽象接口交互。
 *
 * 对应 P8.1 的验收标准「换掉 FakeExtractor / 注入帧源仍能跑」。这类用例关心的是
 * 「谁被调用了几次」「空帧/空特征/关闭后怎么记账」，与地图精度和文件格式都无关，
 * 因此单独成文件：它们全都不需要真实建图成功，跑起来比主干用例快得多，
 * 改动接线时也只跑这一份。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "io/frame.h"
#include "io/settings.h"
#include "system/system.h"
#include "system/trajectory_sink.h"
#include "system_fixture.h"
#include "system_pipeline_fixture.h"

namespace sfc_slam {
namespace {

using system::FrameReport;
using system::FrameStatus;
using system::System;
using system::SystemDependencies;
using test::EmptyExtractor;
using test::EmptyFrameSource;
using test::kFrameCount;
using test::makeSyntheticFrame;
using test::pipelineSettings;
using test::PipelineRig;
using test::ReplayFrameSource;
using test::runPipeline;

TEST(SystemWiring, RunsWithInjectedExtractorOnly) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  // 提取器被真正调用过，且调用次数等于处理帧数：说明编排层没有绕过抽象接口。
  EXPECT_EQ(rig.extractor->callCount(), kFrameCount);
  EXPECT_EQ(rig.extractor->name(), std::string{"sequence"});
}

TEST(SystemWiring, RunsWithInjectedFrameSource) {
  // 注入帧源时不该去碰配置里的数据集路径（这里是空串）。
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  std::size_t calls = 0;
  while (slam.trackNext()) {
    ++calls;
  }
  EXPECT_EQ(calls, kFrameCount);
  EXPECT_TRUE(slam.initialized());
}

TEST(SystemWiring, TrackNextStopsAtEndOfSource) {
  SystemDependencies deps;
  deps.frameSource = std::make_unique<EmptyFrameSource>();
  deps.extractor = std::make_shared<EmptyExtractor>();

  System slam{pipelineSettings(), std::move(deps)};

  EXPECT_FALSE(slam.trackNext());
  // 反复调用不该重新打开数据源、也不该崩。
  EXPECT_FALSE(slam.trackNext());
  EXPECT_EQ(slam.framesProcessed(), 0U);
}

TEST(SystemWiring, IgnoresFrameWithoutData) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  io::Frame empty;
  const FrameReport report = slam.trackRgbd(empty);

  EXPECT_EQ(report.status, FrameStatus::kIdle);
  EXPECT_EQ(slam.framesProcessed(), 0U) << "空帧不该计入处理帧数";
  EXPECT_EQ(rig.extractor->callCount(), 0U) << "空帧不该触发特征提取";
}

TEST(SystemWiring, CountsEmptyExtractionAsFailure) {
  SystemDependencies deps;
  deps.frameSource = std::make_unique<EmptyFrameSource>();
  deps.extractor = std::make_shared<EmptyExtractor>();

  System slam{pipelineSettings(), std::move(deps)};
  const FrameReport report = slam.trackRgbd(makeSyntheticFrame(0.0));

  EXPECT_EQ(report.status, FrameStatus::kTrackFailed);
  EXPECT_EQ(slam.framesProcessed(), 1U);
  EXPECT_EQ(slam.framesFailed(), 1U);
  EXPECT_FALSE(slam.initialized());
}

TEST(SystemWiring, AfterShutdownEverythingIsIgnored) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  slam.shutdown();

  const FrameReport report = slam.trackRgbd(rig.frames.front());

  EXPECT_EQ(report.status, FrameStatus::kIdle);
  EXPECT_FALSE(slam.trackNext());
  EXPECT_EQ(slam.framesProcessed(), 0U);
}

}  // namespace
}  // namespace sfc_slam
