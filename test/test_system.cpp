/**
 * @file test_system.cpp
 * @brief P8.1 集成测试（全链路）：`System` 把 FrameSource → 跟踪 → 局部建图串起来。
 *
 * 本文件只放 `SystemPipeline.*`：跑完整条合成序列，断言「初始化 → 每帧都跟住 →
 * 插帧 → 地图点增长 → 位姿收敛」这条主干的形状。轨迹文件与接线替换性分别见
 * `test_system_trajectory.cpp` 与 `test_system_wiring.cpp`。
 *
 * 拆成三个文件的理由：一个文件里同时讲「建图跑通没有」「文件格式对不对」
 * 「依赖能不能换」，改其中一件事时要读三段无关的用例才能确认自己没漏。
 *
 * 合成帧源与假提取器在 `system_fixture.h` / `system_pipeline_fixture.h`。
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <vector>

#include "system/system.h"
#include "system/trajectory_sink.h"
#include "system_pipeline_fixture.h"

namespace sfc_slam {
namespace {

using system::FrameReport;
using system::FrameStatus;
using system::System;
using test::kFrameCount;
using test::kInitialPointCount;
using test::pipelineSettings;
using test::PipelineRig;
using test::runPipeline;

TEST(SystemPipeline, FirstFrameInitializesMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  const FrameReport report = slam.trackRgbd(rig.frames.front());

  EXPECT_EQ(report.status, FrameStatus::kInitialized) << report.message;
  EXPECT_TRUE(slam.initialized());
  EXPECT_EQ(slam.framesProcessed(), 1U);
  EXPECT_EQ(slam.framesTracked(), 1U);
  EXPECT_EQ(slam.framesFailed(), 0U);
  EXPECT_GT(slam.mapPointCount(), 0U);
  EXPECT_EQ(slam.keyFrameCount(), 1U);
}

TEST(SystemPipeline, TracksEveryFrameWithoutLoss) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  const std::vector<FrameReport> reports = runPipeline(slam, rig.frames);

  for (std::size_t index = 0; index < reports.size(); ++index) {
    ASSERT_NE(reports[index].status, FrameStatus::kTrackFailed)
        << "第 " << index << " 帧跟踪失败：" << reports[index].message;
    ASSERT_NE(reports[index].status, FrameStatus::kLost)
        << "第 " << index << " 帧丢失：" << reports[index].message;
    ASSERT_NE(reports[index].status, FrameStatus::kInitializationFailed)
        << "第 " << index << " 帧初始化失败：" << reports[index].message;
  }
  EXPECT_FALSE(slam.lost());
  EXPECT_EQ(slam.framesFailed(), 0U);
  EXPECT_EQ(slam.framesProcessed(), kFrameCount);
}

TEST(SystemPipeline, TrajectoryCoversEveryProcessedFrame) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  const std::vector<system::TrajectoryEntry>& trajectory = slam.trajectory();

  ASSERT_EQ(trajectory.size(), kFrameCount);
  // 时间戳必须与输入同序：轨迹与真值序列是按时间戳对齐的，乱序就等于换了一条轨迹。
  for (std::size_t index = 0; index < trajectory.size(); ++index) {
    EXPECT_DOUBLE_EQ(trajectory[index].timestamp, rig.frames[index].timestamp);
  }
}

TEST(SystemPipeline, InsertedKeyFramesEnterTheMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  const std::vector<FrameReport> reports = runPipeline(slam, rig.frames);

  const std::size_t inserted = static_cast<std::size_t>(std::count_if(
      reports.begin(), reports.end(), [](const FrameReport& report) {
        return report.status == FrameStatus::kKeyFrameInserted;
      }));

  EXPECT_GT(inserted, 0U) << "整条序列一次关键帧都没插入，局部建图等于没跑";
  EXPECT_EQ(slam.keyFrameCount(), 1U + inserted);
  EXPECT_GE(slam.mapPointCount(), kInitialPointCount);
}

TEST(SystemPipeline, TriangulationAddsPointsBeyondTheInitialMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  // 首帧初始化只能建出「首帧深度图里有值」的那批点（initialPointCount）；
  // 其余点必须靠后续关键帧的三角化补上。如果地图点数一直卡在初值上，
  // 说明融合与三角化在真实编排里根本没跑通——这是 P8.1 最容易静默坏掉的一环。
  EXPECT_GT(slam.mapPointCount(), kInitialPointCount);
}

TEST(SystemPipeline, RecoversPoseAlongTheSequence) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  const std::vector<system::TrajectoryEntry>& trajectory = slam.trajectory();
  ASSERT_EQ(trajectory.size(), kFrameCount);
  // 首帧即世界原点，这正是 `Initializer` 的约定；后面各帧沿 +x 前进。
  EXPECT_LT(test::translationError(rig.sequence.poses.front(), trajectory.front().pose), 1e-9);
  const double lastError =
      test::translationError(rig.sequence.poses.back(), trajectory.back().pose);
  // 阈值 5 厘米：每帧实际位移 0.05 米，取「不到一帧的量」作为「跟住了」的判据。
  // 定得更严没有意义——这里测的是接线，不是精度上限。
  EXPECT_LT(lastError, 0.05) << "末帧平移误差 " << lastError << " 米";
}

}  // namespace
}  // namespace sfc_slam
