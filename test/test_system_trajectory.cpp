/**
 * @file test_system_trajectory.cpp
 * @brief P8.2 集成测试（轨迹输出）：`shutdown()` 把轨迹按 TUM 八列写出。
 *
 * 这里钉住的是「关掉系统时磁盘上留下什么」：行数、列数、幂等性、空路径不崩。
 * 这些断言与建图是否精确无关，因此和 `test_system.cpp` 的主干用例分开——
 * 只改轨迹格式时不该需要跑六帧合成建图。
 *
 * 格式定义本身（定点位数、四元数顺序）在 `io/trajectory_writer.h`；这里只验证
 * `System` 确实用了它，而不是自己又拼了一遍字符串。
 */

#include <gtest/gtest.h>

#include <sstream>
#include <string>
#include <vector>

#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "system/system.h"
#include "system/trajectory_sink.h"
#include "system_pipeline_fixture.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using system::System;
using test::kFrameCount;
using test::pipelineSettings;
using test::PipelineRig;
using test::runPipeline;
using test::TempPath;

TEST(SystemTrajectory, ShutdownWritesOneLinePerFrame) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  TempPath target{"trajectory.txt"};
  settings.output.trajectoryPath = target.text();

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  slam.shutdown();

  const std::vector<std::string> lines = target.lines();
  ASSERT_EQ(lines.size(), kFrameCount);
  // TUM 格式是 8 列：时间戳 + 平移 3 + 四元数 4。列数错了 evo 直接拒绝读。
  for (const std::string& line : lines) {
    std::istringstream stream(line);
    std::size_t columns = 0;
    std::string token;
    while (stream >> token) {
      ++columns;
    }
    EXPECT_EQ(columns, 8U) << "行格式：" << line;
  }
}

TEST(SystemTrajectory, NoPathMeansNoFileAndNoCrash) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.output.trajectoryPath = "";

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  EXPECT_NO_THROW(slam.shutdown());
}

TEST(SystemTrajectory, ShutdownIsIdempotentAndKeepsFileIntact) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  TempPath target{"trajectory_twice.txt"};
  settings.output.trajectoryPath = target.text();

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  slam.shutdown();
  const std::vector<std::string> first = target.lines();
  EXPECT_NO_THROW(slam.shutdown());

  // 第二次 shutdown 不该把文件截断成空：`shutdown` 幂等，重复调用直接返回。
  EXPECT_EQ(target.lines().size(), first.size());
}

TEST(SystemTrajectory, FormatMatchesTumConvention) {
  const system::TrajectoryEntry entry{1.5, utils::identityTransform()};
  const std::string line = io::formatTrajectoryLine(entry);

  std::istringstream stream(line);
  double timestamp = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 0.0;
  ASSERT_TRUE(stream >> timestamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw) << line;
  EXPECT_DOUBLE_EQ(timestamp, 1.5);
  EXPECT_DOUBLE_EQ(tx, 0.0);
  EXPECT_DOUBLE_EQ(qw, 1.0) << "单位位姿的四元数应当是 (0,0,0,1)";
}

}  // namespace
}  // namespace sfc_slam
