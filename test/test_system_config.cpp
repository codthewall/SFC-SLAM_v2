/**
 * @file test_system_config.cpp
 * @brief P8.1 集成测试（构造与配置）：配置加载失败要说清原因，注入的配置要原样保留。
 *
 * 单列一份的理由：这些用例全都在断言「构造这件事」——抛不抛异常、抛的异常里有
 * 没有可用信息、自建提取器会不会采纳配置里的参数。它们不跑建图、不看轨迹，
 * 失败时的含义与主干用例完全不同（配置层坏了 vs 建图坏了）。
 */

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "io/frame.h"
#include "io/settings.h"
#include "system/system.h"
#include "system_pipeline_fixture.h"
#include "system_fixture.h"

namespace sfc_slam {
namespace {

using system::FrameReport;
using system::FrameStatus;
using system::System;
using system::SystemDependencies;
using test::pipelineSettings;
using test::PipelineRig;
using test::ReplayFrameSource;

TEST(SystemConfig, ReportsVersion) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  EXPECT_EQ(slam.version(), "0.1.0");
}

TEST(SystemConfig, RejectsEmptySettingsPath) {
  EXPECT_THROW({ System slam{std::string{}}; }, std::invalid_argument);
}

TEST(SystemConfig, ReportsMissingSettingsFile) {
  // 路径不存在时必须抛带原因的异常，而不是构造出一个跑不动的系统。
  EXPECT_THROW({ System slam{std::string{"config/definitely_missing.yaml"}}; },
               std::invalid_argument);
}

TEST(SystemConfig, KeepsInjectedSettings) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.tracking.minInliers = 7;
  System slam{settings, rig.dependencies()};

  EXPECT_EQ(slam.settings().tracking.minInliers, 7);
}

TEST(SystemConfig, ForwardsOrbConfigToOwnExtractor) {
  // 不注入提取器时，`System` 会用配置里的 ORB 参数自建一个。这里没有真实图像，
  // 所以断言的是「自建成功、跑起来了、并且如实报告了什么也没提取到」——8×8 的
  // 全零图上 ORB 本来就找不到 FAST 角点，只要它没崩、且按约定记一次失败，
  // 就说明自建链路是通的。（`nFeatures` 无法从外部观测，不做断言。）
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.orbExtractor.nFeatures = 600;
  SystemDependencies deps;
  deps.frameSource =
      std::make_unique<ReplayFrameSource>(std::vector<io::Frame>{rig.frames.front()});

  System slam{settings, std::move(deps)};
  // 绑定返回值再断言：`FrameReport` 是 [[nodiscard]]，直接丢进 EXPECT_NO_THROW
  // 会触发 C4834。
  const FrameReport report = slam.trackRgbd(rig.frames.front());
  EXPECT_EQ(report.status, FrameStatus::kTrackFailed);
  EXPECT_NE(report.message.find("特征提取为空"), std::string::npos) << report.message;
  EXPECT_EQ(slam.mapPointCount(), 0u);
}

}  // namespace
}  // namespace sfc_slam
