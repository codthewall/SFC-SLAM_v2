/**
 * @file test_system_module_configs.cpp
 * @brief 配置投影的回归测试：剔除门槛与 BA 门槛必须分开取。
 *
 * 单独一份的理由：这里测的是「一个数值喂给谁」这件事本身，不跑建图也不看轨迹。
 * 曾经的缺陷正是这一层把「最小观测数」同时喂给 BA 和剔除，RGB-D 深度初始化点只挂
 * 一个观测，于是第一次局部建图就把它们全判成弱点点摘掉，地图越建越小直到跟踪丢失。
 */

#include <cstddef>
#include <vector>

#include <gtest/gtest.h>

#include "io/settings.h"
#include "local_culling_fixture.h"
#include "map/map.h"
#include "mapping/local_culling.h"
#include "system/module_configs.h"
#include "system_pipeline_fixture.h"

namespace sfc_slam {
namespace {

using mapping::cullMapPoints;
using system::makeModuleConfigs;
using system::ModuleConfigs;
using test::buildCullingMap;
using test::CullingHandles;
using test::cullingSummaryOf;
using test::liveObserverCount;
using test::makeTimelineRig;
using test::pipelineSettings;
using test::TimelineRig;

/// 取一份按指定最小观测数配置的投影结果。
ModuleConfigs configsWithMinObservations(int minObservations) {
  io::Settings settings = pipelineSettings();
  settings.localMapping.minObservations = minObservations;
  return makeModuleConfigs(settings);
}

/// 造一张「每个点只被首帧观测」的图：这正是 RGB-D 深度初始化的形态。
CullingHandles buildSingleViewMap(map::Map& map, const TimelineRig& rig) {
  std::vector<std::vector<std::size_t>> plan(rig.truthPoses.size());
  for (std::size_t index = 0; index < rig.points.size(); ++index) {
    plan.front().push_back(index);
  }
  return buildCullingMap(map, rig, plan);
}

TEST(SystemModuleConfigs, DepthOutlierGateReachesEveryOptimizer) {
  // 硬门走的是 Optimization 段，但真正消费它的是优化器：位姿图与全局 BA 共用
  // makeOptimizerConfig，漏映射会让 YAML 里的调参静默失效（"怎么调都不动"）。
  io::Settings settings = pipelineSettings();
  settings.optimization.depthOutlierMeters = 0.0;
  const ModuleConfigs disabled = makeModuleConfigs(settings);
  EXPECT_DOUBLE_EQ(disabled.poseGraph.depthOutlierMeters, 0.0);
  EXPECT_DOUBLE_EQ(disabled.globalBa.solver.depthOutlierMeters, 0.0);

  settings.optimization.depthOutlierMeters = 0.45;
  const ModuleConfigs enabled = makeModuleConfigs(settings);
  EXPECT_DOUBLE_EQ(enabled.poseGraph.depthOutlierMeters, 0.45);
  EXPECT_DOUBLE_EQ(enabled.globalBa.solver.depthOutlierMeters, 0.45);
}

TEST(SystemModuleConfigs, GravityRefineGateReachesGlobalBa) {
  // 精修门与 σ 是一对：σ 收紧只有在偏斜帧被剔出观测集之后才为正收益，漏映射
  // 会让「配置里写了 1°」实际仍按 2° 加 32 帧偏斜法向跑。
  io::Settings settings = pipelineSettings();
  settings.optimization.gravitySigmaDegrees = 1.0;
  settings.optimization.gravityRefineDegrees = 3.5;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_DOUBLE_EQ(configs.globalBa.gravitySigmaDegrees, 1.0);
  EXPECT_DOUBLE_EQ(configs.globalBa.gravityRefineDegrees, 3.5);
}

/// 抽帧步长同时决定局部窗口与全局 BA 的样本数，两处必须同源，否则「配置写了 1」
/// 只在一处生效、另一处仍在隔帧抽样。
/// 窗口大小同时决定局部 BA、局部建图、局部融合三处的邻域，三处必须同源：
/// 只有 BA 变大而建图不变，窗口里就会出现「没人给它建点」的关键帧。
TEST(SystemModuleConfigs, CovisibleWindowSizeReachesAllThreeStages) {
  io::Settings settings = pipelineSettings();
  settings.localMapping.maxCovisibleKeyFrames = 20;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_EQ(configs.localBa.maxCovisibleKeyFrames, 20U);
  EXPECT_EQ(configs.localMapper.maxCovisibleKeyFrames, 20U);
  EXPECT_EQ(configs.localFuse.maxCovisibleKeyFrames, 20U);
}

TEST(SystemModuleConfigs, GravityFrameStrideReachesBothStages) {
  io::Settings settings = pipelineSettings();
  settings.optimization.gravityFrameStride = 1;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_EQ(configs.localBa.gravityFrameStride, 1U);
  EXPECT_EQ(configs.globalBa.gravityFrameStride, 1U);
}

TEST(SystemModuleConfigs, LocalBaGravitySwitchesReachLocalBa) {  // 局部 BA 的两个 gauge 开关只在 fr2 上为正收益（0.0850 → 0.0803），fr1 上钉最老帧
  // 是纯负（0.0617 → 0.0903）。漏映射会让「配置里写了」变成静默默认值。
  io::Settings settings = pipelineSettings();
  settings.optimization.localBaGravityPriorEnabled = true;
  settings.optimization.localBaPinOldestKeyFrame = true;
  settings.optimization.gravitySigmaDegrees = 1.0;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_TRUE(configs.localBa.gravityPriorEnabled);
  EXPECT_TRUE(configs.localBa.pinOldestKeyFrame);
  EXPECT_DOUBLE_EQ(configs.localBa.gravitySigmaDegrees, 1.0) << "σ 与全局 BA 共用同一组字段";
}

TEST(SystemModuleConfigs, LocalBaGravityContextFramesReachLocalBa) {  // 借历史帧投票是「覆盖率」旋钮：
  // 局部窗口只有 3–9 个平面样本，不足以在桌面与墙面之间分出胜负。漏映射会让配置静默失效。
  io::Settings settings = pipelineSettings();
  settings.optimization.localBaGravityContextKeyFrames = 40;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_EQ(configs.localBa.gravityContextKeyFrames, 40u);
}

TEST(SystemModuleConfigs, PipelineSwitchesReachConfigs) {  // 消融开关漏映射会让「分层误差账本」
  // 静默变成空操作——跑完两档却量不出任何差别，最容易被误读成「该层没有贡献」。
  io::Settings settings = pipelineSettings();
  EXPECT_TRUE(makeModuleConfigs(settings).localBaEnabled);
  EXPECT_TRUE(makeModuleConfigs(settings).globalBaEnabled);

  settings.optimization.localBaEnabled = false;
  settings.optimization.globalBaEnabled = false;
  const ModuleConfigs configs = makeModuleConfigs(settings);
  EXPECT_FALSE(configs.localBaEnabled);
  EXPECT_FALSE(configs.globalBaEnabled);
}

TEST(SystemModuleConfigs, CullingAllowsSingleObservationPoints) {
  const ModuleConfigs configs = configsWithMinObservations(1);
  EXPECT_EQ(configs.culling.minObservationsPerPoint, 1u) << "RGB-D 深度点只挂一个观测也是合法点";
  EXPECT_EQ(configs.localBa.minObservationsPerPoint, 2u) << "BA 仍然只优化有足够约束力的点";
}

TEST(SystemModuleConfigs, CullingHonoursRaisedSetting) {
  const ModuleConfigs configs = configsWithMinObservations(3);
  EXPECT_EQ(configs.culling.minObservationsPerPoint, 3u);
  EXPECT_EQ(configs.localBa.minObservationsPerPoint, 3u);
  EXPECT_EQ(configs.culling.redundantObservationThreshold, 4u) << "冗余门槛必须严格大于合格门槛";
}

TEST(SystemModuleConfigs, DepthInitializedPointsSurviveCulling) {
  map::Map map;
  const TimelineRig rig = makeTimelineRig(3, 16);
  const CullingHandles handles = buildSingleViewMap(map, rig);
  ASSERT_GT(handles.points.size(), 0u);
  ASSERT_EQ(liveObserverCount(*handles.points.front()), 1u);

  const ModuleConfigs configs = configsWithMinObservations(1);
  const mapping::CullingOutcome outcome = cullMapPoints(map, configs.culling);
  const auto* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_TRUE(summary->removedMapPointIds.empty()) << "只有一个观测的深度点不该被摘";
  EXPECT_EQ(map.mapPoints().size(), handles.points.size());
}

TEST(SystemModuleConfigs, MonocularThresholdWouldDeleteDepthPoints) {
  map::Map map;
  const TimelineRig rig = makeTimelineRig(3, 16);
  const CullingHandles handles = buildSingleViewMap(map, rig);
  ASSERT_GT(handles.points.size(), 0u);
  // 必须在剔除之前读观测数：剔除会析构地图点，之后再用这些指针就是悬垂访问。
  const std::size_t observationsBefore = liveObserverCount(*handles.points.front());

  // 复现缺陷的形态：把 BA 的门槛套到剔除上，深度点会被整批摘掉。
  mapping::LocalCullingConfig monocular = configsWithMinObservations(1).culling;
  monocular.minObservationsPerPoint = 2;
  monocular.redundantObservationThreshold = 3;

  const mapping::CullingOutcome outcome = cullMapPoints(map, monocular);
  const auto* summary = cullingSummaryOf(outcome);
  ASSERT_NE(summary, nullptr);
  EXPECT_EQ(observationsBefore, 1u);
  EXPECT_EQ(summary->examinedMapPoints, handles.points.size());
  EXPECT_EQ(summary->removedMapPointIds.size(), handles.points.size());
}

}  // namespace
}  // namespace sfc_slam
