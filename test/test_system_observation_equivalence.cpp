/**
 * @file test_system_observation_equivalence.cpp
 * @brief 观察层不得改变引擎结论：接线等价性。
 *
 * ## 为什么要单独一个文件
 * `test_system_observation.cpp` 钉的是「装配出来的观测对不对」（纯函数级）；
 * 这里钉的是「接上观察者之后，引擎跑出来的东西一模一样吗」——需要真跑一条
 * 合成序列、要 `System`、要 fixture，属于另一个失败维度。混在一起时，一次
 * 装配字段改名会让两类断言一起红，看不出到底坏了哪一层。
 *
 * ## 为什么不是「633 帧轨迹逐字节比对」
 * 那条比对要跑十几分钟，且只能在改完代码之后被动发现「数字变了」，说不出
 * 是哪一步改的。这里的等价性来自构造：观察层只读引擎状态、只往
 * `FrameObservation` 里写，两条序列（接/不接观察者）的报告与轨迹必须逐位相同。
 * 真正的 633 帧比对留到 T5/T8——那时轨迹由 viewer 驱动，比的是
 * 「viewer 路径 == sfc_slam_run 路径」，而不是「观测层有没有副作用」。
 *
 * 合成序列的随机源是固定种子（`system_fixture.h:249` 的 `DeterministicRandom`），
 * 因此两套 `PipelineRig` 拿到的帧、特征、描述子完全相同，可以直接比。
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <vector>

#include "system/system.h"
#include "system/system_observation.h"
#include "system_pipeline_fixture.h"

namespace sfc_slam {
namespace {

using system::FeatureObservation;
using system::FrameObservation;
using system::FrameReport;
using system::System;
using system::SystemObserver;

/// 只记数、不改任何东西的观察者：证明「回调存在」本身不扰动引擎。
///
/// 刻意不做任何节流或过滤——节流属于 viewer 侧的快照槽，放进这里就测不出
/// 「回调被调用」与「引擎状态」之间的独立性了。
class CountingObserver final : public SystemObserver {
 public:
  void onFrame(const FrameObservation& observation) override {
    received.push_back(observation);
  }

  std::vector<FrameObservation> received;
};

/// 跑一条序列，返回每帧的报告。与 `test::runPipeline` 等价，但保留 `rig` 的所有权，
/// 因为「不接观察者」的那一趟需要在同一作用域里比对轨迹。
std::vector<FrameReport> drivePipeline(System& slam, const test::PipelineRig& rig) {
  return test::runPipeline(slam, rig.frames);
}

TEST(SystemObservationEquivalence, ObserverCallbacksLeaveEngineStateUntouched) {
  test::PipelineRig plainRig;
  System plain{test::pipelineSettings(), plainRig.dependencies()};
  const std::vector<FrameReport> plainReports = drivePipeline(plain, plainRig);

  test::PipelineRig observedRig;
  System observed{test::pipelineSettings(), observedRig.dependencies()};
  CountingObserver observer;
  observed.setObserver(&observer);
  const std::vector<FrameReport> observedReports = drivePipeline(observed, observedRig);
  // 观察者活在栈上：System 析构前必须摘掉，这是接口注释规定的生命周期。
  observed.setObserver(nullptr);

  ASSERT_EQ(observer.received.size(), observedRig.frames.size());
  ASSERT_EQ(plainReports.size(), observedReports.size());
  for (std::size_t index = 0; index < plainReports.size(); ++index) {
    EXPECT_EQ(plainReports[index].status, observedReports[index].status)
        << "第 " << index << " 帧走向变了";
    EXPECT_EQ(plainReports[index].inlierCount, observedReports[index].inlierCount)
        << "第 " << index << " 帧内点数变了";
    EXPECT_EQ(plainReports[index].message, observedReports[index].message)
        << "第 " << index << " 帧说明变了";
  }

  const std::vector<system::TrajectoryEntry>& plainTrajectory = plain.trajectory();
  const std::vector<system::TrajectoryEntry>& observedTrajectory = observed.trajectory();
  ASSERT_EQ(plainTrajectory.size(), observedTrajectory.size());
  for (std::size_t index = 0; index < plainTrajectory.size(); ++index) {
    EXPECT_EQ(plainTrajectory[index].timestamp, observedTrajectory[index].timestamp);
    EXPECT_TRUE(plainTrajectory[index].pose.cwiseEqual(observedTrajectory[index].pose).all())
        << "第 " << index << " 条轨迹的位姿在接上观察者之后变了";
  }
  EXPECT_EQ(plain.keyFrameCount(), observed.keyFrameCount());
  EXPECT_EQ(plain.mapPointCount(), observed.mapPointCount());
}

TEST(SystemObservationEquivalence, ObservationAgreesWithFrameReport) {
  test::PipelineRig rig;
  System slam{test::pipelineSettings(), rig.dependencies()};
  CountingObserver observer;
  slam.setObserver(&observer);
  const std::vector<FrameReport> reports = drivePipeline(slam, rig);
  slam.setObserver(nullptr);

  ASSERT_EQ(observer.received.size(), reports.size());
  for (std::size_t index = 0; index < reports.size(); ++index) {
    const FrameObservation& observation = observer.received[index];
    const io::Frame& frame = rig.frames[index];

    EXPECT_EQ(observation.frameIndex, index);
    EXPECT_EQ(observation.timestamp, frame.timestamp);
    EXPECT_EQ(observation.status, reports[index].status);
    EXPECT_EQ(observation.inlierCount, reports[index].inlierCount);
    EXPECT_EQ(observation.message, reports[index].message);
    EXPECT_EQ(observation.imageWidth, frame.color.cols);
    EXPECT_EQ(observation.imageHeight, frame.color.rows);
    // 「长度等于 detectedFeatures」是 viewer 按下标直接取用的前提。
    EXPECT_EQ(observation.features.size(), observation.detectedFeatures);

    // 逐条标记与汇总数必须同源：数出来的内点数要正好等于报告里的 inlierCount。
    // 这一条等价于「mask 与 countInliers 走的是同一个判定」，也是匹配线可信的基础。
    const std::size_t marked = static_cast<std::size_t>(
        std::count_if(observation.features.begin(), observation.features.end(),
                      [](const FeatureObservation& feature) { return feature.isInlier; }));
    EXPECT_EQ(marked, observation.inlierCount) << "第 " << index << " 帧";
  }

  // 地图规模单调不减：监控面板用它画「已建图点数」，任何回跳都是水位线或装配写错了。
  for (std::size_t index = 1; index < observer.received.size(); ++index) {
    EXPECT_GE(observer.received[index].mapKeyFramesTotal,
              observer.received[index - 1].mapKeyFramesTotal);
    EXPECT_GE(observer.received[index].mapPointsTotal, observer.received[index - 1].mapPointsTotal);
  }
}

}  // namespace
}  // namespace sfc_slam
