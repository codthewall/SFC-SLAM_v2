#include "mapping/local_ba.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "local_ba_fixture.h"

namespace sfc_slam {
namespace {

using mapping::LocalBaConfig;
using mapping::LocalBaSummary;
using optimization::OptimizationError;
using optimization::OptimizationErrorCode;
using test::buildTimelineMap;
using test::localBaErrorOf;
using test::localBaSummaryOf;
using test::makeCamera;
using test::makeTimelineRig;
using test::pointDriftFrom;
using test::pointPairs;
using test::poseDriftFrom;
using test::RecordingOptimizer;
using test::ScriptedOptimizer;
using test::TimelineHandles;
using test::TimelineRig;

constexpr std::size_t kFrameCount = 5;
constexpr std::size_t kPointCount = 40;
constexpr double kFrameStepMeters = 0.06;
constexpr double kAlignmentTolerance = 1e-9;

/// 一条完整的时间线地图 + 建图句柄；Map 不可复制，所以只能就地持有。
struct LocalBaHarness {
  TimelineRig rig = makeTimelineRig(kFrameCount, kPointCount, kFrameStepMeters);
  map::Map map;
  TimelineHandles handles;

  LocalBaHarness() { handles = buildTimelineMap(map, rig); }

  /// 当前关键帧固定取最后一帧：扰动时它保持真值，正好当锚点。
  [[nodiscard]] map::KeyFrame& current() const { return *handles.frames.back(); }

  [[nodiscard]] double poseDriftTotal() const {
    double total = 0.0;
    // 最后一帧是锚点，不参与统计，否则「误差下降」会被不动的那一项稀释。
    for (std::size_t index = 0; index + 1 < handles.frames.size(); ++index) {
      total += poseDriftFrom(*handles.frames[index], rig.truthPoses[index]);
    }
    return total;
  }

  [[nodiscard]] double pointDrift() const {
    return pointDriftFrom(pointPairs(handles.points, rig.points));
  }
};

void expectError(const mapping::LocalBaOutcome& outcome, OptimizationErrorCode expected) {
  const OptimizationError* error = localBaErrorOf(outcome);
  ASSERT_NE(error, nullptr) << "期望失败，实际成功";
  EXPECT_EQ(error->code, expected) << error->describe();
  EXPECT_FALSE(error->describe().empty());
}

TEST(LocalBa, PerturbedWindowNeedsOptimization) {
  LocalBaHarness harness;
  ASSERT_GT(harness.handles.frames.size(), 3U);
  ASSERT_GT(harness.handles.points.size(), 20U);

  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  // 先确认扰动真的把误差推上去了，否则后面的「下降」毫无意义。
  EXPECT_GT(harness.poseDriftTotal(), 1e-3);
  EXPECT_GT(harness.pointDrift(), 1e-2);
}

TEST(LocalBa, ReducesPoseDrift) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  const double before = harness.poseDriftTotal();

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  ASSERT_NE(localBaSummaryOf(outcome), nullptr) << "局部优化失败";

  const double after = harness.poseDriftTotal();
  EXPECT_LT(after, before) << "优化后位姿总偏差没有下降：" << before << " -> " << after;
}

TEST(LocalBa, ReducesPointDrift) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  const double before = harness.pointDrift();

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  ASSERT_NE(localBaSummaryOf(outcome), nullptr) << "局部优化失败";

  const double after = harness.pointDrift();
  EXPECT_LT(after, before) << "优化后地图点均方根偏差没有下降：" << before << " -> " << after;
}

TEST(LocalBa, ReportsChi2Decrease) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  EXPECT_GT(summary->observationCount, 0U);
  EXPECT_LE(summary->finalChi2, summary->initialChi2 + 1e-6)
      << "终止卡方比初始还大：" << summary->initialChi2 << " -> " << summary->finalChi2;
}

TEST(LocalBa, CurrentKeyFrameIsPinnedAndNotMoved) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  const utils::Mat4 before = harness.current().pose();

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  ASSERT_FALSE(summary->window.empty());
  EXPECT_EQ(summary->window.front().keyFrame, &harness.current());
  EXPECT_TRUE(summary->window.front().fixed) << "当前关键帧必须被钉住，否则窗口没有锚点";
  EXPECT_LT((harness.current().pose() - before).cwiseAbs().maxCoeff(), kAlignmentTolerance);
}

TEST(LocalBa, FixedFramesKeepTheirPoses) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);

  std::vector<utils::Mat4> posesBefore;
  for (map::KeyFrame* frame : harness.handles.frames) {
    posesBefore.push_back(frame->pose());
  }

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";
  ASSERT_GT(summary->window.size(), 1U);

  std::size_t fixedCount = 0;
  for (const mapping::LocalBaFrame& entry : summary->window) {
    if (!entry.fixed) {
      continue;
    }
    ++fixedCount;
    const std::size_t index = static_cast<std::size_t>(entry.keyFrame->id() - 1);
    ASSERT_LT(index, posesBefore.size());
    EXPECT_LT((entry.keyFrame->pose() - posesBefore[index]).cwiseAbs().maxCoeff(), kAlignmentTolerance)
        << "固定帧 " << entry.keyFrame->id() << " 的位姿被改动了";
  }
  EXPECT_GT(fixedCount, 0U) << "窗口里没有任何固定帧，整窗会在零空间里漂";
}

TEST(LocalBa, MatchesDirectG2oCall) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);

  // 记录器把「交给求解器的原始输入」原样留下来，就是直调对拍的那份输入。
  RecordingOptimizer recorder;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), recorder);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";
  ASSERT_EQ(recorder.callCount(), 1U);

  optimization::G2oOptimizer direct;
  const optimization::BaOutcome reference = direct.localBundleAdjustment(
      harness.current().camera() == nullptr ? harness.rig.camera : *harness.current().camera(),
      recorder.capturedFrames(), recorder.capturedPoints(), recorder.capturedObservations());
  const optimization::OptimizationResult* expected =
      std::get_if<optimization::OptimizationResult>(&reference);
  ASSERT_NE(expected, nullptr) << "直调 g2o 失败";

  ASSERT_EQ(expected->poses.size(), summary->window.size());
  for (std::size_t index = 0; index < summary->window.size(); ++index) {
    const mapping::LocalBaFrame& entry = summary->window[index];
    double difference = 0.0;
    if (!entry.fixed) {
      difference = (entry.keyFrame->pose() - expected->poses[index]).cwiseAbs().maxCoeff();
    } else {
      difference = (entry.keyFrame->pose() - recorder.capturedFrames()[index].pose)
                       .cwiseAbs()
                       .maxCoeff();
    }
    EXPECT_LT(difference, kAlignmentTolerance)
        << "第 " << index << " 帧与直调结果不一致，差值 " << difference;
  }

  ASSERT_EQ(expected->points.size(), summary->windowPoints.size());
  for (std::size_t index = 0; index < summary->windowPoints.size(); ++index) {
    const Eigen::Vector3d difference =
        summary->windowPoints[index]->position() - expected->points[index];
    EXPECT_LT(difference.cwiseAbs().maxCoeff(), kAlignmentTolerance)
        << "第 " << index << " 个地图点与直调结果不一致";
  }
}

TEST(LocalBa, SkipsBadMapPoints) {
  LocalBaHarness harness;
  ASSERT_GT(harness.handles.points.size(), 2U);
  map::MapPoint* poisoned = harness.handles.points.front();
  poisoned->setBad();

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  for (const map::MapPoint* point : summary->windowPoints) {
    EXPECT_NE(point, poisoned) << "标坏的地图点不该再参与优化";
  }
}

TEST(LocalBa, SkipsBadCovisibleKeyFrames) {
  LocalBaHarness harness;
  ASSERT_GT(harness.handles.frames.size(), 3U);
  map::KeyFrame* poisoned = harness.handles.frames[1];
  poisoned->setBad();

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  for (const mapping::LocalBaFrame& entry : summary->window) {
    EXPECT_NE(entry.keyFrame, poisoned) << "标坏的关键帧不该再提供观测";
  }
}

TEST(LocalBa, WindowSizeFollowsConfig) {
  LocalBaHarness harness;
  LocalBaConfig config;
  config.maxCovisibleKeyFrames = 1;

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer, config);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  std::size_t freeFrames = 0;
  for (const mapping::LocalBaFrame& entry : summary->window) {
    freeFrames += entry.fixed ? 0 : 1;
  }
  EXPECT_LE(freeFrames, config.maxCovisibleKeyFrames + 1);
}

TEST(LocalBa, DropsUnderConstrainedPoints) {
  LocalBaHarness harness;
  LocalBaConfig config;
  // 阈值抬到窗口内不可能达到的次数：所有点都该被排除，随后因为没观测而报错。
  config.minObservationsPerPoint = kFrameCount + 10;

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(harness.map, harness.current(), optimizer, config);
  expectError(outcome, OptimizationErrorCode::kTooFewObservations);
}

TEST(LocalBa, ReportsTooFewObservationsWithoutNeighbours) {
  camera::PinholeRgbdCamera camera = makeCamera();
  map::Map map;
  features::Features features;
  map::KeyFrame* lonely = map.addKeyFrame(0.0, utils::identityTransform(), features, cv::Mat(), &camera);

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome = mapping::adjustLocalMap(map, *lonely, optimizer);
  expectError(outcome, OptimizationErrorCode::kTooFewObservations);
}

TEST(LocalBa, RejectsKeyFrameNotInMap) {
  LocalBaHarness harness;
  map::Map stranger;
  map::KeyFrame* outsider =
      stranger.addKeyFrame(0.0, utils::identityTransform(), harness.rig.frameFeatures.front(),
                           cv::Mat(), &harness.rig.camera);
  ASSERT_NE(outsider, nullptr);

  optimization::G2oOptimizer optimizer;
  expectError(mapping::adjustLocalMap(harness.map, *outsider, optimizer),
              OptimizationErrorCode::kInvalidInput);
}

TEST(LocalBa, RejectsKeyFrameWithoutCamera) {
  camera::PinholeRgbdCamera camera = makeCamera();
  map::Map map;
  features::Features features;
  map::KeyFrame* blind = map.addKeyFrame(0.0, utils::identityTransform(), features, cv::Mat(), nullptr);

  optimization::G2oOptimizer optimizer;
  expectError(mapping::adjustLocalMap(map, *blind, optimizer), OptimizationErrorCode::kInvalidInput);
}

TEST(LocalBa, RejectsInvalidConfigs) {
  LocalBaHarness harness;
  optimization::G2oOptimizer optimizer;

  LocalBaConfig noWindow;
  noWindow.maxCovisibleKeyFrames = 0;
  expectError(mapping::adjustLocalMap(harness.map, harness.current(), optimizer, noWindow),
              OptimizationErrorCode::kInvalidConfig);

  LocalBaConfig singleObservation;
  singleObservation.minObservationsPerPoint = 1;
  expectError(mapping::adjustLocalMap(harness.map, harness.current(), optimizer, singleObservation),
              OptimizationErrorCode::kInvalidConfig);

  // 默认配置必须合法，否则上面两条可能因为别的原因通过。
  EXPECT_TRUE(mapping::validateLocalBaConfig(LocalBaConfig{}).empty());
}

TEST(LocalBa, KeepsMapUntouchedWhenSolverFails) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  const std::uint64_t revisionBefore = harness.map.revision();
  std::vector<utils::Mat4> posesBefore;
  std::vector<Eigen::Vector3d> pointsBefore;
  for (map::KeyFrame* frame : harness.handles.frames) {
    posesBefore.push_back(frame->pose());
  }
  for (map::MapPoint* point : harness.handles.points) {
    pointsBefore.push_back(point->position());
  }

  ScriptedOptimizer scripted;
  OptimizationError failure;
  failure.code = OptimizationErrorCode::kSolverFailure;
  failure.message = "构造的求解失败";
  scripted.failWith = failure;
  expectError(mapping::adjustLocalMap(harness.map, harness.current(), scripted),
              OptimizationErrorCode::kSolverFailure);

  EXPECT_EQ(harness.map.revision(), revisionBefore) << "求解失败不该改动地图版本号";
  for (std::size_t index = 0; index < posesBefore.size(); ++index) {
    EXPECT_LT((harness.handles.frames[index]->pose() - posesBefore[index]).cwiseAbs().maxCoeff(),
              kAlignmentTolerance);
  }
  for (std::size_t index = 0; index < pointsBefore.size(); ++index) {
    EXPECT_LT((harness.handles.points[index]->position() - pointsBefore[index]).cwiseAbs().maxCoeff(),
              kAlignmentTolerance);
  }
}

TEST(LocalBa, DiscardsNonRigidSolution) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  std::vector<utils::Mat4> posesBefore;
  for (map::KeyFrame* frame : harness.handles.frames) {
    posesBefore.push_back(frame->pose());
  }

  ScriptedOptimizer scripted;
  scripted.breakRigidity = true;
  expectError(mapping::adjustLocalMap(harness.map, harness.current(), scripted),
              OptimizationErrorCode::kSolverFailure);

  // 「全有或全无」：既然解不可信，一帧都不许写回。
  for (std::size_t index = 0; index < posesBefore.size(); ++index) {
    EXPECT_LT((harness.handles.frames[index]->pose() - posesBefore[index]).cwiseAbs().maxCoeff(),
              kAlignmentTolerance)
        << "第 " << index << " 帧在求解结果被拒后仍被改动了";
  }
}

}  // namespace
}  // namespace sfc_slam
