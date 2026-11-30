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
using test::buildTimelineMapWithPlaneDepth;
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

TEST(LocalBa, ExplicitPinKeepsNewestKeyFrameFixed) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261201u, 0.05);
  const utils::Mat4 before = harness.current().pose();

  // 显式要求钉住：这条测的是「钉住时位姿一个比特都不动」，不是默认策略。
  LocalBaConfig config;
  config.pinNewestKeyFrame = true;

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome =
      mapping::adjustLocalMap(harness.map, harness.current(), optimizer, config);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  ASSERT_FALSE(summary->window.empty());
  EXPECT_EQ(summary->window.front().keyFrame, &harness.current());
  EXPECT_TRUE(summary->window.front().fixed) << "显式钉住时必须 fixed";
  EXPECT_LT((harness.current().pose() - before).cwiseAbs().maxCoeff(), kAlignmentTolerance);
}

TEST(LocalBa, KeepsNewestKeyFramePinnedEvenWithOuterAnchors) {
  LocalBaHarness harness;
  // 只把点和最新帧推歪，前面 3 帧留在真值上——它们会落在窗口外，成为固定帧。
  test::perturbPoints(harness.handles, 0.05, 20261202u);
  test::DeterministicRandom random(20261203u);
  harness.current().setPose(test::perturbPose(harness.current().pose(), 0.05, 0.01, random));

  // 窗口只留 2 帧（当前 + 1 个共视邻居），其余邻居落到窗口外成为固定帧。
  LocalBaConfig config;
  config.maxCovisibleKeyFrames = 1;

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome =
      mapping::adjustLocalMap(harness.map, harness.current(), optimizer, config);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  std::size_t fixedCount = 0;
  for (const mapping::LocalBaFrame& entry : summary->window) {
    if (entry.fixed) {
      ++fixedCount;
    }
  }
  ASSERT_GT(fixedCount, 1U) << "这条测试要的是「窗口外有锚点」，没有就测不到 gauge";

  // 即使窗口外有固定帧，最新帧也必须钉住：放开它等于放开整窗的平移零空间，
  // 实测会滑出 0.6~1.7 m 而 chi2 照样收敛（见 LocalBaConfig::pinNewestKeyFrame）。
  ASSERT_FALSE(summary->window.empty());
  EXPECT_EQ(summary->window.front().keyFrame, &harness.current());
  EXPECT_TRUE(summary->window.front().fixed)
      << "最新帧被放开会沿近似零空间滑走，位姿误差不可能靠这条路径下降";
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

TEST(LocalBa, RejectsInvalidGravityPriorConfigs) {
  LocalBaConfig zeroSigma;
  zeroSigma.gravityPriorEnabled = true;
  zeroSigma.gravitySigmaDegrees = 0.0;
  EXPECT_EQ(mapping::validateLocalBaConfig(zeroSigma), "gravitySigmaDegrees 必须为正（度）");

  LocalBaConfig negativeRefine;
  negativeRefine.gravityPriorEnabled = true;
  negativeRefine.gravityRefineDegrees = -1.0;
  EXPECT_EQ(mapping::validateLocalBaConfig(negativeRefine),
            "gravityRefineDegrees 必须非负（度，0 表示不精修）");

  LocalBaConfig zeroStride;
  zeroStride.gravityPriorEnabled = true;
  zeroStride.gravityFrameStride = 0;
  EXPECT_EQ(mapping::validateLocalBaConfig(zeroStride), "gravityFrameStride 必须大于等于 1");

  // 先验关掉时这些字段不参与，配置依旧合法：默认值不能被新开关连累。
  LocalBaConfig disabled;
  disabled.gravitySigmaDegrees = 0.0;
  EXPECT_TRUE(mapping::validateLocalBaConfig(disabled).empty());
}

/// 先验随快照一起装配：深度图是正对相机的平面，所以世界系方向应落在 ±Z 上。
TEST(LocalBa, SnapshotCarriesGravityPriorWhenFramesHaveDepth) {
  const TimelineRig rig = makeTimelineRig(kFrameCount, kPointCount, kFrameStepMeters);
  map::Map map;
  const TimelineHandles handles = buildTimelineMapWithPlaneDepth(map, rig, 2.0);

  LocalBaConfig config;
  config.gravityPriorEnabled = true;
  config.gravityFrameStride = 1;
  config.gravityMinFrames = 3;

  mapping::LocalBaSnapshotOutcome captured =
      mapping::captureLocalBaSnapshot(map, *handles.frames.back(), config);
  const auto* error = std::get_if<OptimizationError>(&captured);
  ASSERT_EQ(error, nullptr) << error->describe();
  const mapping::LocalBaSnapshot& snapshot = std::get<mapping::LocalBaSnapshot>(captured);
  ASSERT_TRUE(snapshot.gravity.has_value()) << "深度平面可用时必须装上先验";
  EXPECT_NEAR(std::abs(snapshot.gravity->worldDirection.z()), 1.0, 1e-6);
  EXPECT_FALSE(snapshot.gravity->observations.empty());
}

TEST(LocalBa, SnapshotSkipsGravityPriorWhenDisabledOrFramesLackDepth) {
  {
    const TimelineRig rig = makeTimelineRig(kFrameCount, kPointCount, kFrameStepMeters);
    map::Map map;
    const TimelineHandles handles = buildTimelineMapWithPlaneDepth(map, rig, 2.0);
    const mapping::LocalBaSnapshotOutcome captured =
        mapping::captureLocalBaSnapshot(map, *handles.frames.back(), LocalBaConfig{});
    ASSERT_TRUE(std::holds_alternative<mapping::LocalBaSnapshot>(captured));
    EXPECT_FALSE(std::get<mapping::LocalBaSnapshot>(captured).gravity.has_value())
        << "默认配置不允许装先验";
  }
  {
    // 时间线场景没有深度图：开关打开也建不出平面，必须安静退回无先验的局部 BA。
    LocalBaHarness harness;
    LocalBaConfig config;
    config.gravityPriorEnabled = true;
    const mapping::LocalBaSnapshotOutcome captured =
        mapping::captureLocalBaSnapshot(harness.map, harness.current(), config);
    ASSERT_TRUE(std::holds_alternative<mapping::LocalBaSnapshot>(captured));
    EXPECT_FALSE(std::get<mapping::LocalBaSnapshot>(captured).gravity.has_value());
  }
}

TEST(LocalBa, PinningOldestKeyFrameLetsTheNewestMove) {
  LocalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261204u, 0.05);
  const utils::Mat4 newestBefore = harness.current().pose();
  std::map<std::uint64_t, utils::Mat4> posesBefore;
  for (const map::KeyFrame* frame : harness.handles.frames) {
    posesBefore[frame->id()] = frame->pose();
  }

  LocalBaConfig config;
  config.pinOldestKeyFrame = true;

  optimization::G2oOptimizer optimizer;
  const mapping::LocalBaOutcome outcome =
      mapping::adjustLocalMap(harness.map, harness.current(), optimizer, config);
  const LocalBaSummary* summary = localBaSummaryOf(outcome);
  ASSERT_NE(summary, nullptr) << "局部优化失败";

  const map::KeyFrame* pinned = nullptr;
  std::size_t fixedCount = 0;
  for (const mapping::LocalBaFrame& entry : summary->window) {
    if (entry.fixed) {
      ++fixedCount;
      pinned = entry.keyFrame;
    }
  }
  ASSERT_EQ(fixedCount, 1U) << "只允许一个 gauge 锚点";
  ASSERT_NE(pinned, nullptr);
  EXPECT_NE(pinned, &harness.current()) << "钉的必须不是当前帧";
  EXPECT_LT((pinned->pose() - posesBefore.at(pinned->id())).cwiseAbs().maxCoeff(),
            kAlignmentTolerance)
      << "锚点帧的位姿不许动";
  EXPECT_GT((harness.current().pose() - newestBefore).cwiseAbs().maxCoeff(), kAlignmentTolerance)
      << "当前帧被放开后必须真的被修正";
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
