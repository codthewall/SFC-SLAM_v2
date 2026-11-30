/**
 * @file test_mapping_global_ba.cpp
 * @brief 全局 BA 的装配、求解与写回闸门。
 *
 * 与 test_local_ba.cpp 的分工：那里验「局部窗口内的自洽」，这里验「整张图一次
 * 精化」——因此关注点不是优化数值有多准（那是 optimization 目标的事），
 * 而是：帧/点/观测装配对不对、首帧是否唯一的锚、求解失败或没改善时地图是否
 * 原封不动、修正量是否按时间升序交出（轨迹插值依赖这个顺序）。
 */

#include "mapping/global_ba.h"

#include <cmath>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "local_ba_fixture.h"

namespace sfc_slam {
namespace {

using mapping::GlobalBaConfig;
using mapping::GlobalBaOutcome;
using mapping::GlobalBaReport;
using mapping::KeyFrameCorrection;
using optimization::OptimizationError;
using optimization::OptimizationErrorCode;
using test::buildTimelineMap;
using test::makeCamera;
using test::makeTimelineRig;
using test::makeYawingRig;
using test::perturbTimeline;
using test::pointDriftFrom;
using test::pointPairs;
using test::poseDriftFrom;
using test::RecordingOptimizer;
using test::ScriptedOptimizer;
using test::TimelineHandles;
using test::TimelineRig;

constexpr std::size_t kFrameCount = 6;
constexpr std::size_t kPointCount = 40;
constexpr double kFrameStepMeters = 0.12;

/// 一张时间线地图 + 句柄；Map 不可复制，只能就地持有。
struct GlobalBaHarness {
  TimelineRig rig = makeYawingRig(kFrameCount, kPointCount, kFrameStepMeters);
  map::Map map;
  TimelineHandles handles;

  GlobalBaHarness() { handles = buildTimelineMap(map, rig); }

  /// 所有关键帧相对真值的平移偏差之和。
  [[nodiscard]] double poseDriftTotal() const {
    double total = 0.0;
    for (std::size_t index = 0; index < handles.frames.size(); ++index) {
      total += poseDriftFrom(*handles.frames[index], rig.truthPoses[index]);
    }
    return total;
  }

  /// 形状误差：各帧相对首帧的平移偏差，已扣掉整体平移。
  ///
  /// 全局 BA 只固定第一帧，而第一帧自身也带着扰动；优化会把整个重建刚性地
  /// 拖到「让第一帧自洽」的位置，于是每帧的绝对漂移里都含同一份平移量。
  /// 那份平移不说明优化好坏（评测时的 SE(3) 对齐会把它消掉），要衡量形状
  /// 是否被拉正，必须扣掉它。
  [[nodiscard]] double shapeDrift() const {
    const Eigen::Vector3d baseEstimate = utils::translationOf(handles.frames.front()->pose());
    const Eigen::Vector3d baseTruth = utils::translationOf(rig.truthPoses.front());
    double total = 0.0;
    for (std::size_t index = 1; index < handles.frames.size(); ++index) {
      const Eigen::Vector3d estimate = utils::translationOf(handles.frames[index]->pose()) - baseEstimate;
      const Eigen::Vector3d truth = utils::translationOf(rig.truthPoses[index]) - baseTruth;
      total += (estimate - truth).norm();
    }
    return total;
  }

  [[nodiscard]] double pointDrift() const {
    return pointDriftFrom(pointPairs(handles.points, rig.points));
  }
};

/// 默认配置：迭代次数压小，测试只关心流程是否走通。
GlobalBaConfig smallConfig() {
  GlobalBaConfig config;
  config.minKeyFrames = 4;
  config.minObservationsPerPoint = 2;
  config.solver.maxIterations = 40;
  return config;
}

const GlobalBaReport* reportOf(const GlobalBaOutcome& outcome) {
  return std::get_if<GlobalBaReport>(&outcome);
}

const OptimizationError* errorOf(const GlobalBaOutcome& outcome) {
  return std::get_if<OptimizationError>(&outcome);
}

TEST(GlobalBa, RejectsNonPositiveFieldCount) {
  GlobalBaConfig config = smallConfig();
  config.minKeyFrames = 0;
  EXPECT_FALSE(mapping::validateGlobalBaConfig(config).empty());

  GlobalBaHarness harness;
  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, config);
  const OptimizationError* error = errorOf(outcome);
  ASSERT_NE(error, nullptr) << "配置非法时应返回错误而不是报告";
  EXPECT_EQ(error->code, OptimizationErrorCode::kInvalidConfig);
}

TEST(GlobalBa, RejectsSingleObservationPoints) {
  // 单观测点只有深度边，放进全局问题会把点沿着深度滑走（见 validateGlobalBaConfig）。
  GlobalBaConfig config = smallConfig();
  config.minObservationsPerPoint = 1;
  EXPECT_FALSE(mapping::validateGlobalBaConfig(config).empty());
}

TEST(GlobalBa, SkipsWhenTooFewFrames) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261210u, 0.05);
  const double before = harness.poseDriftTotal();

  GlobalBaConfig config = smallConfig();
  config.minKeyFrames = harness.handles.frames.size() + 1;
  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, config);

  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  EXPECT_FALSE(report->applied);
  EXPECT_FALSE(report->message.empty());
  EXPECT_NEAR(harness.poseDriftTotal(), before, 1e-12) << "跳过时地图必须原封不动";
}

TEST(GlobalBa, PinsOnlyFirstFrame) {
  GlobalBaHarness harness;
  GlobalBaConfig config = smallConfig();
  RecordingOptimizer recorder;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, recorder, config);
  ASSERT_NE(reportOf(outcome), nullptr);

  const std::vector<optimization::BaFrame>& frames = recorder.capturedFrames();
  ASSERT_EQ(frames.size(), harness.handles.frames.size());
  EXPECT_TRUE(frames.front().fixed) << "第一帧必须钉住，否则整图有 6 自由度规范自由度";
  for (std::size_t index = 1; index < frames.size(); ++index) {
    EXPECT_FALSE(frames[index].fixed) << "第 " << index << " 帧不该被钉住";
  }
  // 帧顺序按关键帧编号升序，轨迹插值依赖这个顺序。
  for (std::size_t index = 1; index < frames.size(); ++index) {
    EXPECT_LT(harness.handles.frames[index - 1]->id(), harness.handles.frames[index]->id());
  }
}

TEST(GlobalBa, UsesAllObservablePoints) {
  GlobalBaHarness harness;
  GlobalBaConfig config = smallConfig();
  RecordingOptimizer recorder;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, recorder, config);
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);

  // 每个点被所有 6 帧观测：观测数 = 帧数 × 点数。
  EXPECT_EQ(report->frames, harness.handles.frames.size());
  EXPECT_EQ(report->points, harness.handles.points.size());
  EXPECT_EQ(report->observations, harness.handles.frames.size() * harness.handles.points.size());
  EXPECT_EQ(recorder.capturedObservations().size(), report->observations);
}

TEST(GlobalBa, ReducesShapeAndPointDrift) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261210u, 0.05);
  const double shapeBefore = harness.shapeDrift();
  const double pointBefore = harness.pointDrift();
  ASSERT_GT(shapeBefore, 1e-3);
  ASSERT_GT(pointBefore, 1e-2);

  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr) << "全局 BA 失败";
  ASSERT_TRUE(report->applied) << report->message;

  // 形状（相对首帧）与点位置都该被拉回真值；绝对漂移里含首帧自身的扰动，
  // 它由评测时的 SE(3) 对齐消掉，所以这里不拿它做断言（见 shapeDrift 注释）。
  EXPECT_LT(harness.shapeDrift(), shapeBefore * 0.2);
  EXPECT_LT(harness.pointDrift(), pointBefore * 0.5);
  EXPECT_GT(report->initialChi2, report->finalChi2);
  EXPECT_FALSE(report->corrections.empty());
  EXPECT_EQ(report->corrections.size(), harness.handles.frames.size());
}

TEST(GlobalBa, AnchorFrameStaysPut) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261210u, 0.05);
  const utils::Mat4 anchorBefore = harness.handles.frames.front()->pose();

  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  ASSERT_TRUE(report->applied);

  // 首帧是唯一被固定的顶点：它的位姿必须逐元素不变，否则「固定」只是形式上的。
  EXPECT_TRUE(harness.handles.frames.front()->pose().isApprox(anchorBefore, 1e-12));
  // 它的修正量因此应是恒等变换。
  EXPECT_TRUE(report->corrections.front().delta.isApprox(utils::identityTransform(), 1e-12));
}

TEST(GlobalBa, CorrectionsAreSortedByTimestamp) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261211u, 0.05);

  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome = mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  ASSERT_TRUE(report->applied);

  // 轨迹插值用 std::upper_bound 找区间，顺序错了会插到错误的相邻对上。
  for (std::size_t index = 1; index < report->corrections.size(); ++index) {
    EXPECT_LT(report->corrections[index - 1].timestamp, report->corrections[index].timestamp);
  }
  EXPECT_GE(report->maxFrameShiftMeters, report->meanFrameShiftMeters);
}

TEST(GlobalBa, KeepsMapWhenSolverFails) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261212u, 0.05);
  const double poseBefore = harness.poseDriftTotal();

  ScriptedOptimizer scripted;
  optimization::OptimizationError failure;
  failure.code = OptimizationErrorCode::kSolverFailure;
  failure.message = "脚本化的求解失败";
  scripted.failWith = failure;

  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, scripted, smallConfig());
  const OptimizationError* error = errorOf(outcome);
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, OptimizationErrorCode::kSolverFailure);
  EXPECT_NEAR(harness.poseDriftTotal(), poseBefore, 1e-12) << "求解失败时地图不能被改一半";
}

TEST(GlobalBa, KeepsMapWhenResultIsNotRigid) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261213u, 0.05);
  const double poseBefore = harness.poseDriftTotal();

  ScriptedOptimizer scripted;
  scripted.breakRigidity = true;
  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, scripted, smallConfig());
  const OptimizationError* error = errorOf(outcome);
  ASSERT_NE(error, nullptr) << "非刚体位姿必须被回填前的校验挡住";
  EXPECT_EQ(error->code, OptimizationErrorCode::kSolverFailure);
  EXPECT_NEAR(harness.poseDriftTotal(), poseBefore, 1e-12);
}

TEST(GlobalBa, KeepsMapWhenChi2DoesNotImprove) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261214u, 0.05);
  const double poseBefore = harness.poseDriftTotal();

  // 什么都不做的优化器：位姿原样返回，chi2 也不降。
  class NoOpOptimizer final : public optimization::Optimizer {
   public:
    [[nodiscard]] const optimization::OptimizerConfig& config() const override { return mConfig; }

    [[nodiscard]] optimization::PoseOutcome refinePose(
        const camera::Camera& camera, const utils::Mat4& initialPose,
        const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
      (void)camera;
      (void)observations;
      (void)prior;
      return initialPose;
    }

    [[nodiscard]] optimization::BaOutcome localBundleAdjustment(
        const camera::Camera& camera, const std::vector<optimization::BaFrame>& frames,
        const std::vector<optimization::BaPoint>& points,
        const std::vector<optimization::BaObservation>& observations,
      const optimization::GravityPrior* /*gravity*/) const override {
      (void)camera;
      (void)observations;
      optimization::OptimizationResult result;
      for (const optimization::BaFrame& frame : frames) {
        result.poses.push_back(frame.pose);
      }
      for (const optimization::BaPoint& point : points) {
        result.points.push_back(point.position);
      }
      result.initialChi2 = 5.0;
      result.finalChi2 = 5.0;
      result.iterations = 0;
      result.converged = false;
      return result;
    }

   private:
    optimization::OptimizerConfig mConfig;
  };

  NoOpOptimizer noop;
  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, noop, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  EXPECT_FALSE(report->applied) << "chi2 没降就别写回，否则只有副作用";
  EXPECT_NEAR(harness.poseDriftTotal(), poseBefore, 1e-12);
}

TEST(GlobalBa, CarriesMeasuredDepthIntoObservations) {
  // 关键帧带深度图时，观测必须带上实测深度——全局 BA 靠它锚住整图的相似变换。
  TimelineRig rig = makeTimelineRig(6, 30, 0.10);
  map::Map map;
  const double depthMeters = 3.25;
  for (std::size_t frame = 0; frame < rig.truthPoses.size(); ++frame) {
    cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(depthMeters));
    map.addKeyFrame(0.1 * static_cast<double>(frame), rig.truthPoses[frame], rig.frameFeatures[frame],
                    depth, &rig.camera);
  }
  for (std::size_t index = 0; index < rig.points.size(); ++index) {
    map::MapPoint* point = map.addMapPoint(rig.points[index]);
    for (const map::KeyFrame* frame : map.keyFrames()) {
      map.addObservation(map.keyFrame(frame->id()), point, index);
    }
  }

  RecordingOptimizer recorder;
  GlobalBaConfig config = smallConfig();
  config.minKeyFrames = 6;
  const GlobalBaOutcome outcome = mapping::refineGlobally(map, rig.camera, recorder, config);
  ASSERT_NE(reportOf(outcome), nullptr);

  const std::vector<optimization::BaObservation>& observations = recorder.capturedObservations();
  ASSERT_FALSE(observations.empty());
  for (const optimization::BaObservation& observation : observations) {
    EXPECT_NEAR(observation.measuredDepthMeters, depthMeters, 1e-4);
  }
}

/// 原样返回输入的优化器：让残差审计只反映「装配进来的观测本身有多脏」。
class FrozenOptimizer final : public optimization::Optimizer {
 public:
  [[nodiscard]] const optimization::OptimizerConfig& config() const override { return mConfig; }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>& observations,
      const std::optional<optimization::PosePrior>& prior) const override {
    (void)camera;
    (void)observations;
    (void)prior;
    return initialPose;
  }

  [[nodiscard]] optimization::BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<optimization::BaFrame>& frames,
      const std::vector<optimization::BaPoint>& points,
      const std::vector<optimization::BaObservation>& observations,
      const optimization::GravityPrior* /*gravity*/) const override {
    (void)camera;
    (void)observations;
    optimization::OptimizationResult result;
    for (const optimization::BaFrame& frame : frames) {
      result.poses.push_back(frame.pose);
    }
    for (const optimization::BaPoint& point : points) {
      result.points.push_back(point.position);
    }
    result.initialChi2 = 9.0;
    result.finalChi2 = 9.0;
    return result;
  }

 private:
  optimization::OptimizerConfig mConfig;
};

TEST(GlobalBa, AuditReportsResidualsAroundSolving) {
  // 审计的价值在于「同一批观测优化前后各算一遍」：合成数据里几何是精确的，
  // 优化后残差必须落到亚像素，否则说明装配（像素来源、点索引）出了问题。
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261220u, 0.03);

  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);

  EXPECT_GT(report->before.count, 0);
  EXPECT_LE(report->before.count, report->observations);
  EXPECT_GT(report->before.rmsPixels, 0.0);
  EXPECT_GT(report->after.count, 0);
  EXPECT_LT(report->after.rmsPixels, report->before.rmsPixels)
      << "优化后残差 RMS 应当下降（优化前 " << report->before.rmsPixels << " px）";
  EXPECT_LT(report->after.rmsPixels, 1.0) << "合成数据几何精确，应收敛到亚像素";
  // 分档必须自洽：≤2 ⊆ ≤4 ⊆ ≤8，且 >8 与 ≤8 互补。
  EXPECT_LE(report->after.withinTwoPixels, report->after.withinFourPixels);
  EXPECT_LE(report->after.withinFourPixels, report->after.withinEightPixels);
  EXPECT_EQ(report->after.withinEightPixels + report->after.beyondOutlierPixels, report->after.count);
  EXPECT_EQ(report->worstFrames.size(), report->frames);
}

TEST(GlobalBa, AuditSortsFramesByResidual) {
  GlobalBaHarness harness;
  test::perturbTimeline(harness.handles, 0.02, 0.005, 20261221u, 0.03);
  optimization::G2oOptimizer optimizer;
  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  ASSERT_GE(report->worstFrames.size(), 2u);
  for (std::size_t index = 1; index < report->worstFrames.size(); ++index) {
    EXPECT_GE(report->worstFrames[index - 1].rmsPixels, report->worstFrames[index].rmsPixels)
        << "worstFrames 必须按 RMS 降序，第 " << index << " 行乱了";
  }
}

TEST(GlobalBa, AuditFlagsGrossMismatch) {
  // 把一个地图点掰偏 0.4 m：它的每条观测都该被计成「>8 px 的错配」，
  // 这才是审计要抓的东西——不是噪声，是错到不可能是同一物理点。
  GlobalBaHarness harness;
  harness.handles.points[5]->setPosition(harness.rig.points[5] + Eigen::Vector3d(0.0, 0.4, 0.0));

  FrozenOptimizer optimizer;
  const GlobalBaOutcome outcome =
      mapping::refineGlobally(harness.map, harness.rig.camera, optimizer, smallConfig());
  const GlobalBaReport* report = reportOf(outcome);
  ASSERT_NE(report, nullptr);
  EXPECT_FALSE(report->applied) << "chi2 未下降时不该写回";
  EXPECT_GE(report->before.beyondOutlierPixels, harness.handles.frames.size())
      << "被掰偏的点在每一帧都该是错配";
}

}  // namespace
}  // namespace sfc_slam
