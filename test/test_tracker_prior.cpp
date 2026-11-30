/**
 * @file test_tracker_prior.cpp
 * @brief 先验的接线条件：只有「初值确实是恒速预测」时才交给优化器。
 *
 * 用记录型优化器（RecordingOptimizer）抓 refinePose 收到的 prior，
 * 而不是看最终位姿：位姿在两种情况下都可能恰好相同，抓参数才看得出
 * 「先验到底有没有装上去」。
 */

#include <gtest/gtest.h>

#include <memory>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "optimization/optimizer.h"
#include "synthetic_geometry.h"
#include "tracker_fixture.h"
#include "tracking/tracker.h"

namespace sfc_slam::test {
namespace {

/// 记录 refinePose 收到的先验，然后把初值原样返回（不改变跟踪结论）。
class RecordingOptimizer final : public optimization::Optimizer {
 public:
  [[nodiscard]] const optimization::OptimizerConfig& config() const override { return mConfig; }

  [[nodiscard]] optimization::PoseOutcome refinePose(
      const camera::Camera&, const utils::Mat4& initialPose,
      const std::vector<optimization::PoseObservation>&,
      const std::optional<optimization::PosePrior>& prior) const override {
    ++mCalls;
    mLastPrior = prior;
    return initialPose;
  }

  [[nodiscard]] optimization::BaOutcome localBundleAdjustment(
      const camera::Camera&, const std::vector<optimization::BaFrame>&,
      const std::vector<optimization::BaPoint>&,
      const std::vector<optimization::BaObservation>&,
      const optimization::GravityPrior*) const override {
    return optimization::OptimizationError{optimization::OptimizationErrorCode::kTooFewPoints,
                                           "记录型优化器不实现局部 BA"};
  }

  [[nodiscard]] int calls() const { return mCalls; }
  [[nodiscard]] const std::optional<optimization::PosePrior>& lastPrior() const {
    return mLastPrior;
  }

 private:
  optimization::OptimizerConfig mConfig;
  mutable int mCalls = 0;
  mutable std::optional<optimization::PosePrior> mLastPrior;
};

/// 一套夹具：相机 + 参考关键帧 + 一帧能认回的好特征。
struct PriorRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 referencePose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  TrackingFixture fixture = makeTrackingFixture(camera, referencePose, 80);
  map::Map map;
  map::KeyFrame* reference = nullptr;

  PriorRig() { reference = addReferenceKeyFrame(map, fixture, camera, 0.0); }

  /// 相机沿 x 平移 8 cm 后拍到的特征。
  [[nodiscard]] features::Features goodFeatures() const {
    const utils::Mat4 pose =
        makePose(0.0, 0.0, 0.0, fixture.referencePose.block<3, 1>(0, 3) + Eigen::Vector3d(0.08, 0, 0));
    return observeFrame(camera, pose, fixture.points, 0);
  }
};

/// 跑一帧，返回记录型优化器抓到的先验。
std::optional<optimization::PosePrior> priorSeenByTracker(PriorRig& rig, tracking::TrackerConfig config,
                                                          bool initialPoseIsPrediction) {
  auto recording = std::make_shared<RecordingOptimizer>();
  tracking::Tracker tracker(config, recording);
  tracking::TrackInput input = makeTrackInput(rig.goodFeatures(), 1.0, rig.referencePose,
                                              rig.reference, rig.camera);
  input.map = &rig.map;
  input.initialPoseIsPrediction = initialPoseIsPrediction;
  const tracking::TrackOutcome outcome = tracker.track(input);
  EXPECT_TRUE(std::holds_alternative<tracking::TrackResult>(outcome));
  EXPECT_GE(recording->calls(), 1) << "优化器没被调用，先验条件根本没走到";
  return recording->lastPrior();
}

/// 构造一份只改先验 σ 的配置。
tracking::TrackerConfig configWithSigmas(double translationSigmaMeters, double rotationSigmaDeg) {
  tracking::TrackerConfig config;
  config.motionPriorEnabled = true;
  config.motionPriorTranslationSigmaMeters = translationSigmaMeters;
  config.motionPriorRotationSigmaDeg = rotationSigmaDeg;
  return config;
}

}  // namespace

TEST(TrackerPrior, PassesPriorWhenInitialPoseIsPrediction) {
  PriorRig rig;
  tracking::TrackerConfig config;
  config.motionPriorEnabled = true;
  const std::optional<optimization::PosePrior> prior = priorSeenByTracker(rig, config, true);
  ASSERT_TRUE(prior.has_value()) << "初值是恒速预测时必须装先验";
  EXPECT_DOUBLE_EQ(prior->translationSigmaMeters, 0.03);
  EXPECT_DOUBLE_EQ(prior->rotationSigmaDeg, 1.0);
  // 先验位姿就是传给 PnP 的那个初值。
  EXPECT_TRUE(prior->pose.isApprox(rig.referencePose, 1e-12));
}

TEST(TrackerPrior, SkipsPriorWhenInitialPoseIsFallback) {
  PriorRig rig;
  const std::optional<optimization::PosePrior> prior = priorSeenByTracker(rig, {}, false);
  EXPECT_FALSE(prior.has_value()) << "兜底初值不是预测，不能拴先验";
}

TEST(TrackerPrior, SkipsPriorWhenDisabled) {
  PriorRig rig;
  tracking::TrackerConfig config;
  config.motionPriorEnabled = false;
  const std::optional<optimization::PosePrior> prior = priorSeenByTracker(rig, config, true);
  EXPECT_FALSE(prior.has_value()) << "关掉先验后不应再传给优化器";
}

TEST(TrackerPrior, HonoursConfiguredSigmas) {
  PriorRig rig;
  tracking::TrackerConfig config;
  config.motionPriorEnabled = true;
  config.motionPriorTranslationSigmaMeters = 0.01;
  config.motionPriorRotationSigmaDeg = 0.5;
  const std::optional<optimization::PosePrior> prior = priorSeenByTracker(rig, config, true);
  ASSERT_TRUE(prior.has_value());
  EXPECT_DOUBLE_EQ(prior->translationSigmaMeters, 0.01);
  EXPECT_DOUBLE_EQ(prior->rotationSigmaDeg, 0.5);
}

TEST(TrackerPrior, RejectsNonPositiveSigmas) {
  EXPECT_THROW(tracking::Tracker(configWithSigmas(0.0, 1.0)), std::invalid_argument);
  EXPECT_THROW(tracking::Tracker(configWithSigmas(0.03, -0.5)), std::invalid_argument);
}

}  // namespace sfc_slam::test
