/**
 * @file test_optimizer_ba.cpp
 * @brief 优化后端验收（二）：局部 BA（localBundleAdjustment）与异常输入。
 *
 * 对应 PLAN.md 的 P5.1 验收标准第 ② 条：
 *   LocalBA 在少量关键帧 + 地图点上收敛、重投影误差下降。
 *
 * 场景构造与确定性随机在 optimizer_scene.h，与 test_optimizer.cpp 共用。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cstddef>
#include <optional>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "optimization/g2o_optimizer.h"
#include "optimization/optimizer.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"

namespace sfc_slam::test {
namespace {

/// 把 BaScene 的真值位姿与点云打包成 BA 输入，并对非锚定帧/全部点加扰动。
///
/// @param scene 合成场景（真值）
/// @param translationSigma 位姿平移扰动幅度（米）
/// @param rotationSigma 位姿旋转扰动幅度（弧度）
/// @param pointSigma 地图点三维扰动幅度（米）
/// @param random 确定性随机源
std::pair<std::vector<optimization::BaFrame>, std::vector<optimization::BaPoint>> makeBaInput(
    const BaScene& scene, double translationSigma, double rotationSigma, double pointSigma,
    DeterministicRandom& random) {
  std::vector<optimization::BaFrame> frames;
  frames.reserve(scene.truth.size());
  // 第一帧固定：BA 的规范自由度（整体平移/旋转）必须由某一帧钉住，
  // 否则 Hessian 奇异，求解器会把整张图平移走。
  frames.push_back(optimization::BaFrame{scene.truth[0], true});
  for (std::size_t index = 1; index < scene.truth.size(); ++index) {
    frames.push_back(optimization::BaFrame{
        perturbPose(scene.truth[index], translationSigma, rotationSigma, random), false});
  }

  std::vector<optimization::BaPoint> points;
  points.reserve(scene.points.size());
  for (const Eigen::Vector3d& point : scene.points) {
    const Eigen::Vector3d offset(pointSigma * random.symmetric(), pointSigma * random.symmetric(),
                                 pointSigma * random.symmetric());
    points.push_back(optimization::BaPoint{point + offset, false});
  }
  return {frames, points};
}

}  // namespace

TEST(LocalBundleAdjustment, RejectsEmptyFrames) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const optimization::G2oOptimizer optimizer;
  const std::vector<optimization::BaPoint> points{
      optimization::BaPoint{Eigen::Vector3d(0.0, 0.0, 2.0), false}};
  const optimization::BaOutcome outcome = optimizer.localBundleAdjustment(camera, {}, points, {});

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidInput);
}

TEST(LocalBundleAdjustment, RejectsEmptyPoints) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const std::vector<optimization::BaFrame> frames{
      optimization::BaFrame{utils::identityTransform(), true}};
  const optimization::G2oOptimizer optimizer;
  const optimization::BaOutcome outcome = optimizer.localBundleAdjustment(camera, frames, {}, {});

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kTooFewPoints);
}

TEST(LocalBundleAdjustment, RejectsNonRigidFramePose) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 broken = utils::identityTransform();
  broken(1, 1) = 0.5;  // 缩放矩阵不是刚体变换
  const std::vector<optimization::BaFrame> frames{optimization::BaFrame{broken, false}};
  const std::vector<optimization::BaPoint> points{
      optimization::BaPoint{Eigen::Vector3d(0.0, 0.0, 2.0), false}};

  const optimization::G2oOptimizer optimizer;
  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, frames, points, {});

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidInput);
}

TEST(LocalBundleAdjustment, ReducesReprojectionErrorAndRecoversStructure) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const BaScene scene = makeBaScene(camera);
  ASSERT_GE(scene.observations.size(), 60u);

  DeterministicRandom random(99u);
  const auto [frames, points] = makeBaInput(scene, 0.04, 0.03, 0.03, random);

  optimization::OptimizerConfig config;
  config.maxIterations = 80;
  config.convergenceThreshold = 1e-6;
  const optimization::G2oOptimizer optimizer{config};
  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, frames, points, scene.observations);

  const std::optional<optimization::OptimizationResult> result = resultOf(outcome);
  ASSERT_TRUE(result.has_value()) << baErrorText(outcome);

  // ① 目标函数必须下降，且确实迭代过。
  EXPECT_LT(result->finalChi2, result->initialChi2);
  EXPECT_GT(result->iterations, 0);

  // ② 重投影误差回到亚像素级（扰动 0.04m 时初值应在数十像素量级）。
  const double rms =
      reprojectionRms(camera, result->poses, result->points, scene.observations);
  EXPECT_LT(rms, 1e-3) << "重投影 RMS 未收敛到亚像素";

  // ③ 锚定帧不许动（固定位姿是 BA 规范自由度的锚点，动了说明 setFixed 没生效）。
  EXPECT_LT(translationError(scene.truth[0], result->poses[0]), 1e-12);
  EXPECT_LT(rotationError(scene.truth[0], result->poses[0]), 1e-12);

  // ④ 其余帧与地图点回到真值附近。
  for (std::size_t index = 1; index < scene.truth.size(); ++index) {
    EXPECT_LT(translationError(scene.truth[index], result->poses[index]), 0.01)
        << "帧 " << index << " 平移未收敛";
    EXPECT_LT(rotationError(scene.truth[index], result->poses[index]), 0.01)
        << "帧 " << index << " 旋转未收敛";
  }
  for (std::size_t index = 0; index < scene.points.size(); ++index) {
    EXPECT_LT((scene.points[index] - result->points[index]).norm(), 0.01)
        << "点 " << index << " 未收敛";
  }

  // ⑤ 观测全部有效，没有被跳过。
  EXPECT_EQ(result->skippedObservations, 0u);
}

TEST(LocalBundleAdjustment, SkipsObservationsWithPointBehindCamera) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  std::vector<optimization::BaFrame> frames{
      optimization::BaFrame{utils::identityTransform(), true}};
  std::vector<optimization::BaPoint> points{
      optimization::BaPoint{Eigen::Vector3d(0.0, 0.0, -2.0), false}};
  // 唯一的观测指向相机背后的点，被全部跳过后没有任何可用边。
  const std::vector<optimization::BaObservation> observations{
      optimization::BaObservation{0, 0, Eigen::Vector2d(318.6, 255.3)}};

  const optimization::G2oOptimizer optimizer;
  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, frames, points, observations);

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kTooFewObservations);
}

TEST(LocalBundleAdjustment, RejectsOutOfRangeObservationIndex) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  std::vector<optimization::BaFrame> frames{
      optimization::BaFrame{utils::identityTransform(), true}};
  std::vector<optimization::BaPoint> points{
      optimization::BaPoint{Eigen::Vector3d(0.0, 0.0, 2.0), false}};
  // frameIndex 越界（只有 1 帧）必须报错，不能静默当成第 0 帧。
  const std::vector<optimization::BaObservation> observations{
      optimization::BaObservation{5, 0, Eigen::Vector2d(318.6, 255.3)}};

  const optimization::G2oOptimizer optimizer;
  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, frames, points, observations);

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidInput);
}

TEST(LocalBundleAdjustment, ReportsSkippedObservationCount) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const BaScene scene = makeBaScene(camera);
  ASSERT_GE(scene.points.size(), 10u);

  std::vector<optimization::BaFrame> frames{
      optimization::BaFrame{scene.truth[0], true},
      // 第二帧放在 z=+8 处朝 +z 看，而场景点在 z≈2.5，落在这台相机的背后。
      optimization::BaFrame{makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 8.0)), false}};
  std::vector<optimization::BaPoint> points;
  points.reserve(scene.points.size());
  for (const Eigen::Vector3d& point : scene.points) {
    points.push_back(optimization::BaPoint{point, false});
  }

  // 只取第一帧的有效观测，再人为补一条第二帧的「背后」观测。
  std::vector<optimization::BaObservation> observations;
  for (const optimization::BaObservation& observation : scene.observations) {
    if (observation.frameIndex == 0) {
      observations.push_back(optimization::BaObservation{0, observation.pointIndex,
                                                         observation.pixel});
    }
  }
  ASSERT_FALSE(observations.empty());
  observations.push_back(
      optimization::BaObservation{1, 0, Eigen::Vector2d(318.6, 255.3)});

  const optimization::G2oOptimizer optimizer;
  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, frames, points, observations);

  const std::optional<optimization::OptimizationResult> result = resultOf(outcome);
  ASSERT_TRUE(result.has_value()) << baErrorText(outcome);
  // 跳过要记账 —— 静默丢弃会让「为什么这一帧没参与优化」无从追查。
  EXPECT_EQ(result->skippedObservations, 1u);
}

}  // namespace sfc_slam::test
