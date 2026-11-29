/**
 * @file test_optimizer.cpp
 * @brief 优化后端验收（一）：配置校验、位姿精化 refinePose。
 *
 * 三条主线对应 PLAN.md 的 P5.1 验收标准：
 *  ① 合成数据已知真值位姿 + 加噪声，优化后位姿误差 < 阈值（本文件）；
 *  ② LocalBA 收敛、重投影误差下降（test_optimizer_ba.cpp）；
 *  ③ 解析雅可比与数值差分 < 1e-5（test_reprojection_edge.cpp）。
 *
 * 场景构造与确定性随机在 optimizer_scene.h，两文件共用。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <optional>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "optimization/g2o_optimizer.h"
#include "optimization/optimizer.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"

namespace sfc_slam::test {
namespace {

/// 把单帧场景打包成 refinePose 需要的观测列表。
std::vector<optimization::PoseObservation> toPoseObservations(const Scene& scene,
                                                             const std::vector<Eigen::Vector2d>&
                                                                 pixels) {
  std::vector<optimization::PoseObservation> observations;
  observations.reserve(scene.points.size());
  for (std::size_t index = 0; index < scene.points.size(); ++index) {
    observations.push_back(optimization::PoseObservation{scene.points[index], pixels[index]});
  }
  return observations;
}

}  // namespace

// ---------------------------------------------------------------------------
// 配置校验
// ---------------------------------------------------------------------------

TEST(OptimizerConfig, AcceptsReasonableValues) {
  optimization::OptimizerConfig config;
  EXPECT_TRUE(optimization::validateConfig(config).empty());
}

TEST(OptimizerConfig, RejectsNonPositiveIterations) {
  optimization::OptimizerConfig config;
  config.maxIterations = 0;
  EXPECT_FALSE(optimization::validateConfig(config).empty());
}

TEST(OptimizerConfig, RejectsNegativeConvergenceThreshold) {
  optimization::OptimizerConfig config;
  config.convergenceThreshold = -1.0;
  EXPECT_FALSE(optimization::validateConfig(config).empty());
}

TEST(OptimizerConfig, RejectsTooSmallLambda) {
  optimization::OptimizerConfig config;
  config.lambdaInitial = 1e-30;
  EXPECT_FALSE(optimization::validateConfig(config).empty());
}

TEST(OptimizerConfig, RejectsNegativeHuberDelta) {
  optimization::OptimizerConfig config;
  config.huberDelta = -0.5;
  EXPECT_FALSE(optimization::validateConfig(config).empty());
}

TEST(OptimizerConfig, ZeroHuberDeltaMeansNoRobustKernel) {
  optimization::OptimizerConfig config;
  config.huberDelta = 0.0;
  EXPECT_TRUE(optimization::validateConfig(config).empty());
}

TEST(G2oOptimizer, ConstructorThrowsOnInvalidConfig) {
  optimization::OptimizerConfig config;
  config.maxIterations = 0;
  EXPECT_THROW(optimization::G2oOptimizer{config}, std::invalid_argument);
}

TEST(G2oOptimizer, ExposesConfig) {
  optimization::OptimizerConfig config;
  config.maxIterations = 7;
  const optimization::G2oOptimizer optimizer{config};
  EXPECT_EQ(optimizer.config().maxIterations, 7);
}

// ---------------------------------------------------------------------------
// refinePose：位姿精化（PnP / motion-only）
// ---------------------------------------------------------------------------

TEST(RefinePose, RecoversPoseFromNoisyObservations) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.10, -0.06, 0.30, Eigen::Vector3d(0.25, -0.18, 1.0));
  const Scene scene = makeScene(camera, truth, 80);
  ASSERT_GE(scene.points.size(), 40u);

  // 像素噪声 0.5 px：给初值 3cm / 0.02rad 的偏差。
  const std::vector<Eigen::Vector2d> noisy = addPixelNoise(scene.pixels, 0.5, 7u);
  DeterministicRandom random(11u);
  const utils::Mat4 initial = perturbPose(truth, 0.03, 0.02, random);

  optimization::OptimizerConfig config;
  config.maxIterations = 50;
  const optimization::G2oOptimizer optimizer{config};
  const optimization::PoseOutcome outcome =
      optimizer.refinePose(camera, initial, toPoseObservations(scene, noisy));

  const std::optional<utils::Mat4> refined = poseOf(outcome);
  ASSERT_TRUE(refined.has_value()) << poseErrorText(outcome);

  // 噪声 0.5px、80 点，理论上平移精度约毫米级；给 5mm / 5mrad 的宽松阈值，
  // 只用来抓「优化完全没动」或「优化的方向反了」，不追求逼近理论下界。
  EXPECT_LT(translationError(truth, *refined), 0.005) << "平移未收敛";
  EXPECT_LT(rotationError(truth, *refined), 0.005) << "旋转未收敛";

  // 精化后应比初值更接近真值，否则说明优化在放大误差。
  EXPECT_LT(translationError(truth, *refined), translationError(truth, initial));
  EXPECT_LT(rotationError(truth, *refined), rotationError(truth, initial));
}

TEST(RefinePose, ImprovesNoisyInitialPoseEvenWithCoarseMeasurement) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(-0.15, 0.22, -0.40, Eigen::Vector3d(-0.4, 0.1, 1.6));
  const Scene scene = makeScene(camera, truth, 120);
  ASSERT_GE(scene.points.size(), 60u);

  const std::vector<Eigen::Vector2d> noisy = addPixelNoise(scene.pixels, 2.0, 23u);
  DeterministicRandom random(29u);
  const utils::Mat4 initial = perturbPose(truth, 0.10, 0.08, random);

  optimization::OptimizerConfig config;
  config.maxIterations = 60;
  const optimization::G2oOptimizer optimizer{config};
  const optimization::PoseOutcome outcome =
      optimizer.refinePose(camera, initial, toPoseObservations(scene, noisy));

  const std::optional<utils::Mat4> refined = poseOf(outcome);
  ASSERT_TRUE(refined.has_value()) << poseErrorText(outcome);

  // 初值被推了 10cm / 0.08rad，噪声 2px：能拉回到厘米级以内即算通过。
  EXPECT_LT(translationError(truth, *refined), 0.02);
  EXPECT_LT(rotationError(truth, *refined), 0.02);
  EXPECT_LT(translationError(truth, *refined), translationError(truth, initial));
}

TEST(RefinePose, KeepsFixedPoseWhenObservationsAreAlreadyConsistent) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.05, 0.03, -0.02, Eigen::Vector3d(0.1, 0.05, 1.2));
  const Scene scene = makeScene(camera, truth, 60);
  ASSERT_GE(scene.points.size(), 30u);

  const optimization::G2oOptimizer optimizer;
  const optimization::PoseOutcome outcome =
      optimizer.refinePose(camera, truth, toPoseObservations(scene, scene.pixels));

  const std::optional<utils::Mat4> refined = poseOf(outcome);
  ASSERT_TRUE(refined.has_value()) << poseErrorText(outcome);
  // 无噪声且初值即真值：优化不该把位姿推开。
  EXPECT_LT(translationError(truth, *refined), 1e-9);
  EXPECT_LT(rotationError(truth, *refined), 1e-9);
}

TEST(RefinePose, RejectsNonRigidInitialPose) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  utils::Mat4 broken = utils::identityTransform();
  broken(0, 0) = 2.0;  // 缩放矩阵不是刚体变换

  const std::vector<optimization::PoseObservation> observations{
      {Eigen::Vector3d(0.0, 0.0, 2.0), Eigen::Vector2d(318.6, 255.3)},
      {Eigen::Vector3d(0.3, 0.1, 2.2), Eigen::Vector2d(390.0, 270.0)},
      {Eigen::Vector3d(-0.2, 0.2, 1.9), Eigen::Vector2d(260.0, 300.0)},
  };

  const optimization::G2oOptimizer optimizer;
  const optimization::PoseOutcome outcome = optimizer.refinePose(camera, broken, observations);

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidInput);
}

TEST(RefinePose, RejectsTooFewObservations) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0));
  const std::vector<optimization::PoseObservation> observations{
      {Eigen::Vector3d(0.0, 0.0, 2.0), Eigen::Vector2d(318.6, 255.3)},
      {Eigen::Vector3d(0.3, 0.1, 2.2), Eigen::Vector2d(390.0, 270.0)},
  };

  const optimization::G2oOptimizer optimizer;
  const optimization::PoseOutcome outcome = optimizer.refinePose(camera, pose, observations);

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kTooFewObservations);
}

TEST(RefinePose, SkipsPointsBehindCamera) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0));

  // 三个在身后（z 为负）的点全部会被筛掉，只剩一条有效观测。
  const std::vector<optimization::PoseObservation> observations{
      {Eigen::Vector3d(0.0, 0.0, 2.0), Eigen::Vector2d(318.6, 255.3)},
      {Eigen::Vector3d(0.3, 0.1, -2.2), Eigen::Vector2d(390.0, 270.0)},
      {Eigen::Vector3d(-0.2, 0.2, -1.9), Eigen::Vector2d(260.0, 300.0)},
  };

  const optimization::G2oOptimizer optimizer;
  const optimization::PoseOutcome outcome = optimizer.refinePose(camera, pose, observations);

  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kTooFewObservations);
}

}  // namespace sfc_slam::test
