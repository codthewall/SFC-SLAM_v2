/**
 * @file test_optimizer_prior.cpp
 * @brief 单帧位姿软先验（PosePrior）的验收：拉回、强度、非法 σ。
 *
 * 为什么单独开文件而不是塞进 test_optimizer.cpp：那个文件已经接近 R-012 的
 * 400 行上限，而先验是独立的一块行为（和「配置校验 / 纯 PnP 精化」不同主题）。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <optional>
#include <vector>

#include "camera/camera.h"
#include "camera/pinhole_rgbd_camera.h"
#include "optimization/g2o_optimizer.h"
#include "optimization/optimizer.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

/// 把场景打包成 refinePose 需要的观测。
std::vector<optimization::PoseObservation> toObservations(const Scene& scene) {
  std::vector<optimization::PoseObservation> observations;
  observations.reserve(scene.points.size());
  for (std::size_t index = 0; index < scene.points.size(); ++index) {
    observations.push_back(optimization::PoseObservation{scene.points[index], scene.pixels[index]});
  }
  return observations;
}

/// 先验在 x 方向偏出 distance 米，其余不变。
optimization::PosePrior makePrior(const utils::Mat4& pose, double distance, double sigmaMeters,
                                 double sigmaDegrees = 1.0) {
  optimization::PosePrior prior;
  prior.pose = utils::makeTransform(pose.block<3, 3>(0, 0), pose.block<3, 1>(0, 3) +
                                                                   Eigen::Vector3d(distance, 0, 0));
  prior.translationSigmaMeters = sigmaMeters;
  prior.rotationSigmaDeg = sigmaDegrees;
  return prior;
}

/// 取解出来的位姿平移。
Eigen::Vector3d translationOf(const optimization::PoseOutcome& outcome) {
  return std::get<utils::Mat4>(outcome).block<3, 1>(0, 3);
}

}  // namespace

// ---------------------------------------------------------------------------
// 先验确实起作用：把解从「只信观测」拉向预测，拉多少由 σ 决定
// ---------------------------------------------------------------------------

TEST(OptimizerPrior, TighterSigmaPullsTheSolutionCloserToThePrediction) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.05, -0.03, 0.06, Eigen::Vector3d(0.1, -0.05, 0.2));
  const Scene scene = makeScene(camera, truth, 80);
  const optimization::G2oOptimizer optimizer;
  const std::vector<optimization::PoseObservation> observations = toObservations(scene);

  // 观测很干净（80 个点、约 2.7e5 的像素信息），所以 3 cm 的先验几乎不起作用，
  // 先验要压到毫米级才拉得动。这里用三级 σ 验证单调性，而不是钉死某个数。
  const double loose = translationOf(
      optimizer.refinePose(camera, truth, observations, makePrior(truth, 0.10, 10.0))).x();
  const double medium = translationOf(
      optimizer.refinePose(camera, truth, observations, makePrior(truth, 0.10, 1e-3))).x();
  const double tight = translationOf(
      optimizer.refinePose(camera, truth, observations, makePrior(truth, 0.10, 1e-4))).x();

  const double truthX = truth(0, 3);
  EXPECT_NEAR(loose, truthX, 2e-3);  // σ=10 m 的先验不该动解
  EXPECT_GT(tight, medium);          // σ 越小解应越靠近预测
  EXPECT_GT(medium, loose);          // σ 越小解应越靠近预测
  EXPECT_GT(tight, truthX + 0.02);   // 极紧的先验应把解拉出 2 cm 以上
}

TEST(OptimizerPrior, TightPriorAlmostFollowsThePrediction) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d(0.0, 0.0, 0.0));
  const Scene scene = makeScene(camera, truth, 80);
  const optimization::G2oOptimizer optimizer;

  // σ=1e-5 m（10 µm）时先验信息比观测强两个数量级，解应几乎等于预测。
  const optimization::PoseOutcome outcome = optimizer.refinePose(
      camera, truth, toObservations(scene), makePrior(truth, 0.10, 1e-5));
  ASSERT_TRUE(std::holds_alternative<utils::Mat4>(outcome));
  EXPECT_NEAR(translationOf(outcome).x(), 0.10, 0.01);  // σ 极小时位姿应几乎等于预测
}

// ---------------------------------------------------------------------------
// 非法 σ：必须明确报错，不能静默把信息矩阵写成 inf
// ---------------------------------------------------------------------------

TEST(OptimizerPrior, RejectsZeroTranslationSigma) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Scene scene = makeScene(camera, pose, 40);
  const optimization::G2oOptimizer optimizer;

  const optimization::PoseOutcome outcome =
      optimizer.refinePose(camera, pose, toObservations(scene), makePrior(pose, 0.05, 0.0));
  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidConfig);
}

TEST(OptimizerPrior, RejectsNegativeRotationSigma) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Scene scene = makeScene(camera, pose, 40);
  const optimization::G2oOptimizer optimizer;

  optimization::PosePrior prior = makePrior(pose, 0.05, 0.02);
  prior.rotationSigmaDeg = -1.0;
  const optimization::PoseOutcome outcome =
      optimizer.refinePose(camera, pose, toObservations(scene), prior);
  ASSERT_TRUE(std::holds_alternative<optimization::OptimizationError>(outcome));
  EXPECT_EQ(std::get<optimization::OptimizationError>(outcome).code,
            optimization::OptimizationErrorCode::kInvalidConfig);
}

}  // namespace sfc_slam::test
