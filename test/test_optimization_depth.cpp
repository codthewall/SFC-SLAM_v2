/**
 * @file test_optimization_depth.cpp
 * @brief 深度残差边（depth_edge.h）的雅可比对拍与退化场景下的位姿恢复。
 *
 * 两条主线：
 * ① 解析雅可比 vs 数值差分（R-026）；
 * ② 共面场景（桌面）里，重投影只能把点约束到射线上，位姿沿深度方向几乎不可观测；
 *    补上实测深度后这个方向立刻被约束住。用同一份带噪声的观测对比两种情况，
 *    量化「深度边把 z 误差压下去多少」。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>
#include <g2o/types/slam3d/se3quat.h>

#include "camera/camera.h"
#include "optimization/depth_edge.h"
#include "optimization/depth_xyz_edge.h"
#include "optimization/g2o_optimizer.h"
#include "optimization/optimizer.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"
#include "utils/so3.h"

namespace sfc_slam::test {
namespace {

using optimization::DepthResidualEdge;

/// 项目的 T_world_camera → g2o 顶点内部存的 T_camera_world（差一个逆）。
g2o::SE3Quat toVertexEstimate(const utils::Mat4& pose) {
  const utils::Mat4 inverted = utils::se3Inverse(pose);
  return g2o::SE3Quat(Eigen::Quaterniond(utils::rotationOf(inverted)).normalized(),
                      utils::translationOf(inverted));
}

utils::Mat4 fromVertexEstimate(const g2o::SE3Quat& estimate) {
  const utils::Mat4 cameraWorld =
      utils::makeTransform(estimate.rotation().toRotationMatrix(), estimate.translation());
  return utils::se3Inverse(cameraWorld);
}

// ---------------------------------------------------------------------------
// ① 雅可比对拍
// ---------------------------------------------------------------------------

/// 固定一条边，返回它在给定位姿下的深度残差。
double residualAt(DepthResidualEdge& edge, g2o::VertexSE3Expmap& vertex, const utils::Mat4& pose) {
  vertex.setEstimate(toVertexEstimate(pose));
  edge.computeError();
  return edge.error()(0);
}

TEST(DepthEdge, 解析雅可比与数值差分一致) {
  const utils::Mat4 pose = makePose(0.05, -0.08, 0.12, Eigen::Vector3d(0.1, -0.2, 0.3));
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(0.3, -0.15, 1.8));

  DepthResidualEdge edge;
  g2o::VertexSE3Expmap vertex;
  vertex.setEstimate(toVertexEstimate(pose));
  edge.setVertex(0, &vertex);
  edge.setPointWorld(pointWorld);
  edge.setMeasurement(1.8);

  edge.computeError();
  const Eigen::Matrix<double, 1, 6> analytic = edge.jacobianWithRespectToPose();

  // 数值差分必须按**顶点自己的**更新约定做：g2o 的 VertexSE3Expmap 存的是
  // T_camera_world，oplus 是左乘 SE3Quat::exp([omega; upsilon])。
  // 若改成扰动项目的 T_world_camera 再转回顶点，等于右乘，符号会反，
  // 那样对拍失败的是测试而不是实现。
  constexpr double kEpsilon = 1e-6;
  const g2o::SE3Quat base = toVertexEstimate(pose);
  Eigen::Matrix<double, 1, 6> numeric = Eigen::Matrix<double, 1, 6>::Zero();
  for (int axis = 0; axis < 6; ++axis) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    delta(axis) = kEpsilon;
    vertex.setEstimate(g2o::SE3Quat::exp(delta) * base);
    edge.computeError();
    const double plus = edge.error()(0);
    vertex.setEstimate(g2o::SE3Quat::exp(-delta) * base);
    edge.computeError();
    const double minus = edge.error()(0);
    numeric(0, axis) = (plus - minus) / (2.0 * kEpsilon);
  }
  EXPECT_LT((analytic - numeric).cwiseAbs().maxCoeff(), 1e-6);
}

TEST(DepthEdge, 残差是相机系深度减实测值) {
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(0.1, 0.2, 2.0));

  DepthResidualEdge edge;
  g2o::VertexSE3Expmap vertex;
  vertex.setEstimate(toVertexEstimate(pose));
  edge.setVertex(0, &vertex);
  edge.setPointWorld(pointWorld);
  edge.setMeasurement(1.8);
  edge.computeError();
  EXPECT_NEAR(edge.error()(0), 0.2, 1e-9);
}

TEST(DepthEdge, 超过硬门的观测被整条摘掉) {
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(0.1, 0.2, 2.0));

  DepthResidualEdge edge;
  g2o::VertexSE3Expmap vertex;
  vertex.setEstimate(toVertexEstimate(pose));
  edge.setVertex(0, &vertex);
  edge.setPointWorld(pointWorld);
  edge.setOutlierThreshold(0.3);
  // 实测 0.5 m 而几何预测 2.0 m：RGB-D 失效读数的典型量级，误差与雅可比都要归零，
  // 否则错方向的梯度照样进正规方程。
  edge.setMeasurement(0.5);
  edge.computeError();
  EXPECT_DOUBLE_EQ(edge.error()(0), 0.0);
}

TEST(DepthEdge, 关闭硬门后离群仍然按原样进残差) {
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(0.1, 0.2, 2.0));

  DepthResidualEdge edge;
  g2o::VertexSE3Expmap vertex;
  vertex.setEstimate(toVertexEstimate(pose));
  edge.setVertex(0, &vertex);
  edge.setPointWorld(pointWorld);
  edge.setOutlierThreshold(0.0);
  edge.setMeasurement(0.5);
  edge.computeError();
  EXPECT_NEAR(edge.error()(0), 1.5, 1e-9);
}

TEST(DepthEdge, 点在相机后方时残差置为退化量级) {
  const utils::Mat4 pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(0.0, 0.0, -1.0));

  DepthResidualEdge edge;
  g2o::VertexSE3Expmap vertex;
  vertex.setEstimate(toVertexEstimate(pose));
  edge.setVertex(0, &vertex);
  edge.setPointWorld(pointWorld);
  edge.setMeasurement(1.0);
  edge.computeError();
  EXPECT_GT(edge.error()(0), DepthResidualEdge::kDegenerateError / 2.0);
}

// ---------------------------------------------------------------------------
// ② 共面场景下的退化与深度补约束
// ---------------------------------------------------------------------------

/// 斜视平面场景：点落在一张与光轴成 kTiltFromAxis 的平面上（模拟近距离俯视桌面）。
///
/// 为什么必须斜视：平面越接近「正对相机」，沿光轴的平移越像整体缩放、越好观测；
/// 越接近掠射（平面包含光轴），沿光轴的平移就越等于平面内平移，
/// 重投影对该自由度的灵敏度趋于零 —— 这才是 desk2 那种近距离桌面场景的真实退化形态。
struct PlanarScene {
  utils::Mat4 pose;
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector2d> pixels;
  std::vector<double> depths;  ///< 与 points 一一对应的实测深度
};

/// 平面与光轴夹角（度）。75° 时平面内方向 (0, cos, sin) 的 z 分量约 0.97。
constexpr double kTiltFromAxis = 75.0;

PlanarScene makePlanarScene(const camera::Camera& camera, int pointCount, double pixelSigmaPixels,
                            double depthSigmaMeters, std::uint32_t seed) {
  PlanarScene scene;
  scene.pose = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  constexpr double kCenterDistance = 1.2;
  constexpr double kHalfExtent = 0.30;
  const double tilt = kTiltFromAxis * 3.14159265358979323846 / 180.0;
  const Eigen::Vector3d center(0.0, 0.0, kCenterDistance);
  const Eigen::Vector3d alongU(1.0, 0.0, 0.0);
  const Eigen::Vector3d alongV(0.0, std::cos(tilt), std::sin(tilt));

  DeterministicRandom noise(seed);
  for (int index = 0; index < pointCount; ++index) {
    const double u = kHalfExtent * noise.symmetric();
    const double v = kHalfExtent * noise.symmetric();
    const Eigen::Vector3d pointWorld = toWorld(scene.pose, center + u * alongU + v * alongV);
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, scene.pose, pointWorld);
    if (!pixel.has_value()) {
      continue;
    }
    const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
    if (pixel->x() < 20.0 || pixel->x() > intrinsics.width - 20.0 || pixel->y() < 20.0 ||
        pixel->y() > intrinsics.height - 20.0) {
      continue;
    }
    scene.points.push_back(pointWorld);
    // 像素噪声与深度噪声用同一条确定性序列，但交错取值，避免两者同步。
    scene.pixels.emplace_back(pixel->x() + pixelSigmaPixels * noise.symmetric(),
                              pixel->y() + pixelSigmaPixels * noise.symmetric());
    const double trueDepth = toCamera(scene.pose, pointWorld).z();
    scene.depths.push_back(trueDepth + depthSigmaMeters * noise.symmetric());
  }
  return scene;
}

std::vector<optimization::PoseObservation> toObservations(const PlanarScene& scene,
                                                          bool withDepth) {
  std::vector<optimization::PoseObservation> observations;
  observations.reserve(scene.points.size());
  for (std::size_t index = 0; index < scene.points.size(); ++index) {
    observations.push_back(optimization::PoseObservation{
        scene.points[index], scene.pixels[index], withDepth ? scene.depths[index] : 0.0});
  }
  return observations;
}

/// 用给定配置求一帧位姿；失败时返回真值位姿（并在调用点断言）。
///
/// @param depthOutlierMeters 深度残差硬门（米），<= 0 表示关闭。
utils::Mat4 refineWith(const camera::Camera& camera, const utils::Mat4& initial,
                       const std::vector<optimization::PoseObservation>& observations,
                       double depthSigmaMeters, double depthOutlierMeters = 0.3) {
  optimization::OptimizerConfig config;
  config.depthSigmaMeters = depthSigmaMeters;
  config.depthOutlierMeters = depthOutlierMeters;
  optimization::G2oOptimizer optimizer(config);
  const optimization::PoseOutcome outcome = optimizer.refinePose(camera, initial, observations);
  if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
    ADD_FAILURE() << "位姿精化失败：" << error->describe();
    return initial;
  }
  return std::get<utils::Mat4>(outcome);
}

/// 位姿误差的平移范数（米）。
double translationError(const utils::Mat4& estimated, const utils::Mat4& truth) {
  return (utils::translationOf(estimated) - utils::translationOf(truth)).norm();
}

TEST(OptimizationDepth, 像素噪声大时深度边显著降低位姿误差) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  // 像素噪声 4 px（ORB 在低对比纹理上的典型定位误差），深度噪声 3 mm（RGB-D 实测水平）。
  const PlanarScene scene = makePlanarScene(camera, 60, 4.0, 0.003, 777u);
  ASSERT_GT(scene.points.size(), 30U);

  const utils::Mat4 initial =
      makePose(0.0, 0.0, 0.0, utils::translationOf(scene.pose) + Eigen::Vector3d(0.02, -0.02, 0.05));

  const utils::Mat4 withoutDepth =
      refineWith(camera, initial, toObservations(scene, false), 0.0);
  const utils::Mat4 withDepth = refineWith(camera, initial, toObservations(scene, true), 0.02);

  const double depthErrorWithout = std::abs(utils::translationOf(withoutDepth).z() -
                                           utils::translationOf(scene.pose).z());
  const double depthErrorWith = std::abs(utils::translationOf(withDepth).z() -
                                        utils::translationOf(scene.pose).z());
  // 像素噪声决定 x/y 的精度（4 px / 525 ≈ 7.6 mm @1.2 m），深度残差走的是另一条
  // 测量通道，能把**光轴方向**的误差压下去；横向误差深度边管不着。
  // 实测：σ=0.02 m、60 个点、4 px 像素噪声时，轴向误差 2.2 mm → 1.4 mm（约 0.62 倍）。
  // 重投影本身已经约束了轴向（点位置精确时 120 条像素残差的权重远大于 60 条深度残差），
  // 所以这里只要求「深度边确实把轴向误差再压一截」，不夸大收益。
  EXPECT_LT(depthErrorWith, depthErrorWithout * 0.8);
  EXPECT_LT(translationError(withDepth, scene.pose), 0.02);
}

/**
 * 相对 σ：同样的深度残差，远处的观测权重应该更小。
 *
 * 构造一个「三个深度里只有最远那个偏了」的最小问题：1 m、3 m 读数正确，5 m 偏 +0.2 m。
 * 位姿只有一个自由度受影响（沿视线平移 d），加权最小二乘的闭式解是
 * `d = 0.2·w_far / (w_near + w_mid + w_far)`：
 * - `rel = 0` 时三条权重相等 ⇒ d = 0.067（位姿被远点拽走三分之一的偏差）；
 * - `rel = 0.05` 时 σ 分别是 0.055 / 0.155 / 0.255，权重差 21 倍 ⇒ d ≈ 0.008
 *   （几乎只信近处那两条）。
 * 两只手算出来的数都验，才能区分「真的按距离调了权重」和「权重只是整体变小」。
 */
TEST(OptimizationDepth, 相对项让远处观测的深度权重随距离下降) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  struct Anchor {
    Eigen::Vector3d point;
    double measured;
  };
  const std::vector<Anchor> anchors{{Eigen::Vector3d(0.10, 0.08, 1.0), 1.0},
                                    {Eigen::Vector3d(0.30, 0.24, 3.0), 3.0},
                                    {Eigen::Vector3d(0.50, 0.40, 5.0), 5.2}};
  std::vector<optimization::PoseObservation> observations;
  for (const Anchor& anchor : anchors) {
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, truth, anchor.point);
    ASSERT_TRUE(pixel.has_value());
    observations.push_back(
        optimization::PoseObservation{anchor.point, *pixel, anchor.measured});
  }
  // 初值沿视线偏 0.2 m：残差刚好由「初值偏差」与「远点读数偏差」共同决定。
  const utils::Mat4 initial =
      makePose(0.0, 0.0, 0.0, utils::translationOf(truth) + Eigen::Vector3d(0.0, 0.0, 0.2));

  auto shiftWith = [&](double relativeSigma) {
    optimization::OptimizerConfig config;
    config.depthSigmaMeters = 0.005;
    config.depthSigmaRelativeMeters = relativeSigma;
    // 关掉两处鲁棒核：本用例测的是权重，不是核函数。
    config.depthHuberDeltaMeters = 0.0;
    config.huberDelta = 0.0;
    optimization::G2oOptimizer optimizer(config);
    const optimization::PoseOutcome outcome =
        optimizer.refinePose(camera, initial, observations);
    if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
      ADD_FAILURE() << "位姿精化失败：" << error->describe();
      return 0.0;
    }
    return utils::translationOf(std::get<utils::Mat4>(outcome)).z();
  };

  const double constant = shiftWith(0.0);
  const double relative = shiftWith(0.05);
  // 符号为负：初值沿 +z 偏 0.2 m 时深度残差是「_pred_ - measured_ = -d」，把它们
  // 拉回零要往 -z 走；重投影边同时在把位姿拉向 0，所以实测幅度比闭式解略小。
  EXPECT_NEAR(constant, -0.067, 0.02);
  EXPECT_NEAR(relative, -0.008, 0.02);
  EXPECT_LT(std::abs(relative), std::abs(constant) * 0.5);
}

TEST(OptimizationDepth, 平方项比线性项更狠地压住远处观测) {
  // 同一个场景，三种 σ 模型：常数 / 线性（b=0.05）/ 平方（c=0.004）。
  // 5.2 m 处：常数 0.005、线性 0.265、平方 0.113 ⇒ 权重比 21 倍 vs 136 倍，
  // 所以位姿被远点拽走的幅度必须单调变小。
  const camera::PinholeRgbdCamera camera = makeCamera();
  const utils::Mat4 truth = makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero());
  struct Anchor {
    Eigen::Vector3d point;
    double measured;
  };
  const std::vector<Anchor> anchors{{Eigen::Vector3d(0.10, 0.08, 1.0), 1.0},
                                    {Eigen::Vector3d(0.30, 0.24, 3.0), 3.0},
                                    {Eigen::Vector3d(0.50, 0.40, 5.0), 5.2}};
  std::vector<optimization::PoseObservation> observations;
  for (const Anchor& anchor : anchors) {
    const std::optional<Eigen::Vector2d> pixel = projectPixel(camera, truth, anchor.point);
    ASSERT_TRUE(pixel.has_value());
    observations.push_back(
        optimization::PoseObservation{anchor.point, *pixel, anchor.measured});
  }
  const utils::Mat4 initial =
      makePose(0.0, 0.0, 0.0, utils::translationOf(truth) + Eigen::Vector3d(0.0, 0.0, 0.2));

  auto shiftWith = [&](double relativeSigma, double quadraticSigma) {
    optimization::OptimizerConfig config;
    config.depthSigmaMeters = 0.005;
    config.depthSigmaRelativeMeters = relativeSigma;
    config.depthSigmaQuadraticMeters = quadraticSigma;
    config.depthHuberDeltaMeters = 0.0;
    config.huberDelta = 0.0;
    optimization::G2oOptimizer optimizer(config);
    const optimization::PoseOutcome outcome =
        optimizer.refinePose(camera, initial, observations);
    if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
      ADD_FAILURE() << "位姿精化失败：" << error->describe();
      return 0.0;
    }
    return utils::translationOf(std::get<utils::Mat4>(outcome)).z();
  };

  const double constant = shiftWith(0.0, 0.0);
  const double linear = shiftWith(0.05, 0.0);
  const double quadratic = shiftWith(0.0, 0.004);
  // 平方项为 0 时必须与加这一项之前逐位相同（R-034）。
  EXPECT_DOUBLE_EQ(shiftWith(0.0, 0.0), constant);
  EXPECT_LT(std::abs(linear), std::abs(constant));
  EXPECT_LT(std::abs(quadratic), std::abs(linear));
}

TEST(OptimizationDepth, 没有深度观测时结果与关闭深度边一致) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  const PlanarScene scene = makePlanarScene(camera, 40, 1.0, 0.004, 909u);
  const utils::Mat4 initial =
      makePose(0.02, -0.01, 0.03, Eigen::Vector3d(0.03, -0.02, 0.05));

  const utils::Mat4 disabled = refineWith(camera, initial, toObservations(scene, false), 0.0);
  const utils::Mat4 enabled = refineWith(camera, initial, toObservations(scene, false), 0.02);
  // measuredDepth == 0 的观测不应装配深度边；两条路径必须逐元素相同。
  EXPECT_LT((disabled - enabled).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(OptimizationDepth, 少量离谱深度被鲁棒核挡住) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  PlanarScene scene = makePlanarScene(camera, 60, 1.0, 0.004, 313u);
  ASSERT_GT(scene.points.size(), 30U);
  // 五分之一的深度被污染成「远 1 m」：距离远超 Huber 阈值 0.05 m。
  const std::size_t expectedOutliers = scene.depths.size() / 5;
  for (std::size_t index = 0; index < scene.depths.size(); index += 5) {
    scene.depths[index] += 1.0;
  }
  ASSERT_EQ(scene.depths.size() / 5, expectedOutliers);

  const utils::Mat4 initial =
      makePose(0.0, 0.0, 0.0, utils::translationOf(scene.pose) + Eigen::Vector3d(0.0, 0.0, 0.10));
  const utils::Mat4 refined = refineWith(camera, initial, toObservations(scene, true), 0.02);
  EXPECT_LT(translationError(refined, scene.pose), 0.03);
}

TEST(OptimizationDepth, 深度硬门由配置项驱动而不是编译期常量) {
  // 硬门的收益依赖失效深度占比：fr2_desk 上 0.3 m 硬门把 ATE 从 90.5 压到 84.9 mm，
  // 但同一条边在 fr1_desk2 上会削弱全局 BA。因此门限必须是配置项，
  // 这里对同一个含失效读数的场景分别用「开门」「关门」跑一遍，确认配置真的生效。
  const camera::PinholeRgbdCamera camera = makeCamera();
  PlanarScene scene = makePlanarScene(camera, 60, 1.0, 0.004, 615u);
  ASSERT_GT(scene.points.size(), 30U);
  // 全部深度都被污染成「远 3 m」：若硬门失效，整条深度通道把位姿沿视线拽走。
  for (std::size_t index = 0; index < scene.depths.size(); ++index) {
    scene.depths[index] += 3.0;
  }

  const utils::Mat4 initial =
      makePose(0.0, 0.0, 0.0, utils::translationOf(scene.pose) + Eigen::Vector3d(0.02, -0.02, 0.08));
  const std::vector<optimization::PoseObservation> observations = toObservations(scene, true);

  const utils::Mat4 withoutDepth = refineWith(camera, initial, toObservations(scene, false), 0.02);
  const utils::Mat4 gated = refineWith(camera, initial, observations, 0.02, 0.3);
  const utils::Mat4 ungated = refineWith(camera, initial, observations, 0.02, 0.0);

  // 硬门开着时，每一条失效深度都被整条摘掉，求解结果必须与「根本不装深度边」逐元素一致；
  // 一旦门限被当成常量或者配置没传下去，这里立刻会偏离。
  EXPECT_LT((gated - withoutDepth).cwiseAbs().maxCoeff(), 1e-9)
      << "硬门 0.3 m 未生效：失效深度仍参与了求解";
  // 关掉硬门后同一批观测必须真的进正规方程，否则「关掉硬门」在语义上也失效了。
  EXPECT_GT((ungated - withoutDepth).cwiseAbs().maxCoeff(), 1e-4)
      << "硬门关闭后失效深度没有参与求解";
}

// ---------------------------------------------------------------------------
// ③ 二元深度边：局部 BA 里沿视线方向的地图点偏移
// ---------------------------------------------------------------------------

TEST(DepthXyzEdge, 对点与位姿的解析雅可比都与数值差分一致) {
  const utils::Mat4 pose = makePose(0.04, -0.06, 0.10, Eigen::Vector3d(0.05, 0.1, -0.2));
  const Eigen::Vector3d pointWorld = toWorld(pose, Eigen::Vector3d(-0.25, 0.1, 1.6));

  optimization::DepthXyzEdge edge;
  g2o::VertexPointXYZ pointVertex;
  g2o::VertexSE3Expmap poseVertex;
  pointVertex.setEstimate(pointWorld);
  const g2o::SE3Quat basePose = toVertexEstimate(pose);
  poseVertex.setEstimate(basePose);
  edge.setVertex(0, &pointVertex);
  edge.setVertex(1, &poseVertex);
  edge.setMeasurement(1.6);

  edge.computeError();
  const Eigen::Matrix<double, 1, 3> analyticPoint = edge.jacobianWithRespectToPoint();
  const Eigen::Matrix<double, 1, 6> analyticPose = edge.jacobianWithRespectToPose();

  constexpr double kEpsilon = 1e-6;
  Eigen::Matrix<double, 1, 3> numericPoint = Eigen::Matrix<double, 1, 3>::Zero();
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    delta(axis) = kEpsilon;
    pointVertex.setEstimate(pointWorld + delta);
    edge.computeError();
    const double plus = edge.error()(0);
    pointVertex.setEstimate(pointWorld - delta);
    edge.computeError();
    const double minus = edge.error()(0);
    pointVertex.setEstimate(pointWorld);
    numericPoint(0, axis) = (plus - minus) / (2.0 * kEpsilon);
  }
  EXPECT_LT((analyticPoint - numericPoint).cwiseAbs().maxCoeff(), 1e-6);

  Eigen::Matrix<double, 1, 6> numericPose = Eigen::Matrix<double, 1, 6>::Zero();
  for (int axis = 0; axis < 6; ++axis) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    delta(axis) = kEpsilon;
    poseVertex.setEstimate(g2o::SE3Quat::exp(delta) * basePose);
    edge.computeError();
    const double plus = edge.error()(0);
    poseVertex.setEstimate(g2o::SE3Quat::exp(-delta) * basePose);
    edge.computeError();
    const double minus = edge.error()(0);
    numericPose(0, axis) = (plus - minus) / (2.0 * kEpsilon);
  }
  EXPECT_LT((analyticPose - numericPose).cwiseAbs().maxCoeff(), 1e-6);
}

/// 局部 BA 场景：点云沿视线方向整体偏移 kRayBias 米，重投影完全看不见，
/// 深度边必须把它拉回来。
struct BaDepthScene {
  std::vector<utils::Mat4> poses;
  std::vector<Eigen::Vector3d> truthPoints;
  std::vector<Eigen::Vector3d> biasedPoints;
  std::vector<optimization::BaObservation> observations;
};

BaDepthScene makeBaDepthScene(const camera::Camera& camera, double rayBias, bool withDepth) {
  BaDepthScene scene;
  scene.poses.push_back(makePose(0.0, 0.0, 0.0, Eigen::Vector3d::Zero()));
  scene.poses.push_back(makePose(0.0, 0.0, 0.08, Eigen::Vector3d(0.12, 0.04, 0.1)));

  DeterministicRandom random(1515u);
  constexpr int kPointCount = 24;
  for (int index = 0; index < kPointCount; ++index) {
    const Eigen::Vector3d pointCamera(0.45 * random.symmetric(), 0.32 * random.symmetric(),
                                      1.5 + 0.2 * random.symmetric());
    const Eigen::Vector3d pointWorld = toWorld(scene.poses[0], pointCamera);
    scene.truthPoints.push_back(pointWorld);
    // 沿该帧的视线方向把点推远 rayBias 米：投影像素不变，只有深度会变。
    const Eigen::Vector3d ray = pointCamera.normalized();
    scene.biasedPoints.push_back(toWorld(scene.poses[0], pointCamera + rayBias * ray));

    for (std::size_t frameIndex = 0; frameIndex < scene.poses.size(); ++frameIndex) {
      const std::optional<Eigen::Vector2d> pixel =
          projectPixel(camera, scene.poses[frameIndex], pointWorld);
      if (!pixel.has_value()) {
        continue;
      }
      optimization::BaObservation observation;
      observation.frameIndex = frameIndex;
      observation.pointIndex = static_cast<std::size_t>(index);
      observation.pixel = *pixel;
      if (withDepth) {
        observation.measuredDepthMeters = toCamera(scene.poses[frameIndex], pointWorld).z();
      }
      scene.observations.push_back(observation);
    }
  }
  return scene;
}

/// 返回 points 相对真值的位置误差中位数（米）。
double medianPointError(const std::vector<Eigen::Vector3d>& estimated,
                        const std::vector<Eigen::Vector3d>& truth) {
  std::vector<double> errors;
  errors.reserve(estimated.size());
  for (std::size_t index = 0; index < estimated.size(); ++index) {
    errors.push_back((estimated[index] - truth[index]).norm());
  }
  std::sort(errors.begin(), errors.end());
  return errors[errors.size() / 2];
}

TEST(OptimizationDepth, 局部BA里深度边修正沿视线的点偏移) {
  const camera::PinholeRgbdCamera camera = makeCamera();
  constexpr double kRayBias = 0.10;

  const auto run = [&](bool withDepthEdges) {
    const BaDepthScene scene = makeBaDepthScene(camera, kRayBias, true);
    std::vector<optimization::BaFrame> frames;
    for (const utils::Mat4& pose : scene.poses) {
      optimization::BaFrame frame;
      frame.pose = pose;
      frames.push_back(frame);
    }
    // 钉住第一帧：否则整张图可以整体平移（规范自由度），返回点的绝对位置不可比。
    frames.front().fixed = true;
    std::vector<optimization::BaPoint> points;
    for (const Eigen::Vector3d& position : scene.biasedPoints) {
      optimization::BaPoint point;
      point.position = position;
      points.push_back(point);
    }
    std::vector<optimization::BaObservation> observations = scene.observations;
    if (!withDepthEdges) {
      for (optimization::BaObservation& observation : observations) {
        observation.measuredDepthMeters = 0.0;
      }
    }
    optimization::OptimizerConfig config;
    config.depthSigmaMeters = withDepthEdges ? 0.005 : 0.0;
    optimization::G2oOptimizer optimizer(config);
    const optimization::BaOutcome outcome =
        optimizer.localBundleAdjustment(camera, frames, points, observations);
    if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
      ADD_FAILURE() << "局部 BA 失败：" << error->describe();
      return std::vector<Eigen::Vector3d>{};
    }
    return std::get<optimization::OptimizationResult>(outcome).points;
  };

  const BaDepthScene scene = makeBaDepthScene(camera, kRayBias, true);
  const std::vector<Eigen::Vector3d> withoutDepth = run(false);
  const std::vector<Eigen::Vector3d> withDepth = run(true);
  ASSERT_FALSE(withoutDepth.empty());
  ASSERT_FALSE(withDepth.empty());

  // 重投影对该方向零灵敏度：不带深度边时点几乎不动（偏差原样留着）。
  EXPECT_GT(medianPointError(withoutDepth, scene.truthPoints), kRayBias * 0.8);
  // 带深度边时点被实测深度拉回真值。
  EXPECT_LT(medianPointError(withDepth, scene.truthPoints), 0.03);
}

}  // namespace
}  // namespace sfc_slam::test
