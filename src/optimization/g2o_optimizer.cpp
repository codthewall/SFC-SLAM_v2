/**
 * @file g2o_optimizer.cpp
 * @brief g2o LM 后端实现：图装配、求解循环、结果读回。
 *
 * LM 阻尼的连续性（重要）：
 * g2o 的 `SparseOptimizer::optimize()` 每次调用开头都会 `_algorithm->init()`，
 * 而 `OptimizationAlgorithmLevenberg::init()` 会把当前 lambda 重置成
 * `_userLambdaInit`。如果为了「每轮检查 chi2 是否收敛」而反复调用 `optimize(1)`，
 * LM 的自适应阻尼就被清空，退化成固定阻尼的 Gauss-Newton。
 * 所以每次单步之前都把上一轮结束时的 `currentLambda()` 写回 `setUserLambdaInit()`，
 * 阻尼沿着迭代累积，同时又能逐轮读 chi2 判断收敛。
 */

#include "optimization/g2o_optimizer.h"

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <variant>

#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/se3quat.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

#include "optimization/reprojection_edge.h"

namespace sfc_slam::optimization {
namespace {

using BlockSolverType = g2o::BlockSolverX;
using LinearSolverType = g2o::LinearSolverEigen<BlockSolverType::PoseMatrixType>;

/// 每次尝试失败后把阻尼放大的上限次数，防止病态图把求解器拖死。
constexpr int kMaxTrialsAfterFailure = 10;

/// 归一化平面误差的有效性下限，与边缘保持一致。
constexpr double kMinimumDepth = ReprojectionEdge::kMinimumDepth;

/**
 * @brief 装配一套 LM 求解器，所有权交给调用方（随后转交给 SparseOptimizer）。
 *
 * 返回裸指针而不是 unique_ptr：`g2o::SparseOptimizer::setAlgorithm` 会接管所有权
 * 并在析构时 `delete` 它，代码里再看不出这一点。若外面还套一层 unique_ptr，
 * 就是一次 double free —— 这类问题在单测里表现为进程退出码异常，
 * 比崩溃在业务代码里更难定位，所以在函数注释和调用点都写明。
 *
 * @param lambda 本次求解的阻尼初值。
 */
g2o::OptimizationAlgorithmLevenberg* makeAlgorithm(double lambda) {
  auto linearSolver = std::make_unique<LinearSolverType>();
  auto blockSolver = std::make_unique<BlockSolverType>(std::move(linearSolver));
  auto* algorithm = new g2o::OptimizationAlgorithmLevenberg(std::move(blockSolver));
  algorithm->setUserLambdaInit(lambda);
  algorithm->setMaxTrialsAfterFailure(kMaxTrialsAfterFailure);
  return algorithm;
}

/**
 * @brief 项目位姿（T_world_camera）→ g2o 位姿顶点（T_camera_world）。
 *
 * **方向必须取逆。** 本项目约定 `X_w = T_world_camera * X_c`（见 utils/se3.h），
 * 而 g2o 的 `VertexSE3Expmap` 与重投影边的约定是
 * `Y_camera = R * X_world + t`，即存的是 `T_camera_world`。
 * 两者差一个逆，边界上就地转换，图内部一律用 g2o 的约定。
 *
 * 不转的后果不是崩溃，而是「优化跑完 80 轮、chi2 纹丝不动」——
 * 因为初值本身就等于把相机放到了完全错误的位置。
 */
g2o::SE3Quat toSe3Quat(const utils::Mat4& pose) {
  const utils::Mat4 inverted = utils::se3Inverse(pose);
  return g2o::SE3Quat(Eigen::Quaterniond(utils::rotationOf(inverted)).normalized(),
                      utils::translationOf(inverted));
}

/// g2o 位姿顶点（T_camera_world）→ 项目位姿（T_world_camera），同样取逆。
utils::Mat4 fromSe3Quat(const g2o::SE3Quat& pose) {
  const utils::Mat4 cameraWorld =
      utils::makeTransform(pose.rotation().toRotationMatrix(), pose.translation());
  return utils::se3Inverse(cameraWorld);
}

/**
 * @brief 去畸变后的归一化观测，无效像素返回空。
 *
 * 像素 → 归一化坐标这一步刻意放在优化器内部（见 optimizer.h 头注释）。
 */
std::optional<Eigen::Vector2d> normalizedMeasurement(const camera::Camera& camera,
                                                    const Eigen::Vector2d& pixel) {
  const std::optional<camera::Point3> ray = camera.unproject(pixel);
  if (!ray.has_value()) {
    return std::nullopt;
  }
  return Eigen::Vector2d(ray->x(), ray->y());
}

/// 信息矩阵：把归一化误差换算回像素量纲，chi2 因此是像素平方。
Eigen::Matrix2d pixelInformation(const camera::Camera& camera) {
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  Eigen::Matrix2d information = Eigen::Matrix2d::Zero();
  information(0, 0) = intrinsics.fx * intrinsics.fx;
  information(1, 1) = intrinsics.fy * intrinsics.fy;
  return information;
}

/**
 * @brief 判断给定位姿下某世界点的深度是否为正（在相机前方）。
 *
 * 注意方向：入参是项目的 `T_world_camera`，因此世界点要先用逆变换搬到相机系
 * （`X_c = R^T * (X_w - t)`）。若写成 `R * X_w + t`，等于把两个坐标系方向混用，
 * 结果会在大半个视野里给出相反的判断，而症状只是「优化的内点莫名变少」。
 */
bool isInFront(const utils::Mat4& pose, const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
  return pointCamera.z() > kMinimumDepth;
}

/**
 * @brief 逐轮推进 LM 并检测收敛。
 *
 * @return 实际迭代轮数；若最后一轮 chi2 的相对仍大于阈值，`converged` 置 false。
 */
struct RefineReport {
  int iterations = 0;
  bool converged = false;
};

RefineReport runLevenbergMarquardt(g2o::SparseOptimizer& optimizer,
                                   g2o::OptimizationAlgorithmLevenberg& algorithm,
                                   const OptimizerConfig& config) {
  RefineReport report;
  double previousChi2 = optimizer.activeChi2();
  double lambda = config.lambdaInitial;

  for (int iteration = 0; iteration < config.maxIterations; ++iteration) {
    algorithm.setUserLambdaInit(lambda);
    optimizer.optimize(1);
    ++report.iterations;

    const double currentChi2 = optimizer.activeChi2();
    const double denominator = previousChi2 > 0.0 ? previousChi2 : 1.0;
    const double relativeDrop = (previousChi2 - currentChi2) / denominator;

    // 阻尼跟随上一轮的结果，下一轮从这里继续（见文件头注释）。
    lambda = algorithm.currentLambda();

    if (currentChi2 > previousChi2) {
      // chi2 反涨说明这一步被拒绝，继续跑只是在浪费迭代。
      break;
    }
    previousChi2 = currentChi2;

    if (relativeDrop >= 0.0 && relativeDrop < config.convergenceThreshold) {
      report.converged = true;
      break;
    }
  }
  return report;
}

}  // namespace

G2oOptimizer::G2oOptimizer(OptimizerConfig config) : mConfig(config) {
  const std::string problem = validateConfig(mConfig);
  if (!problem.empty()) {
    throw std::invalid_argument(problem);
  }
}

PoseOutcome G2oOptimizer::refinePose(const camera::Camera& camera, const utils::Mat4& initialPose,
                                     const std::vector<PoseObservation>& observations) const {
  if (!utils::isRigidTransform(initialPose)) {
    return OptimizationError{OptimizationErrorCode::kInvalidInput, "位姿初值不是刚体变换"};
  }

  // 先把可用观测筛出来：去畸变失败、或落在相机后方的都不要进图。
  struct Prepared {
    Eigen::Vector3d pointWorld;
    Eigen::Vector2d normalized;
  };
  std::vector<Prepared> prepared;
  prepared.reserve(observations.size());
  for (const PoseObservation& observation : observations) {
    if (!isInFront(initialPose, observation.pointWorld)) {
      continue;
    }
    const std::optional<Eigen::Vector2d> normalized =
        normalizedMeasurement(camera, observation.pixel);
    if (!normalized.has_value()) {
      continue;
    }
    prepared.push_back(Prepared{observation.pointWorld, *normalized});
  }

  if (prepared.size() < 3) {
    return OptimizationError{OptimizationErrorCode::kTooFewObservations,
                             "有效观测不足 3 条，位姿不可约束（实际 " +
                                 std::to_string(prepared.size()) + " 条）"};
  }

  g2o::SparseOptimizer optimizer;
  optimizer.setVerbose(mConfig.verbose);
  auto* algorithm = makeAlgorithm(mConfig.lambdaInitial);
  optimizer.setAlgorithm(algorithm);

  auto* poseVertex = new g2o::VertexSE3Expmap();
  poseVertex->setId(0);
  poseVertex->setEstimate(toSe3Quat(initialPose));
  optimizer.addVertex(poseVertex);

  const Eigen::Matrix2d information = pixelInformation(camera);

  for (std::size_t index = 0; index < prepared.size(); ++index) {
    auto* pointVertex = new g2o::VertexPointXYZ();
    pointVertex->setId(static_cast<int>(index) + 1);
    pointVertex->setEstimate(prepared[index].pointWorld);
    // motion-only：地图点不参与优化。
    pointVertex->setFixed(true);
    optimizer.addVertex(pointVertex);

    auto* edge = new ReprojectionEdge();
    edge->setVertex(0, pointVertex);
    edge->setVertex(1, poseVertex);
    edge->setMeasurement(prepared[index].normalized);
    edge->setInformation(information);
    if (mConfig.huberDelta > 0.0) {
      // 鲁棒核的所有权归边自己：`OptimizableGraph::Edge::~Edge()` 会调
      // `release(_robustKernel)` 释放它。因此这里必须是独立 new 出来的实例，
      // 也绝不能由外部 unique_ptr 再管一次 —— 那会是 double free，
      // 表现为测试进程 0xC0000005 而调用栈里什么都看不到。
      auto* kernel = new g2o::RobustKernelHuber();
      kernel->setDelta(mConfig.huberDelta);
      edge->setRobustKernel(kernel);
    }
    optimizer.addEdge(edge);
  }

  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();
  runLevenbergMarquardt(optimizer, *algorithm, mConfig);

  return fromSe3Quat(poseVertex->estimate());
}

BaOutcome G2oOptimizer::localBundleAdjustment(
    const camera::Camera& camera, const std::vector<BaFrame>& frames,
    const std::vector<BaPoint>& points, const std::vector<BaObservation>& observations) const {
  if (frames.empty()) {
    return OptimizationError{OptimizationErrorCode::kInvalidInput, "BA 没有参与帧"};
  }
  if (points.empty()) {
    return OptimizationError{OptimizationErrorCode::kTooFewPoints, "BA 没有参与地图点"};
  }
  for (const BaFrame& frame : frames) {
    if (!utils::isRigidTransform(frame.pose)) {
      return OptimizationError{OptimizationErrorCode::kInvalidInput, "BA 输入的位姿不是刚体变换"};
    }
  }

  const Eigen::Matrix2d information = pixelInformation(camera);
  g2o::SparseOptimizer optimizer;
  optimizer.setVerbose(mConfig.verbose);
  auto* algorithm = makeAlgorithm(mConfig.lambdaInitial);
  optimizer.setAlgorithm(algorithm);

  std::vector<g2o::VertexSE3Expmap*> frameVertices;
  frameVertices.reserve(frames.size());
  for (std::size_t index = 0; index < frames.size(); ++index) {
    auto* vertex = new g2o::VertexSE3Expmap();
    vertex->setId(static_cast<int>(index));
    vertex->setEstimate(toSe3Quat(frames[index].pose));
    vertex->setFixed(frames[index].fixed);
    optimizer.addVertex(vertex);
    frameVertices.push_back(vertex);
  }

  const int pointIdOffset = static_cast<int>(frames.size());
  std::vector<g2o::VertexPointXYZ*> pointVertices;
  pointVertices.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    auto* vertex = new g2o::VertexPointXYZ();
    vertex->setId(pointIdOffset + static_cast<int>(index));
    vertex->setEstimate(points[index].position);
    vertex->setFixed(points[index].fixed);
    optimizer.addVertex(vertex);
    pointVertices.push_back(vertex);
  }

  std::size_t skipped = 0;

  for (const BaObservation& observation : observations) {
    if (observation.frameIndex >= frames.size() || observation.pointIndex >= points.size()) {
      return OptimizationError{OptimizationErrorCode::kInvalidInput,
                               "BA 观测的帧/点下标越界"};
    }
    if (!isInFront(frames[observation.frameIndex].pose, points[observation.pointIndex].position)) {
      ++skipped;
      continue;
    }
    const std::optional<Eigen::Vector2d> normalized =
        normalizedMeasurement(camera, observation.pixel);
    if (!normalized.has_value()) {
      ++skipped;
      continue;
    }

    auto* edge = new ReprojectionEdge();
    edge->setVertex(0, pointVertices[observation.pointIndex]);
    edge->setVertex(1, frameVertices[observation.frameIndex]);
    edge->setMeasurement(*normalized);
    edge->setInformation(information);
    if (mConfig.huberDelta > 0.0) {
      // 与 refinePose 相同：核的所有权归边，不能由外部再持有。
      auto* kernel = new g2o::RobustKernelHuber();
      kernel->setDelta(mConfig.huberDelta);
      edge->setRobustKernel(kernel);
    }
    optimizer.addEdge(edge);
  }

  if (optimizer.edges().empty()) {
    return OptimizationError{OptimizationErrorCode::kTooFewObservations,
                             "BA 没有任何可用观测（全部被跳过）"};
  }

  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();

  OptimizationResult result;
  result.initialChi2 = optimizer.activeChi2();
  const RefineReport report = runLevenbergMarquardt(optimizer, *algorithm, mConfig);
  result.iterations = report.iterations;
  result.converged = report.converged;
  result.finalChi2 = optimizer.activeChi2();
  result.skippedObservations = skipped;

  result.poses.reserve(frames.size());
  for (const g2o::VertexSE3Expmap* vertex : frameVertices) {
    result.poses.push_back(fromSe3Quat(vertex->estimate()));
  }
  result.points.reserve(points.size());
  for (const g2o::VertexPointXYZ* vertex : pointVertices) {
    result.points.push_back(vertex->estimate());
  }

  return result;
}

}  // namespace sfc_slam::optimization
