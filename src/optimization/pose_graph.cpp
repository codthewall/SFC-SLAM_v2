/**
 * @file pose_graph.cpp
 * @brief 用 g2o 的 slam3d 顶点/边求解位姿图。
 *
 * 这里没有复用 `g2o_optimizer.cpp` 的辅助函数：那套是给「位姿 + 地图点」的
 * 重投影图用的（顶点是 `VertexSE3Expmap`，位姿存的是 T_camera_world）。
 * 位姿图用的是 slam3d 的 `VertexSE3`（估计值是 `Isometry3`，与项目位姿同向），
 * 混用两种顶点约定是这类代码最容易出错的地方，所以刻意分开写、各自钉死方向。
 */

#include "optimization/pose_graph.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/vertex_se3.h>

namespace sfc_slam::optimization {
namespace {

using BlockSolverType = g2o::BlockSolverX;
using LinearSolverType = g2o::LinearSolverEigen<BlockSolverType::PoseMatrixType>;

constexpr int kMaxTrialsAfterFailure = 10;
/// 边信息矩阵的维度：SE(3) 六自由度。
constexpr int kInformationDimension = 6;

/// 项目位姿（T_world_camera）→ g2o slam3d 顶点/量测（同为 T_world_camera 方向）。
Eigen::Isometry3d toIsometry(const utils::Mat4& pose) {
  Eigen::Isometry3d isometry = Eigen::Isometry3d::Identity();
  isometry.linear() = utils::rotationOf(pose);
  isometry.translation() = utils::translationOf(pose);
  return isometry;
}

/// g2o slam3d 位姿 → 项目位姿。
utils::Mat4 fromIsometry(const Eigen::Isometry3d& isometry) {
  return utils::makeTransform(isometry.linear(), isometry.translation());
}

/// 装配 LM 求解器；所有权交给 `SparseOptimizer::setAlgorithm`（它会 delete）。
g2o::OptimizationAlgorithmLevenberg* makeAlgorithm(double lambda) {
  auto linearSolver = std::make_unique<LinearSolverType>();
  auto blockSolver = std::make_unique<BlockSolverType>(std::move(linearSolver));
  auto* algorithm = new g2o::OptimizationAlgorithmLevenberg(std::move(blockSolver));
  algorithm->setUserLambdaInit(lambda);
  algorithm->setMaxTrialsAfterFailure(kMaxTrialsAfterFailure);
  return algorithm;
}

/// 输入合法性检查：位姿必须是刚体变换、边下标不能越界、至少一条边。
std::string validateInput(const std::vector<utils::Mat4>& poses,
                          const std::vector<PoseGraphEdge>& edges, std::size_t anchoredIndex) {
  if (poses.empty()) {
    return "位姿图为空";
  }
  if (anchoredIndex >= poses.size()) {
    return "锚点下标越界（" + std::to_string(anchoredIndex) + " / " +
           std::to_string(poses.size()) + "）";
  }
  if (edges.empty()) {
    return "位姿图没有边";
  }
  for (const utils::Mat4& pose : poses) {
    if (!utils::isRigidTransform(pose)) {
      return "位姿图输入的位姿不是刚体变换";
    }
  }
  for (const PoseGraphEdge& edge : edges) {
    if (edge.from >= poses.size() || edge.to >= poses.size()) {
      return "位姿图边的下标越界";
    }
    if (edge.from == edge.to) {
      return "位姿图存在自环边";
    }
    if (!utils::isRigidTransform(edge.fromTo)) {
      return "位姿图边的量测不是刚体变换";
    }
    if (!(edge.weight > 0.0)) {
      return "位姿图边的权重必须为正";
    }
  }
  return {};
}

}  // namespace

PoseGraphOutcome optimizePoseGraph(const std::vector<utils::Mat4>& poses,
                                   const std::vector<PoseGraphEdge>& edges,
                                   std::size_t anchoredIndex, const OptimizerConfig& config) {
  const std::string problem = validateInput(poses, edges, anchoredIndex);
  if (!problem.empty()) {
    return OptimizationError{OptimizationErrorCode::kInvalidInput, problem};
  }

  g2o::SparseOptimizer optimizer;
  optimizer.setVerbose(config.verbose);
  auto* algorithm = makeAlgorithm(config.lambdaInitial);
  optimizer.setAlgorithm(algorithm);

  for (std::size_t index = 0; index < poses.size(); ++index) {
    auto* vertex = new g2o::VertexSE3();
    vertex->setId(static_cast<int>(index));
    vertex->setEstimate(toIsometry(poses[index]));
    vertex->setFixed(index == anchoredIndex);
    optimizer.addVertex(vertex);
  }

  for (const PoseGraphEdge& edge : edges) {
    auto* g2oEdge = new g2o::EdgeSE3();
    g2oEdge->setVertex(0, optimizer.vertex(static_cast<int>(edge.from)));
    g2oEdge->setVertex(1, optimizer.vertex(static_cast<int>(edge.to)));
    g2oEdge->setMeasurement(toIsometry(edge.fromTo));
    // 平移/旋转分开给权重：闭环的旋转量测噪声明显大于平移（见 PoseGraphEdge 的注释）。
    const double rotationWeight = edge.rotationWeight < 0.0 ? edge.weight : edge.rotationWeight;
    Eigen::Matrix<double, kInformationDimension, kInformationDimension> information =
        Eigen::Matrix<double, kInformationDimension, kInformationDimension>::Zero();
    for (int axis = 0; axis < 3; ++axis) {
      information(axis, axis) = edge.weight;
    }
    for (int axis = 3; axis < kInformationDimension; ++axis) {
      information(axis, axis) = rotationWeight;
    }
    g2oEdge->setInformation(information);
    optimizer.addEdge(g2oEdge);
  }

  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();

  PoseGraphResult result;
  result.initialChi2 = optimizer.activeChi2();
  double previousChi2 = result.initialChi2;
  double lambda = config.lambdaInitial;
  for (int iteration = 0; iteration < config.maxIterations; ++iteration) {
    // 与 g2o_optimizer 同一处理：每轮把阻尼写回初值，避免 optimize(1) 清空
    // LM 的自适应阻尼（见 g2o_optimizer.cpp 文件头）。
    algorithm->setUserLambdaInit(lambda);
    optimizer.optimize(1);
    ++result.iterations;

    const double currentChi2 = optimizer.activeChi2();
    const double denominator = previousChi2 > 0.0 ? previousChi2 : 1.0;
    const double relativeDrop = (previousChi2 - currentChi2) / denominator;
    lambda = algorithm->currentLambda();
    if (currentChi2 > previousChi2) {
      break;
    }
    previousChi2 = currentChi2;
    if (relativeDrop >= 0.0 && relativeDrop < config.convergenceThreshold) {
      result.converged = true;
      break;
    }
  }
  result.finalChi2 = optimizer.activeChi2();

  if (!std::isfinite(result.finalChi2)) {
    return OptimizationError{OptimizationErrorCode::kSolverFailure, "位姿图 chi2 非有限值"};
  }

  result.poses.reserve(poses.size());
  for (std::size_t index = 0; index < poses.size(); ++index) {
    const auto* vertex = dynamic_cast<const g2o::VertexSE3*>(optimizer.vertex(static_cast<int>(index)));
    if (vertex == nullptr) {
      return OptimizationError{OptimizationErrorCode::kSolverFailure, "位姿图顶点读回失败"};
    }
    result.poses.push_back(fromIsometry(vertex->estimate()));
  }
  return result;
}

}  // namespace sfc_slam::optimization
