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

#include "optimization/gravity_edge.h"

#include <cmath>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <variant>

#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/solvers/eigen/linear_solver_eigen.h>
#include <spdlog/spdlog.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/se3quat.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

#include "optimization/depth_edge.h"
#include "optimization/depth_field.h"
#include "optimization/depth_xyz_edge.h"
#include "optimization/pose_prior_edge.h"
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
 * @brief 深度边的 1x1 信息矩阵：`σ(z) = a + b·|z| + c·z²`。
 *
 * c·z² 那一项的依据：结构光深度由视差 d 换算，`z = f·b/d`、`σ_z ≈ z²·σ_d/(f·b)`，
 * 所以误差量级随 z² 长；b·|z| 只是它在 1~5 m 上的一阶近似。三者都取 0 时退化成
 * 常数 σ，与加这些项之前逐位相同。
 */
Eigen::Matrix<double, 1, 1> depthInformationFor(const OptimizerConfig& config, double depth) {
  double sigma = config.depthSigmaMeters;
  if (config.depthSigmaRelativeMeters > 0.0) {
    sigma += config.depthSigmaRelativeMeters * std::abs(depth);
  }
  if (config.depthSigmaQuadraticMeters > 0.0) {
    sigma += config.depthSigmaQuadraticMeters * depth * depth;
  }
  Eigen::Matrix<double, 1, 1> information;
  information(0, 0) = 1.0 / (sigma * sigma);
  return information;
}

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
      //
      // 试过「加大阻尼重试」（LM 的标准做法），实测在 motion-only BA 上有害：
      // 位姿会继续追着带噪的地图点走，前端 ATE 从 0.081 涨到 0.129。
      // 逐帧优化的目的不是把当前这一帧的 chi2 压到最小，而是别把噪声学进位姿，
      // 所以这里的早停是有意的正则化，不是偷懒。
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
                                     const std::vector<PoseObservation>& observations,
                                     const std::optional<PosePrior>& prior) const {
  if (!utils::isRigidTransform(initialPose)) {
    return OptimizationError{OptimizationErrorCode::kInvalidInput, "位姿初值不是刚体变换"};
  }

  // 先验的 σ 必须为正：0 或负数会让信息矩阵取到 inf，LM 直接崩掉。
  if (prior.has_value() &&
      (!(prior->translationSigmaMeters > 0.0) || !(prior->rotationSigmaDeg > 0.0))) {
    return OptimizationError{OptimizationErrorCode::kInvalidConfig,
                             "位姿先验的 σ 必须为正（平移 " +
                                 std::to_string(prior->translationSigmaMeters) + " m，旋转 " +
                                 std::to_string(prior->rotationSigmaDeg) + " 度）"};
  }

  // 先把可用观测筛出来：去畸变失败、或落在相机后方的都不要进图。
  struct Prepared {
    Eigen::Vector3d pointWorld;
    Eigen::Vector2d normalized;
    double measuredDepth = 0.0;  ///< <= 0 表示这条不产生深度残差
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
    prepared.push_back(
        Prepared{observation.pointWorld, *normalized, observation.measuredDepthMeters});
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

  // 软先验：一条一元边把位姿拴在预测位姿上（见 optimizer.h 的 PosePrior）。
  // 残差是 log(T_pred^-1 · T_cur) 的 6 维最小向量，前三项是米、后三项是弧度，
  // 所以信息矩阵直接取 1/σ²，chi2 与重投影边（像素²）同量纲可比。
  if (prior.has_value()) {
    auto* priorEdge = new PosePriorEdge();
    priorEdge->setVertex(0, poseVertex);
    priorEdge->setMeasurement(toSe3Quat(prior->pose));
    Eigen::Matrix<double, 6, 6> priorInformation = Eigen::Matrix<double, 6, 6>::Zero();
    const double translationVariance =
        prior->translationSigmaMeters * prior->translationSigmaMeters;
    const double rotationRadians = prior->rotationSigmaDeg * std::numbers::pi / 180.0;
    const double rotationVariance = rotationRadians * rotationRadians;
    for (int axis = 0; axis < 3; ++axis) {
      priorInformation(axis, axis) = 1.0 / translationVariance;
      priorInformation(axis + 3, axis + 3) = 1.0 / rotationVariance;
    }
    priorEdge->setInformation(priorInformation);
    optimizer.addEdge(priorEdge);
  }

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

  // 深度边：重投影只把点约束到射线上，对「沿射线的深度」不敏感，
  // 共面场景下位姿会在这个方向上漂。实测深度正好补上这个自由度。
  // 没有深度（深度洞、或数据源无深度）的观测直接跳过，不当成「深度 = 0」。
  if (mConfig.depthSigmaMeters > 0.0) {
    for (const Prepared& observation : prepared) {
      if (!(observation.measuredDepth > 0.0)) {
        continue;
      }
      auto* depthEdge = new DepthResidualEdge();
      // 硬门来自配置（<= 0 时边自己按「关闭」处理）：不同序列的深度失效率差别很大，
      // 见 OptimizerConfig::depthOutlierMeters 的注释。
      depthEdge->setOutlierThreshold(mConfig.depthOutlierMeters);
      depthEdge->setVertex(0, poseVertex);
      depthEdge->setPointWorld(observation.pointWorld);
      depthEdge->setMeasurement(observation.measuredDepth);
      depthEdge->setInformation(
          depthInformationFor(mConfig, observation.measuredDepth));
      if (mConfig.depthHuberDeltaMeters > 0.0) {
        // 与重投影边同一个所有权规则：鲁棒核归边自己释放，不要共享实例。
        auto* kernel = new g2o::RobustKernelHuber();
        kernel->setDelta(mConfig.depthHuberDeltaMeters);
        depthEdge->setRobustKernel(kernel);
      }
      optimizer.addEdge(depthEdge);
    }
  }

  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();
  runLevenbergMarquardt(optimizer, *algorithm, mConfig);

  return fromSe3Quat(poseVertex->estimate());
}

BaOutcome G2oOptimizer::localBundleAdjustment(
    const camera::Camera& camera, const std::vector<BaFrame>& frames,
    const std::vector<BaPoint>& points, const std::vector<BaObservation>& observations,
    const GravityPrior* gravity) const {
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

  // P3' 阶段 1：深度形变场作为公共未知量（默认关闭，见 OptimizerConfig::depthFieldEnabled）。
  // 初值恒等，与所有地图点、位姿一起解；同一幅图的成百上千条深度观测共享这 6 个系数，
  // 因此在这条路径上它才是可辨识的（离线多视比方程里场会被精确抵消）。
  DepthFieldVertex* fieldVertex = nullptr;
  if (mConfig.depthFieldEnabled) {
    auto* vertex = new DepthFieldVertex();
    vertex->setId(pointIdOffset + static_cast<int>(points.size()));
    vertex->setEstimate(DepthFieldModel::identityCoefficients());
    optimizer.addVertex(vertex);
    fieldVertex = vertex;
  }

  // 重力/平面先验：每帧一条 2 自由度一元边（世界系法向应与重力方向一致）。
  // 重投影残差对整图相似变换不敏感，倾斜漂移只能靠这条绝对参考压住。
  if (gravity != nullptr && !gravity->observations.empty()) {
    for (const GravityPriorObservation& observation : gravity->observations) {
      if (observation.frameIndex >= frameVertices.size()) {
        return OptimizationError{OptimizationErrorCode::kInvalidInput,
                                 "重力先验引用了不存在的帧下标"};
      }
      const double norm = observation.normalCamera.norm();
      if (!(norm > 1e-9)) {
        return OptimizationError{OptimizationErrorCode::kInvalidInput,
                                 "重力先验的平面法向是零向量"};
      }
      auto* edge = new GravityDirectionEdge();
      edge->setVertex(0, frameVertices[observation.frameIndex]);
      edge->setMeasurement(observation.normalCamera / norm);
      edge->setGravityDirection(gravity->worldDirection, gravity->sigmaDegrees);
      edge->setInformation(Eigen::Matrix2d::Identity());
      optimizer.addEdge(edge);
    }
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

  // 局部 BA 的深度边：把地图点沿视线方向钉在实测深度上。重投影看不见这个自由度，
  // 而地图点的沿视线误差恰恰是「位姿误差 → 点位置 → 又复现位姿误差」那条自洽回路的载体。
  if (mConfig.depthSigmaMeters > 0.0) {
    for (const BaObservation& observation : observations) {
      if (!(observation.measuredDepthMeters > 0.0)) {
        continue;
      }
      if (observation.frameIndex >= frames.size() || observation.pointIndex >= points.size()) {
        continue;
      }
      if (!isInFront(frames[observation.frameIndex].pose, points[observation.pointIndex].position)) {
        continue;
      }
      if (fieldVertex != nullptr) {
        // P3' 阶段 1：场的版本，误差为 z_pred - s(u,v)·d_meas。
        auto* fieldEdge = new DepthFieldXyzEdge();
        fieldEdge->setOutlierThreshold(mConfig.depthOutlierMeters);
        fieldEdge->setVertex(0, pointVertices[observation.pointIndex]);
        fieldEdge->setVertex(1, frameVertices[observation.frameIndex]);
        fieldEdge->setVertex(2, fieldVertex);
        fieldEdge->setNormalizedPixel(DepthFieldModel::normalizePixel(
            observation.pixel, mConfig.depthFieldImageWidth, mConfig.depthFieldImageHeight));
        fieldEdge->setMeasurement(observation.measuredDepthMeters);
        fieldEdge->setInformation(
            depthInformationFor(mConfig, observation.measuredDepthMeters));
        if (mConfig.depthHuberDeltaMeters > 0.0) {
          auto* kernel = new g2o::RobustKernelHuber();
          kernel->setDelta(mConfig.depthHuberDeltaMeters);
          fieldEdge->setRobustKernel(kernel);
        }
        optimizer.addEdge(fieldEdge);
        continue;
      }
      auto* depthEdge = new DepthXyzEdge();
      depthEdge->setOutlierThreshold(mConfig.depthOutlierMeters);
      depthEdge->setVertex(0, pointVertices[observation.pointIndex]);
      depthEdge->setVertex(1, frameVertices[observation.frameIndex]);
      depthEdge->setMeasurement(observation.measuredDepthMeters);
      depthEdge->setInformation(depthInformationFor(mConfig, observation.measuredDepthMeters));
      if (mConfig.depthHuberDeltaMeters > 0.0) {
        auto* kernel = new g2o::RobustKernelHuber();
        kernel->setDelta(mConfig.depthHuberDeltaMeters);
        depthEdge->setRobustKernel(kernel);
      }
      optimizer.addEdge(depthEdge);
    }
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

  if (fieldVertex != nullptr) {
    // 只报数，不改行为：系数、图像内 s 的极差、以及平均尺度（相对 1）。
    const DepthFieldCoefficients coefficients = fieldVertex->estimate();
    const double range = DepthFieldModel::rangeOverImage(coefficients, 9);
    spdlog::info(
        "深度形变场（P3' 阶段 1）: c1..c5 = {:.6f} {:.6f} {:.6f} {:.6f} {:.6f}；"
        "图像内 s 极差 {:.3f}%（相对 1），s(中心) = {:.6f}",
        coefficients[0], coefficients[1], coefficients[2], coefficients[3], coefficients[4],
        100.0 * range, DepthFieldModel::scaleAt(coefficients, 0.0, 0.0));
  }

  return result;
}

}  // namespace sfc_slam::optimization
