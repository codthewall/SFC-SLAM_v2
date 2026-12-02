/**
 * @file line_pose_refinement.cpp
 * @brief 线精化实现：点到投影线的垂直距离 + IRLS-Huber + LM。
 *
 * 残差是 2 维的（观测起点与终点各一个），与重投影边同构。这样做的代价是每条线段
 * 贡献 2 个约束而不是 1 个，好处是端点沿线段方向的滑动也被约束住了——只用一个
 * 法向距离时，线段在自身方向上可以自由平移，正规方程里会出现一个零空间方向。
 */
#include "tracking/line_pose_refinement.h"

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>

#include "utils/so3.h"

namespace sfc_slam::tracking {
namespace {

/// 相机系深度低于此值视为退化（点在光心平面附近或背后）。
constexpr double kMinimumDepth = 1e-6;
/// 单条残差的上限（像素），避免极端值把正规方程带偏。
constexpr double kMaximumResidualPixels = 1e4;
/// LM 阻尼下限，防止 lambda 归零后正规方程奇异。
constexpr double kMinimumLambda = 1e-12;
/// 代价不降时的阻尼放大倍数。
constexpr double kLambdaIncrease = 10.0;
/// 代价下降时的阻尼缩小倍数。
constexpr double kLambdaDecrease = 0.3;

/**
 * @brief 一条线段在当前位姿下的中间量。
 *
 * 记参考线段两端投影为 q1、q2，投影线方向 d = (q2 − q1)/|q2 − q1|，法向
 * n = (−d.y, d.x)。观测端点 p1、p2 到这条线的有符号距离就是残差两个分量。
 */
struct LineProbe {
  Eigen::Vector2d residual = Eigen::Vector2d::Zero();
  Eigen::Matrix<double, 2, 6> jacobian = Eigen::Matrix<double, 2, 6>::Zero();
  Eigen::Vector2d normal = Eigen::Vector2d::UnitX();
  std::array<Eigen::Vector2d, 2> observed{};
  std::array<Eigen::Vector3d, 2> projectedCamera{};
  Eigen::Vector2d projectedStart = Eigen::Vector2d::Zero();
  Eigen::Vector2d projectedEnd = Eigen::Vector2d::Zero();
  double lineLengthPixels = 0.0;
};

[[nodiscard]] double focalOf(const camera::Camera& camera) {
  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  return 0.5 * (intrinsics.fx + intrinsics.fy);
}

/**
 * @brief 端点世界坐标对位姿扰动 [ρ; φ] 的雅可比（3×6）。
 *
 * 左乘扰动：X_c' = R'ᵀ(X_w − t')，R' = Exp(φ)R、t' = t + hat(φ)t + ρ
 * ⇒ X_c' ≈ X_c − Rᵀρ − Rᵀ hat(φ) X_w
 * ⇒ dX_c/dρ = −Rᵀ，dX_c/dφ = Rᵀ hat(X_w)
 *
 * 与 `tracking::detail` 里的位姿雅可比约定一致（g2o 左乘、增量序 [rho; phi] 对应
 * utils::Se3Vector，注意 g2o 内部是 [omega; upsilon]，两者顺序相反）。
 */
[[nodiscard]] Eigen::Matrix<double, 3, 6> endpointJacobian(const Eigen::Matrix3d& rotation,
                                                           const Eigen::Vector3d& pointWorld) {
  Eigen::Matrix<double, 3, 6> jacobian = Eigen::Matrix<double, 3, 6>::Zero();
  jacobian.leftCols<3>() = -rotation.transpose();
  jacobian.rightCols<3>() = rotation.transpose() * utils::hat(pointWorld);
  return jacobian;
}

/// 归一化平面投影的雅可比（2×3）：P = (1/Z)[1 0 −X/Z; 0 1 −Y/Z]。
[[nodiscard]] std::optional<Eigen::Matrix<double, 2, 3>> normalizedJacobian(
    const Eigen::Vector3d& pointCamera) {
  if (!(pointCamera.z() > kMinimumDepth)) {
    return std::nullopt;
  }
  Eigen::Matrix<double, 2, 3> jacobian = Eigen::Matrix<double, 2, 3>::Zero();
  const double inverseZ = 1.0 / pointCamera.z();
  jacobian(0, 0) = inverseZ;
  jacobian(0, 2) = -pointCamera.x() * inverseZ * inverseZ;
  jacobian(1, 1) = inverseZ;
  jacobian(1, 2) = -pointCamera.y() * inverseZ * inverseZ;
  return jacobian;
}

/**
 * @brief 计算一条线段在给定位姿下的残差与雅可比。
 *
 * 推导：p_k 是观测端点（常量），q_k 是参考端点的投影。
 *   e_k = n · (p_k − q_k)
 *   de_k/dξ = −nᵀ (dq_k/dξ)，dq_k/dξ = diag(fx,fy) P_k J_point(ξ)
 * 于是 2×6 雅可比的第 k 行 = −nᵀ diag(fx,fy) P_k J_point。
 */
[[nodiscard]] std::optional<LineProbe> probeLine(const camera::Camera& camera,
                                                 const utils::Mat4& pose,
                                                 const LineDirectionCorrespondence& correspondence) {
  const Eigen::Matrix3d rotation = utils::rotationOf(pose);
  const Eigen::Vector3d translation = utils::translationOf(pose);

  const Eigen::Vector3d startCamera =
      rotation.transpose() * (correspondence.startWorld - translation);
  const Eigen::Vector3d endCamera =
      rotation.transpose() * (correspondence.endWorld - translation);
  if (!(startCamera.z() > kMinimumDepth) || !(endCamera.z() > kMinimumDepth)) {
    return std::nullopt;
  }

  const std::optional<camera::Pixel> startProjected = camera.project(startCamera);
  const std::optional<camera::Pixel> endProjected = camera.project(endCamera);
  if (!startProjected.has_value() || !endProjected.has_value()) {
    return std::nullopt;
  }

  LineProbe probe;
  probe.projectedCamera[0] = startCamera;
  probe.projectedCamera[1] = endCamera;
  probe.projectedStart = *startProjected;
  probe.projectedEnd = *endProjected;
  probe.observed[0] = correspondence.startPixel;
  probe.observed[1] = correspondence.endPixel;

  const Eigen::Vector2d lineDirection = probe.projectedEnd - probe.projectedStart;
  probe.lineLengthPixels = lineDirection.norm();
  if (!(probe.lineLengthPixels > 1e-6)) {
    return std::nullopt;  // 端点投影重合：投影线不存在，残差无定义
  }
  probe.normal = Eigen::Vector2d(-lineDirection.y(), lineDirection.x()) / probe.lineLengthPixels;

  probe.residual(0) = probe.normal.dot(probe.observed[0] - probe.projectedStart);
  probe.residual(1) = probe.normal.dot(probe.observed[1] - probe.projectedStart);
  if (!probe.residual.allFinite() || probe.residual.norm() > kMaximumResidualPixels) {
    return std::nullopt;
  }

  const camera::CameraIntrinsics& intrinsics = camera.intrinsics();
  Eigen::Matrix2d focalMatrix = Eigen::Matrix2d::Zero();
  focalMatrix(0, 0) = intrinsics.fx;
  focalMatrix(1, 1) = intrinsics.fy;

  for (int endpoint = 0; endpoint < 2; ++endpoint) {
    const Eigen::Vector3d& pointWorld =
        endpoint == 0 ? correspondence.startWorld : correspondence.endWorld;
    const std::optional<Eigen::Matrix<double, 2, 3>> pixelJacobian =
        normalizedJacobian(probe.projectedCamera[static_cast<std::size_t>(endpoint)]);
    if (!pixelJacobian.has_value()) {
      return std::nullopt;
    }
    const Eigen::Matrix<double, 2, 6> projectedJacobian =
        focalMatrix * (*pixelJacobian) * endpointJacobian(rotation, pointWorld);
    probe.jacobian.row(endpoint) = -probe.normal.transpose() * projectedJacobian;
  }
  if (!probe.jacobian.allFinite()) {
    return std::nullopt;
  }
  return probe;
}

[[nodiscard]] double huberWeight(const Eigen::Vector2d& residual, double delta) {
  if (!(delta > 0.0)) {
    return 1.0;
  }
  const double magnitude = residual.norm();
  return magnitude <= delta ? 1.0 : delta / magnitude;
}

[[nodiscard]] double huberCost(const Eigen::Vector2d& residual, double delta) {
  const double magnitude = residual.norm();
  if (!(delta > 0.0) || magnitude <= delta) {
    return 0.5 * residual.squaredNorm();
  }
  return delta * (magnitude - 0.5 * delta);
}

struct Assembly {
  Eigen::Matrix<double, 6, 6> normal = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, 6, 1> gradient = Eigen::Matrix<double, 6, 1>::Zero();
  double cost = 0.0;
  std::size_t used = 0;
};

[[nodiscard]] std::optional<Assembly> assemble(
    const camera::Camera& camera, const utils::Mat4& pose,
    const std::vector<LineDirectionCorrespondence>& correspondences,
    const LineRefinementConfig& config) {
  Assembly assembly;
  for (const LineDirectionCorrespondence& correspondence : correspondences) {
    const std::optional<LineProbe> probe = probeLine(camera, pose, correspondence);
    if (!probe.has_value()) {
      continue;
    }
    const double weight = std::max(0.0, correspondence.weight) *
                          huberWeight(probe->residual, config.huberDeltaPixels);
    if (!(weight > 0.0)) {
      continue;
    }
    assembly.cost += weight * huberCost(probe->residual, config.huberDeltaPixels);
    assembly.normal += weight * (probe->jacobian.transpose() * probe->jacobian);
    assembly.gradient += weight * (probe->jacobian.transpose() * probe->residual);
    ++assembly.used;
  }
  if (assembly.used == 0) {
    return std::nullopt;
  }
  return assembly;
}

}  // namespace

std::optional<Eigen::Vector2d> lineDirectionResidual(
    const camera::Camera& camera, const utils::Mat4& pose,
    const LineDirectionCorrespondence& correspondence) {
  const std::optional<LineProbe> probe = probeLine(camera, pose, correspondence);
  if (!probe.has_value()) {
    return std::nullopt;
  }
  return probe->residual;
}

std::optional<Eigen::Matrix<double, 2, 6>> lineDirectionJacobian(
    const camera::Camera& camera, const utils::Mat4& pose,
    const LineDirectionCorrespondence& correspondence) {
  const std::optional<LineProbe> probe = probeLine(camera, pose, correspondence);
  if (!probe.has_value()) {
    return std::nullopt;
  }
  return probe->jacobian;
}

std::optional<LineRefinementResult> refinePoseWithLines(
    const camera::Camera& camera, const utils::Mat4& initialPose,
    const std::vector<LineDirectionCorrespondence>& correspondences,
    const LineRefinementConfig& config) {
  if (config.maxIterations < 1 || !(config.initialLambda > 0.0) ||
      !(config.huberDeltaPixels > 0.0) || config.minLines < 1) {
    return std::nullopt;
  }
  if (correspondences.size() < config.minLines) {
    return std::nullopt;
  }
  std::optional<Assembly> current = assemble(camera, initialPose, correspondences, config);
  if (!current.has_value() || current->used < config.minLines) {
    return std::nullopt;
  }

  LineRefinementResult result;
  result.pose = initialPose;
  result.initialCost = current->cost;
  result.finalCost = current->cost;
  result.usedLines = current->used;
  double lambda = config.initialLambda;

  for (int iteration = 0; iteration < config.maxIterations; ++iteration) {
    Eigen::Matrix<double, 6, 6> damped = current->normal;
    for (int axis = 0; axis < 6; ++axis) {
      damped(axis, axis) += lambda;
    }
    const Eigen::Matrix<double, 6, 1> delta = damped.ldlt().solve(-current->gradient);
    if (!delta.allFinite()) {
      break;
    }
    const utils::Mat4 candidate = utils::se3Exp(delta) * result.pose;
    result.iterations = iteration + 1;
    const std::optional<Assembly> next = assemble(camera, candidate, correspondences, config);
    if (!next.has_value()) {
      break;
    }
    if (next->cost < current->cost) {
      const double improvement = current->cost - next->cost;
      result.pose = candidate;
      result.finalCost = next->cost;
      current = next;
      lambda = std::max(lambda * kLambdaDecrease, kMinimumLambda);
      if (improvement < config.convergenceThreshold) {
        result.converged = true;
        break;
      }
    } else {
      lambda *= kLambdaIncrease;
      if (lambda > 1e12) {
        break;
      }
    }
  }
  return result;
}

}  // namespace sfc_slam::tracking
