/**
 * @file reprojection_edge.cpp
 * @brief 归一化平面重投影边的误差与解析雅可比。
 *
 * 雅可比推导（左乘更新约定，见 g2o::VertexSE3Expmap::oplusImpl）：
 *
 * 记世界点 X_w，位姿 T = (R, t)，相机坐标 Y = R * X_w + t。
 * 归一化投影 pi(Y) = (Y.x / Y.z, Y.y / Y.z)。
 * 误差 e = pi(Y) - z_obs。
 *
 * 左乘增量 xi = [omega; upsilon]（g2o 的顺序：旋转在前、平移在后）：
 *   T' = Exp(xi^) * T  =>  Y' ≈ Y + omega x Y + upsilon = Y - hat(Y) * omega + upsilon
 *
 * 记 pi 对 Y 的雅可比为
 *   P = (1/Z) * [ 1  0  -X/Z ]
 *               [ 0  1  -Y/Z ]
 *
 * 于是
 *   de/dX_w = P * R                            (2x3)
 *   de/dxi  = [ -P * hat(Y) ,  P ]             (2x6)
 *
 * 参考：Barfoot §7.2；g2o 的 EdgeSE3ProjectXYZOnlyPose（同一个误差、同一个更新约定）。
 */

#include "optimization/reprojection_edge.h"

#include <Eigen/Geometry>
#include <g2o/types/slam3d/se3quat.h>

#include "utils/so3.h"

namespace sfc_slam::optimization {
namespace {

/// 把位姿顶点的估计值取成一个可做矩阵运算的 (R, t)。
struct PoseSplit {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
};

PoseSplit splitPose(const g2o::SE3Quat& pose) {
  PoseSplit split;
  split.rotation = pose.rotation().toRotationMatrix();
  split.translation = pose.translation();
  return split;
}

/// 取点顶点与位姿顶点，统一在一处做类型转换，避免 repeated static_cast 散落。
Eigen::Vector3d pointEstimate(const g2o::HyperGraph::Vertex* vertex) {
  const auto* point = static_cast<const g2o::VertexPointXYZ*>(vertex);
  return point->estimate();
}

g2o::SE3Quat poseEstimate(const g2o::HyperGraph::Vertex* vertex) {
  const auto* pose = static_cast<const g2o::VertexSE3Expmap*>(vertex);
  return pose->estimate();
}

/// pi 对 Y 的雅可比，2x3。深度退化时返回全零，由调用方决定如何处理。
Eigen::Matrix<double, 2, 3> projectionJacobian(const Eigen::Vector3d& pointCamera) {
  const double inverseZ = 1.0 / pointCamera.z();
  Eigen::Matrix<double, 2, 3> projection;
  projection << inverseZ, 0.0, -pointCamera.x() * inverseZ * inverseZ,
                0.0, inverseZ, -pointCamera.y() * inverseZ * inverseZ;
  return projection;
}

}  // namespace

void ReprojectionEdge::computeError() {
  const Eigen::Vector3d pointWorld = pointEstimate(_vertices[0]);
  const PoseSplit pose = splitPose(poseEstimate(_vertices[1]));
  const Eigen::Vector3d pointCamera = pose.rotation * pointWorld + pose.translation;

  // Z 接近 0 时归一化坐标会爆掉。这里不用 assert，也不返回 nullptr：
  // 上层的 initializeOptimization 之前会先筛掉深度非正的观测，
  // 走到这条分支说明筛选逻辑有漏，把误差置成一个巨大值让 chi2 明显异常。
  if (std::abs(pointCamera.z()) < kMinimumDepth) {
    _error.setConstant(kDegenerateError);
    return;
  }

  _error.x() = pointCamera.x() / pointCamera.z() - _measurement.x();
  _error.y() = pointCamera.y() / pointCamera.z() - _measurement.y();
}

Eigen::Matrix<double, 2, 3> ReprojectionEdge::jacobianWithRespectToPoint() const {
  const Eigen::Vector3d pointWorld = pointEstimate(_vertices[0]);
  const PoseSplit pose = splitPose(poseEstimate(_vertices[1]));
  const Eigen::Vector3d pointCamera = pose.rotation * pointWorld + pose.translation;

  if (std::abs(pointCamera.z()) < kMinimumDepth) {
    return Eigen::Matrix<double, 2, 3>::Zero();
  }
  return projectionJacobian(pointCamera) * pose.rotation;
}

Eigen::Matrix<double, 2, 6> ReprojectionEdge::jacobianWithRespectToPose() const {
  const Eigen::Vector3d pointWorld = pointEstimate(_vertices[0]);
  const PoseSplit pose = splitPose(poseEstimate(_vertices[1]));
  const Eigen::Vector3d pointCamera = pose.rotation * pointWorld + pose.translation;

  if (std::abs(pointCamera.z()) < kMinimumDepth) {
    return Eigen::Matrix<double, 2, 6>::Zero();
  }

  // d(Y)/d(xi) = [ -hat(Y) , I ]；xi 的顺序是 [omega; upsilon]。
  Eigen::Matrix<double, 3, 6> dydxi;
  dydxi.leftCols<3>() = -utils::hat(pointCamera);
  dydxi.rightCols<3>().setIdentity();

  return projectionJacobian(pointCamera) * dydxi;
}

void ReprojectionEdge::linearizeOplus() {
  // `_jacobianOplusXi/Xj` 是 Eigen::Map，指向 g2o 的 JacobianWorkspace。
  // 只有走 g2o 的 `linearizeOplus(JacobianWorkspace&)` 路径才保证已经分配内存；
  // 直接调用本函数而未经 g2o 调度会往空指针写 —— 单测因此改走上面两个 getter。
  _jacobianOplusXi = jacobianWithRespectToPoint();
  _jacobianOplusXj = jacobianWithRespectToPose();
}

bool ReprojectionEdge::isDepthPositive() const {
  const Eigen::Vector3d pointWorld = pointEstimate(_vertices[0]);
  const PoseSplit pose = splitPose(poseEstimate(_vertices[1]));
  return (pose.rotation * pointWorld + pose.translation).z() > 0.0;
}

bool ReprojectionEdge::read(std::istream& is) {
  Eigen::Vector2d measurement;
  is >> measurement.x() >> measurement.y();
  setMeasurement(measurement);
  for (int index = 0; index < information().rows(); ++index) {
    for (int column = index; column < information().cols(); ++column) {
      is >> information()(index, column);
      if (index != column) {
        information()(column, index) = information()(index, column);
      }
    }
  }
  return is.good() || is.eof();
}

bool ReprojectionEdge::write(std::ostream& os) const {
  os << measurement().x() << " " << measurement().y();
  for (int index = 0; index < information().rows(); ++index) {
    for (int column = index; column < information().cols(); ++column) {
      os << " " << information()(index, column);
    }
  }
  return os.good();
}

}  // namespace sfc_slam::optimization
