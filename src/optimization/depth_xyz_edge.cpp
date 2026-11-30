/**
 * @file depth_xyz_edge.cpp
 * @brief 二元深度边的误差与解析雅可比。
 *
 * 推导（左乘更新约定，见 g2o::VertexSE3Expmap::oplusImpl）：
 *
 * 记世界点 X_w，位姿 T = (R, t)，相机坐标 Y = R * X_w + t，误差 e = Y.z - z_meas。
 *
 * 对位姿增量 xi = [omega; upsilon]（旋转在前、平移在后）：
 *   Y' ≈ Y + omega x Y + upsilon
 *   取 z 分量：(omega x Y).z = omega.x * Y.y - omega.y * Y.x
 *   de/dxi = [ Y.y, -Y.x, 0, 0, 0, 1 ]                (1x6)
 *
 * 对世界点：
 *   de/dX_w = dY.z/dX_w = R 的第三行                (1x3)
 */

#include "optimization/depth_xyz_edge.h"

#include <cmath>
#include <istream>

#include <g2o/types/slam3d/se3quat.h>

namespace sfc_slam::optimization {
namespace {

struct Split {
  Eigen::Matrix3d rotation;
  Eigen::Vector3d translation;
  Eigen::Vector3d pointWorld;
};

Split splitEdge(const g2o::HyperGraph::Vertex* pointVertex,
                const g2o::HyperGraph::Vertex* poseVertex) {
  const auto* point = static_cast<const g2o::VertexPointXYZ*>(pointVertex);
  const auto* pose = static_cast<const g2o::VertexSE3Expmap*>(poseVertex);
  const g2o::SE3Quat& estimate = pose->estimate();
  Split split;
  split.rotation = estimate.rotation().toRotationMatrix();
  split.translation = estimate.translation();
  split.pointWorld = point->estimate();
  return split;
}

}  // namespace

Eigen::Vector3d DepthXyzEdge::pointInCamera() const {
  const Split split = splitEdge(_vertices[0], _vertices[1]);
  return split.rotation * split.pointWorld + split.translation;
}

void DepthXyzEdge::computeError() {
  const Eigen::Vector3d pointCamera = pointInCamera();
  if (!(pointCamera.z() > kMinimumDepth)) {
    _error(0) = kDegenerateError;
    return;
  }
  const double residual = pointCamera.z() - _measurement;
  if (mOutlierMeters > 0.0 && std::abs(residual) > mOutlierMeters) {
    _error(0) = 0.0;
    mGated = true;
    return;
  }
  mGated = false;
  _error(0) = residual;
}

Eigen::Matrix<double, 1, 6> DepthXyzEdge::jacobianWithRespectToPose() const {
  const Eigen::Vector3d pointCamera = pointInCamera();
  Eigen::Matrix<double, 1, 6> jacobian = Eigen::Matrix<double, 1, 6>::Zero();
  jacobian << pointCamera.y(), -pointCamera.x(), 0.0, 0.0, 0.0, 1.0;
  return jacobian;
}

Eigen::Matrix<double, 1, 3> DepthXyzEdge::jacobianWithRespectToPoint() const {
  const Split split = splitEdge(_vertices[0], _vertices[1]);
  return split.rotation.row(2);
}

void DepthXyzEdge::linearizeOplus() {
  if (mGated) {
    _jacobianOplusXi.setZero();
    _jacobianOplusXj.setZero();
    return;
  }
  _jacobianOplusXi = jacobianWithRespectToPoint();
  _jacobianOplusXj = jacobianWithRespectToPose();
}

bool DepthXyzEdge::read(std::istream& is) {
  double measurement = 0.0;
  is >> measurement;
  setMeasurement(measurement);
  return is.good() || is.eof();
}

bool DepthXyzEdge::write(std::ostream& os) const {
  os << _measurement;
  return os.good();
}

}  // namespace sfc_slam::optimization
