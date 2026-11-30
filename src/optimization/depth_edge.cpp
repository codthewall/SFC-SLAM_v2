/**
 * @file depth_edge.cpp
 * @brief 深度残差边的误差与解析雅可比。
 *
 * 雅可比推导（左乘更新约定，见 g2o::VertexSE3Expmap::oplusImpl）：
 *
 * 记世界点 X_w，位姿 T = (R, t)，相机坐标 Y = R * X_w + t。
 * 误差 e = Y.z - z_meas（米）。
 *
 * 左乘增量 xi = [omega; upsilon]（g2o 顺序：旋转在前、平移在后）：
 *   T' = Exp(xi^) * T  =>  Y' ≈ Y + omega x Y + upsilon
 *
 * 取 z 分量：Y'.z = Y.z + (omega x Y).z + upsilon.z，
 * 而 (omega x Y).z = omega.x * Y.y - omega.y * Y.x，所以
 *   de/domega  = [ Y.y, -Y.x, 0 ]
 *   de/dupsilon = [ 0, 0, 1 ]
 *   de/dxi = [ Y.y, -Y.x, 0, 0, 0, 1 ]        (1x6)
 *
 * 参考：g2o 的 EdgeSE3ProjectXYZOnlyPose 对 Z 分量的推导是同一个式子。
 */

#include "optimization/depth_edge.h"

#include <cmath>
#include <istream>

#include <g2o/types/slam3d/se3quat.h>

namespace sfc_slam::optimization {

Eigen::Vector3d DepthResidualEdge::pointInCamera() const {
  const auto* pose = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
  const g2o::SE3Quat& estimate = pose->estimate();
  return estimate.rotation().toRotationMatrix() * mPointWorld + estimate.translation();
}

void DepthResidualEdge::computeError() {
  const Eigen::Vector3d pointCamera = pointInCamera();
  // 点在相机后方（或贴着光心）时深度残差没有几何意义：
  // 置成巨大值让 chi2 明显异常，而不是悄悄贡献一个「看似合理」的小残差。
  if (!(pointCamera.z() > kMinimumDepth)) {
    _error(0) = kDegenerateError;
    return;
  }
  const double residual = pointCamera.z() - _measurement;
  if (mOutlierMeters > 0.0 && std::abs(residual) > mOutlierMeters) {
    // 被硬门摘掉：误差与雅可比一起置零，否则 J^T J 仍会把位姿往错的方向拉。
    _error(0) = 0.0;
    mGated = true;
    return;
  }
  mGated = false;
  _error(0) = residual;
}

Eigen::Matrix<double, 1, 6> DepthResidualEdge::jacobianWithRespectToPose() const {
  const Eigen::Vector3d pointCamera = pointInCamera();
  Eigen::Matrix<double, 1, 6> jacobian = Eigen::Matrix<double, 1, 6>::Zero();
  jacobian << pointCamera.y(), -pointCamera.x(), 0.0, 0.0, 0.0, 1.0;
  return jacobian;
}

void DepthResidualEdge::linearizeOplus() {
  if (mGated) {
    // 被硬门摘掉的边不参与这一轮正规方程。
    _jacobianOplusXi.setZero();
    return;
  }
  _jacobianOplusXi = jacobianWithRespectToPose();
}

bool DepthResidualEdge::read(std::istream& is) {
  double measurement = 0.0;
  is >> measurement;
  setMeasurement(measurement);
  for (int index = 0; index < 3; ++index) {
    is >> mPointWorld(index);
  }
  return is.good() || is.eof();
}

bool DepthResidualEdge::write(std::ostream& os) const {
  os << _measurement;
  for (int index = 0; index < 3; ++index) {
    os << " " << mPointWorld(index);
  }
  return os.good();
}

}  // namespace sfc_slam::optimization
