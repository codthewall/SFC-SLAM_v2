#include "optimization/depth_field.h"

#include <algorithm>
#include <cmath>
#include <istream>
#include <limits>
#include <ostream>

#include <g2o/core/robust_kernel.h>

namespace sfc_slam::optimization {

Eigen::Vector2d DepthFieldModel::normalizePixel(const Eigen::Vector2d& pixel, double width,
                                               double height) {
  const double halfWidth = 0.5 * width;
  const double halfHeight = 0.5 * height;
  Eigen::Vector2d normalized = Eigen::Vector2d::Zero();
  if (!(halfWidth > 0.0) || !(halfHeight > 0.0)) {
    return normalized;
  }
  normalized.x() = (pixel.x() - halfWidth) / halfWidth;
  normalized.y() = (pixel.y() - halfHeight) / halfHeight;
  return normalized;
}

DepthFieldCoefficients DepthFieldModel::basis(double x, double y) {
  DepthFieldCoefficients values = DepthFieldCoefficients::Zero();
  values[0] = x;
  values[1] = y;
  values[2] = x * y;
  values[3] = x * x;
  values[4] = y * y;
  return values;
}

double DepthFieldModel::scaleAt(const DepthFieldCoefficients& coefficients, double x, double y) {
  return 1.0 + coefficients.dot(basis(x, y));
}

DepthFieldCoefficients DepthFieldModel::identityCoefficients() {
  return DepthFieldCoefficients::Zero();
}

double DepthFieldModel::rangeOverImage(const DepthFieldCoefficients& coefficients,
                                      int samplesPerAxis) {
  if (samplesPerAxis < 2) {
    samplesPerAxis = 2;
  }
  double minimum = std::numeric_limits<double>::max();
  double maximum = std::numeric_limits<double>::lowest();
  for (int row = 0; row < samplesPerAxis; ++row) {
    const double y = -1.0 + 2.0 * static_cast<double>(row) / (samplesPerAxis - 1);
    for (int column = 0; column < samplesPerAxis; ++column) {
      const double x = -1.0 + 2.0 * static_cast<double>(column) / (samplesPerAxis - 1);
      const double scale = scaleAt(coefficients, x, y);
      minimum = std::min(minimum, scale);
      maximum = std::max(maximum, scale);
    }
  }
  return maximum - minimum;
}

void DepthFieldVertex::setToOriginImpl() {
  _estimate.setZero();
}

void DepthFieldVertex::oplusImpl(const double* update) {
  for (int index = 0; index < kDepthFieldCoefficientCount; ++index) {
    _estimate[index] += update[index];
  }
}

bool DepthFieldVertex::read(std::istream&) {
  return false;
}

bool DepthFieldVertex::write(std::ostream&) const {
  return false;
}

DepthFieldXyzEdge::DepthFieldXyzEdge() {
  resize(3);
}

Eigen::Vector3d DepthFieldXyzEdge::pointInCamera() const {
  const auto* point = static_cast<const g2o::VertexPointXYZ*>(_vertices[0]);
  const auto* pose = static_cast<const g2o::VertexSE3Expmap*>(_vertices[1]);
  return pose->estimate().map(point->estimate());
}

void DepthFieldXyzEdge::computeError() {
  const Eigen::Vector3d pointCamera = pointInCamera();
  if (!(pointCamera.z() > kMinimumDepth)) {
    _error(0) = kDegenerateError;
    return;
  }
  const auto* field = static_cast<const DepthFieldVertex*>(_vertices[2]);
  const double scale = DepthFieldModel::scaleAt(field->estimate(), mNormalizedPixel.x(),
                                                mNormalizedPixel.y());
  const double residual = pointCamera.z() - scale * _measurement;
  if (mOutlierMeters > 0.0 && std::abs(residual) > mOutlierMeters) {
    _error(0) = 0.0;
    return;
  }
  _error(0) = residual;
}

void DepthFieldXyzEdge::linearizeOplus() {
  const Eigen::Vector3d pointCamera = pointInCamera();
  if (!(pointCamera.z() > kMinimumDepth)) {
    _jacobianOplus[0].setZero();
    _jacobianOplus[1].setZero();
    _jacobianOplus[2].setZero();
    return;
  }

  const auto* pose = static_cast<const g2o::VertexSE3Expmap*>(_vertices[1]);
  const Eigen::Matrix3d rotation = pose->estimate().rotation().toRotationMatrix();

  // 对点：深度只对相机系 z 向位移敏感，即 R 的第三行。
  _jacobianOplus[0] = rotation.row(2);

  // 对位姿：与 DepthXyzEdge 完全一致（6 维 SE3 增量）。
  _jacobianOplus[1] = Eigen::Matrix<double, 1, 6>::Zero();
  _jacobianOplus[1] << pointCamera.y(), -pointCamera.x(), 0.0, 0.0, 0.0, 1.0;

  // 对场：-d_meas · basis(x, y)，与当前估计无关（线性）。
  _jacobianOplus[2] =
      -_measurement * DepthFieldModel::basis(mNormalizedPixel.x(), mNormalizedPixel.y()).transpose();
}

bool DepthFieldXyzEdge::read(std::istream&) {
  return false;
}

bool DepthFieldXyzEdge::write(std::ostream&) const {
  return false;
}

}  // namespace sfc_slam::optimization
