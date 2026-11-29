#include "camera/pinhole_rgbd_camera.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace sfc_slam::camera {

namespace {

/// 判断内参是否可用于投影计算。
void validateIntrinsics(const CameraIntrinsics& k) {
  if (!(k.fx > 0.0) || !(k.fy > 0.0)) {
    throw std::invalid_argument("PinholeRgbdCamera: fx/fy 必须为正，当前 fx=" +
                                std::to_string(k.fx) + " fy=" + std::to_string(k.fy));
  }
  if (k.width <= 0 || k.height <= 0) {
    throw std::invalid_argument("PinholeRgbdCamera: width/height 必须为正，当前 " +
                                std::to_string(k.width) + "x" + std::to_string(k.height));
  }
}

}  // namespace

PinholeRgbdCamera::PinholeRgbdCamera(CameraIntrinsics intrinsics)
    : mIntrinsics(std::move(intrinsics)) {
  validateIntrinsics(mIntrinsics);
}

const CameraIntrinsics& PinholeRgbdCamera::intrinsics() const {
  return mIntrinsics;
}

Pixel PinholeRgbdCamera::distortNormalized(const Pixel& normalized) const {
  const double x = normalized.x();
  const double y = normalized.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;
  const double r6 = r4 * r2;

  const double radial = 1.0 + mIntrinsics.k1 * r2 + mIntrinsics.k2 * r4 + mIntrinsics.k3 * r6;

  Pixel distorted;
  distorted.x() = x * radial + 2.0 * mIntrinsics.p1 * x * y + mIntrinsics.p2 * (r2 + 2.0 * x * x);
  distorted.y() = y * radial + mIntrinsics.p1 * (r2 + 2.0 * y * y) + 2.0 * mIntrinsics.p2 * x * y;
  return distorted;
}

Eigen::Matrix2d PinholeRgbdCamera::distortJacobian(const Pixel& normalized) const {
  const double x = normalized.x();
  const double y = normalized.y();
  const double r2 = x * x + y * y;
  const double r4 = r2 * r2;

  const double k1 = mIntrinsics.k1;
  const double k2 = mIntrinsics.k2;
  const double k3 = mIntrinsics.k3;
  const double p1 = mIntrinsics.p1;
  const double p2 = mIntrinsics.p2;

  const double radial = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2;
  // d(radial)/d(r²)：对 r² 求导，链式法则里的 2x / 2y 在下面显式乘上。
  const double radialSlope = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;

  // 展开后的偏导（切向项对 2p1xy / p2(r²+2x²) 求偏导）。
  const double dxx = radial + 2.0 * x * x * radialSlope + 2.0 * p1 * y + 6.0 * p2 * x;
  const double dxy = 2.0 * x * y * radialSlope + 2.0 * p1 * x + 2.0 * p2 * y;
  const double dyx = dxy;
  const double dyy = radial + 2.0 * y * y * radialSlope + 6.0 * p1 * y + 2.0 * p2 * x;

  Eigen::Matrix2d jacobian;
  jacobian << dxx, dxy, dyx, dyy;
  return jacobian;
}

std::optional<Pixel> PinholeRgbdCamera::undistortNormalized(const Pixel& distorted) const {
  // 牛顿法求解 distort(x) == distorted。
  // 相比朴素定点迭代（x <- x - (distort(x) - x_d)），牛顿法用了完整的 2x2 雅可比，
  // 在强畸变下仍二次收敛；TUM freiburg1 的 k2=-0.9531 用定点迭代会在图像外围发散。
  Pixel current = distorted;

  for (int iteration = 0; iteration < kUndistortIterations; ++iteration) {
    const Pixel residual = distortNormalized(current) - distorted;
    if (residual.cwiseAbs().maxCoeff() < kUndistortTolerance) {
      return current;
    }

    const Eigen::Matrix2d jacobian = distortJacobian(current);
    const double determinant = jacobian.determinant();
    // 行列式接近 0 说明落到了映射折返处：该像素在模型下没有唯一解。
    if (!std::isfinite(determinant) || std::abs(determinant) < 1e-12) {
      return std::nullopt;
    }

    const Pixel step = jacobian.inverse() * residual;
    if (!std::isfinite(step.x()) || !std::isfinite(step.y())) {
      return std::nullopt;
    }
    current -= step;
  }

  // 迭代用尽仍未收敛：同样归为有效域之外，绝不返回带残差的坐标。
  return std::nullopt;
}

std::optional<Pixel> PinholeRgbdCamera::project(const Point3& pointCamera) const {
  // 点在相机后方或正好在光心平面时投影无意义。
  if (!(pointCamera.z() > 0.0)) {
    return std::nullopt;
  }

  const Pixel normalized(pointCamera.x() / pointCamera.z(), pointCamera.y() / pointCamera.z());
  const Pixel distorted = distortNormalized(normalized);

  Pixel pixel;
  pixel.x() = mIntrinsics.fx * distorted.x() + mIntrinsics.cx;
  pixel.y() = mIntrinsics.fy * distorted.y() + mIntrinsics.cy;
  return pixel;
}

std::optional<Point3> PinholeRgbdCamera::unproject(const Pixel& pixel) const {
  if (!isInsideImage(pixel)) {
    return std::nullopt;
  }

  const Pixel distorted((pixel.x() - mIntrinsics.cx) / mIntrinsics.fx,
                        (pixel.y() - mIntrinsics.cy) / mIntrinsics.fy);
  const std::optional<Pixel> normalized = undistortNormalized(distorted);
  if (!normalized.has_value()) {
    return std::nullopt;
  }

  // 归一化深度为 1，调用方乘上真实深度即可得到相机坐标。
  return Point3(normalized->x(), normalized->y(), 1.0);
}

}  // namespace sfc_slam::camera
