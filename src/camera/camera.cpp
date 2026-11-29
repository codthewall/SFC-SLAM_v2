#include "camera/camera.h"

namespace sfc_slam::camera {

bool Camera::isInsideImage(const Pixel& pixel) const {
  const CameraIntrinsics& k = intrinsics();
  if (k.width <= 0 || k.height <= 0) {
    return false;
  }
  return pixel.x() >= 0.0 && pixel.y() >= 0.0 && pixel.x() < static_cast<double>(k.width) &&
         pixel.y() < static_cast<double>(k.height);
}

std::optional<double> Camera::rawDepthToMeters(int rawDepth, double depthScale) {
  // 深度图用 0 表示「无有效测量」，必须显式判掉，否则会算出 0 米深度。
  if (rawDepth <= 0 || depthScale <= 0.0) {
    return std::nullopt;
  }
  return static_cast<double>(rawDepth) / depthScale;
}

}  // namespace sfc_slam::camera
