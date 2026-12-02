#include "io/pose_oracle.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace sfc_slam::io {
namespace {

/// 把位姿里的旋转部分取成四元数；退化时返回单位四元数（真值理论上不会退化）。
Eigen::Quaterniond rotationOf(const utils::Mat4& pose) {
  Eigen::Quaterniond rotation(pose.block<3, 3>(0, 0));
  rotation.normalize();
  return rotation;
}

}  // namespace

std::optional<utils::Mat4> interpolatePose(const std::vector<TrajectorySample>& samples, double timestamp) {
  if (samples.empty()) {
    return std::nullopt;
  }
  // 覆盖范围之外不外插：真值缺失的帧应当退回运动模型，而不是拿边界位姿顶着用。
  if (timestamp < samples.front().timestamp || timestamp > samples.back().timestamp) {
    return std::nullopt;
  }

  const auto upper = std::lower_bound(samples.begin(), samples.end(), timestamp,
                                      [](const TrajectorySample& sample, double value) {
                                        return sample.timestamp < value;
                                      });
  if (upper == samples.begin()) {
    return samples.front().pose;
  }
  if (upper == samples.end()) {
    return samples.back().pose;
  }
  const TrajectorySample& after = *upper;
  const TrajectorySample& before = *(upper - 1);
  const double span = after.timestamp - before.timestamp;
  if (span <= 0.0) {
    return after.pose;
  }
  const double alpha = (timestamp - before.timestamp) / span;

  Eigen::Quaterniond rotation = rotationOf(before.pose).slerp(alpha, rotationOf(after.pose));
  rotation.normalize();

  utils::Mat4 pose = utils::identityTransform();
  pose.block<3, 3>(0, 0) = rotation.toRotationMatrix();
  pose.block<3, 1>(0, 3) =
      (1.0 - alpha) * before.pose.block<3, 1>(0, 3) + alpha * after.pose.block<3, 1>(0, 3);
  return pose;
}

}  // namespace sfc_slam::io
