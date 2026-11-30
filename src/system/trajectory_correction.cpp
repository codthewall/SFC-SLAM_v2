/**
 * @file trajectory_correction.cpp
 * @brief 关键帧修正量 → 逐帧轨迹的实现（旋转 slerp、平移线性，见头文件）。
 */

#include "system/trajectory_correction.h"

#include <algorithm>
#include <cstddef>

#include <Eigen/Geometry>

#include "utils/se3.h"

namespace sfc_slam::system {

namespace {

/// 把一个刚体变换拆成（旋转, 平移），插值时这两部分分别处理。
struct RigidSplit {
  Eigen::Quaterniond rotation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
};

RigidSplit splitRigid(const utils::Mat4& transform) {
  RigidSplit split;
  split.rotation = Eigen::Quaterniond(utils::rotationOf(transform)).normalized();
  split.translation = utils::translationOf(transform);
  return split;
}

utils::Mat4 composeRigid(const Eigen::Quaterniond& rotation, const Eigen::Vector3d& translation) {
  utils::Mat4 transform = utils::identityTransform();
  transform.block<3, 3>(0, 0) = rotation.toRotationMatrix();
  transform.block<3, 1>(0, 3) = translation;
  return transform;
}

/// 在已排序的修正量里找到包住 `timestamp` 的右端点下标（找不到时返回 size）。
std::size_t upperBoundIndex(const std::vector<mapping::KeyFrameCorrection>& corrections, double timestamp) {
  const auto it = std::upper_bound(corrections.begin(), corrections.end(), timestamp,
                                   [](double value, const mapping::KeyFrameCorrection& correction) {
                                     return value < correction.timestamp;
                                   });
  return static_cast<std::size_t>(std::distance(corrections.begin(), it));
}

utils::Mat4 interpolateCorrection(const std::vector<mapping::KeyFrameCorrection>& corrections,
                                  double timestamp) {
  const std::size_t right = upperBoundIndex(corrections, timestamp);
  if (right == 0) {
    return corrections.front().delta;
  }
  if (right >= corrections.size()) {
    return corrections.back().delta;
  }
  const mapping::KeyFrameCorrection& before = corrections[right - 1];
  const mapping::KeyFrameCorrection& after = corrections[right];
  const double span = after.timestamp - before.timestamp;
  const double alpha = span > 1e-9 ? std::clamp((timestamp - before.timestamp) / span, 0.0, 1.0) : 0.0;
  const RigidSplit first = splitRigid(before.delta);
  const RigidSplit second = splitRigid(after.delta);
  return composeRigid(first.rotation.slerp(alpha, second.rotation),
                      (1.0 - alpha) * first.translation + alpha * second.translation);
}

}  // namespace

void applyKeyFrameCorrections(const std::vector<mapping::KeyFrameCorrection>& corrections,
                              std::vector<TrajectoryEntry>& trajectory) {
  if (corrections.empty()) {
    return;
  }
  for (TrajectoryEntry& entry : trajectory) {
    entry.pose = interpolateCorrection(corrections, entry.timestamp) * entry.pose;
  }
}

}  // namespace sfc_slam::system
