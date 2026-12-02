/**
 * @file depth_fold.cpp
 * @brief 深度样本回灌地图点位置的实现（见 depth_fold.h 的动机说明）。
 */

#include "mapping/depth_fold.h"

#include <cmath>
#include <optional>

#include "map/map.h"
#include "map/map_point.h"

namespace sfc_slam::mapping {

namespace {

/// 样本在世界系下的位置：T_world_camera * (bearing * depth)。
Eigen::Vector3d worldFromDepth(const utils::Mat4& pose, const Eigen::Vector3d& bearing,
                               double depth) {
  const Eigen::Vector3d pointCamera = bearing * depth;
  return utils::rotationOf(pose) * pointCamera + utils::translationOf(pose);
}

/// 像素距离是否在上限内（`limit <= 0` 视为不检查）。
bool withinReprojection(const camera::Camera& camera, const utils::Mat4& pose,
                        const Eigen::Vector3d& pointWorld, const Eigen::Vector2d& pixel,
                        double limit) {
  if (!(limit > 0.0)) {
    return true;
  }
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
  const std::optional<Eigen::Vector2d> projected = camera.project(pointCamera);
  if (!projected.has_value()) {
    return false;
  }
  return (*projected - pixel).norm() <= limit;
}

}  // namespace

DepthFoldSummary foldTrackingDepths(map::Map& map, const camera::Camera& camera,
                                   const utils::Mat4& pose, const std::vector<DepthFoldSample>& samples,
                                   const DepthFoldConfig& config) {
  DepthFoldSummary summary;
  if (!config.enabled) {
    return summary;
  }
  summary.samples = samples.size();
  for (const DepthFoldSample& sample : samples) {
    if (!(sample.depthMeters > 0.0) || !std::isfinite(sample.depthMeters)) {
      ++summary.skippedNoDepth;
      continue;
    }
    map::MapPoint* point = map.mapPoint(sample.pointId);
    if (point == nullptr) {
      ++summary.skippedNoPoint;
      continue;
    }
    if (config.maxObservationsToFold != 0 &&
        point->observationCount() > config.maxObservationsToFold) {
      ++summary.skippedObservationCount;
      continue;
    }
    const Eigen::Vector3d fromDepth = worldFromDepth(pose, sample.bearing, sample.depthMeters);
    if (!fromDepth.allFinite()) {
      ++summary.skippedNoDepth;
      continue;
    }
    // 复核用的是「点当前位置」，所以门限顺序有意义：先比距离（判错挂），再比
    // 重投影（判外点）。反过来的话，一个已经被拖偏的点会先被重投影判成外点，
    // 错挂的原因就查不出来了。
    if (!(config.maxPositionDeltaMeters > 0.0) ||
        (fromDepth - point->position()).norm() > config.maxPositionDeltaMeters) {
      ++summary.skippedDelta;
      continue;
    }
    if (!withinReprojection(camera, pose, point->position(), sample.pixel,
                            config.maxReprojectionPixels)) {
      ++summary.skippedReprojection;
      continue;
    }
    point->foldDepthObservation(fromDepth);
    ++summary.folded;
  }
  return summary;
}

}  // namespace sfc_slam::mapping
