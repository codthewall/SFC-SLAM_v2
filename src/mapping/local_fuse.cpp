/**
 * @file local_fuse.cpp
 * @brief 局部融合：把邻居帧已观测的地图点关联到新关键帧。
 */

#include "mapping/local_fuse.h"

#include <spdlog/spdlog.h>

#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "map/map_point.h"
#include "mapping/local_match.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {

namespace {

/// 投影落到图像上并返回像素坐标；点在相机后方或落在畸变域外返回 nullopt。
std::optional<Eigen::Vector2d> projectToPixel(const camera::Camera& camera, const utils::Mat4& pose,
                                             const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
  return camera.project(pointCamera);
}

/// 收集候选点：种子帧与共视邻居观测到的、本帧还没观测的、未被标记为坏的点。
///
/// 用 `std::map` 按编号去重：同一个点常被多个邻居共同观测，重复检查只会让统计
/// 数字虚高，也会让日志里「检查了多少点」失去意义。
std::vector<map::MapPoint*> collectCandidatePoints(map::Map& map, const map::KeyFrame& keyFrame,
                                                   const map::KeyFrame* seedFrame,
                                                   std::size_t maxNeighbours) {
  std::map<std::uint64_t, map::MapPoint*> candidates;

  // 种子帧先行：新插入的关键帧在共视图里还是孤点，只靠邻居会拿到空集。
  std::vector<const map::KeyFrame*> sources;
  if (seedFrame != nullptr) {
    sources.push_back(seedFrame);
  }
  for (const map::KeyFrame* neighbour : map.bestCovisibilityKeyFrames(&keyFrame, maxNeighbours)) {
    sources.push_back(neighbour);
  }

  for (const map::KeyFrame* source : sources) {
    if (source == nullptr || source->isBad()) {
      continue;
    }
    for (const map::MapPoint* observed : source->observedMapPoints()) {
      if (observed == nullptr || observed->isBad() || keyFrame.observes(observed)) {
        continue;
      }
      map::MapPoint* writable = map.mapPoint(observed->id());
      if (writable != nullptr) {
        candidates.emplace(writable->id(), writable);
      }
    }
  }
  std::vector<map::MapPoint*> points;
  points.reserve(candidates.size());
  for (const auto& entry : candidates) {
    points.push_back(entry.second);
  }
  return points;
}

/// 在半径内找最近的空余特征；没有候选返回 nullopt。
///
/// 只比像素距离、不比描述子：`MapPoint` 不存描述子（它被多帧观测过，本质上是
/// 一簇），所以融合只能靠几何。半径取小是为了「宁可漏挂也不错挂」——错挂会让
/// 地图点绑定到错误像素，后续 BA 会把位置拉歪而且再也纠不回来。
std::optional<std::size_t> nearestFreeFeature(const map::KeyFrame& keyFrame,
                                              const std::vector<bool>& occupied,
                                              const Eigen::Vector2d& pixel, double radiusSquared) {
  const std::vector<features::KeyPoint>& keyPoints = keyFrame.features().keyPoints;
  double bestDistance = radiusSquared;
  std::optional<std::size_t> best;
  for (std::size_t index = 0; index < keyPoints.size(); ++index) {
    if (occupied[index]) {
      continue;
    }
    const double distance = (keyPoints[index].pixel - pixel).squaredNorm();
    if (distance <= bestDistance) {
      // 用 `<=` 而不是 `<`：并列时保留编号更小的特征，结果与遍历顺序无关。
      bestDistance = distance;
      best = index;
    }
  }
  return best;
}

}  // namespace

std::string validateLocalFuseConfig(const LocalFuseConfig& config) {
  if (config.maxCovisibleKeyFrames == 0) {
    return "maxCovisibleKeyFrames 必须大于等于 1";
  }
  if (!std::isfinite(config.searchRadiusPixels) || !(config.searchRadiusPixels > 0.0)) {
    return "searchRadiusPixels 必须是大于 0 的有限值";
  }
  if (!std::isfinite(config.minDepthMeters) || config.minDepthMeters < 0.0) {
    return "minDepthMeters 必须是非负的有限值";
  }
  return {};
}

LocalFuseSummary fuseNewKeyFrame(map::Map& map, const map::KeyFrame& keyFrame,
                                 const map::KeyFrame* seedFrame, const LocalFuseConfig& config) {
  LocalFuseSummary summary;
  const camera::Camera* camera = keyFrame.camera();
  if (camera == nullptr || keyFrame.features().empty()) {
    return summary;
  }
  if (!validateLocalFuseConfig(config).empty()) {
    spdlog::warn("LocalFuse: 参数非法，跳过融合");
    return summary;
  }

  // 占用掩码一次算好：融合途中会不断新增观测，边遍历边查会让结果依赖遍历顺序。
  std::vector<bool> occupied = detail::mappedFeatureMask(keyFrame);
  const std::vector<map::MapPoint*> candidates =
      collectCandidatePoints(map, keyFrame, seedFrame, config.maxCovisibleKeyFrames);
  const double radiusSquared = config.searchRadiusPixels * config.searchRadiusPixels;

  for (map::MapPoint* point : candidates) {
    ++summary.examinedPoints;
    const Eigen::Vector3d position = point->position();
    const std::optional<Eigen::Vector2d> pixel =
        projectToPixel(*camera, keyFrame.pose(), position);
    if (!pixel.has_value()) {
      ++summary.skippedProjection;
      continue;
    }
    // 深度检查放在投影之后：`project` 已排除相机后方的点，但极近的点虽然投得上、
    // 像素位置却对噪声极敏感，挂上去等于给 BA 一条错误约束。
    const Eigen::Vector3d pointCamera = utils::rotationOf(keyFrame.pose()).transpose() *
                                        (position - utils::translationOf(keyFrame.pose()));
    if (!(pointCamera.z() > config.minDepthMeters)) {
      ++summary.skippedProjection;
      continue;
    }
    const std::optional<std::size_t> feature =
        nearestFreeFeature(keyFrame, occupied, *pixel, radiusSquared);
    if (!feature.has_value()) {
      ++summary.skippedNoFeature;
      continue;
    }
    if (map.addObservation(map.keyFrame(keyFrame.id()), point, *feature)) {
      occupied[*feature] = true;
      ++summary.addedObservations;
    } else {
      ++summary.skippedNoFeature;
    }
  }

  spdlog::debug("LocalFuse: 关键帧 {} 融合完成，检查 {} 点，新增 {} 观测", keyFrame.id(),
                summary.examinedPoints, summary.addedObservations);
  return summary;
}

}  // namespace sfc_slam::mapping
