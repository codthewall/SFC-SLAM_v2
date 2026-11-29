/**
 * @file local_map.cpp
 * @brief 局部地图取点：参考帧观测点 + 共视邻居观测点，按地图点编号去重。
 */

#include "tracking/local_map.h"

#include <optional>
#include <set>
#include <utility>

#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"

namespace sfc_slam::tracking::detail {

namespace {

/// 把某一帧观测到的点全部追加进候选集（已存在的点跳过）。
void appendFrame(const map::KeyFrame& frame, std::set<std::uint64_t>& seen,
                 std::vector<CandidateMapPoint>& candidates) {
  for (const map::MapPoint* mapPoint : frame.observedMapPoints()) {
    if (mapPoint == nullptr || mapPoint->isBad()) {
      continue;
    }
    const std::optional<std::size_t> featureIndex = frame.featureIndexOf(mapPoint);
    if (!featureIndex.has_value()) {
      continue;
    }
    // 同一个点常被多个共视帧看到；不去重会让一个 3D 点压两三个当前帧特征，
    // PnP 的对应集就带上了重复权重。
    if (!seen.insert(mapPoint->id()).second) {
      continue;
    }
    candidates.push_back(CandidateMapPoint{mapPoint, &frame, *featureIndex});
  }
}

}  // namespace

std::vector<CandidateMapPoint> collectCandidateMapPoints(const LocalMapRequest& request) {
  std::vector<CandidateMapPoint> candidates;
  if (request.reference == nullptr) {
    return candidates;
  }
  std::set<std::uint64_t> seen;
  appendFrame(*request.reference, seen, candidates);
  if (request.map == nullptr || request.maxKeyFrames == 0) {
    return candidates;
  }
  // 邻居按共视权重降序给出，先到的先占坑——权重高的帧与当前视野最像。
  for (const map::KeyFrame* neighbour :
       request.map->bestCovisibilityKeyFrames(request.reference, request.maxKeyFrames)) {
    if (neighbour == nullptr || neighbour == request.reference || neighbour->isBad()) {
      continue;
    }
    appendFrame(*neighbour, seen, candidates);
  }
  return candidates;
}

}  // namespace sfc_slam::tracking::detail
