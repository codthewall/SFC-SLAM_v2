#include "map/map_point.h"

#include <algorithm>

#include "map/key_frame.h"

namespace sfc_slam::map {

MapPoint::MapPoint(std::uint64_t id, const Eigen::Vector3d& position)
    : mId(id), mPosition(position) {}

bool MapPoint::isObservedBy(const KeyFrame* keyFrame) const {
  return mObservations.find(keyFrame) != mObservations.end();
}

std::optional<Observation> MapPoint::observationOf(const KeyFrame* keyFrame) const {
  const auto found = mObservations.find(keyFrame);
  if (found == mObservations.end()) {
    return std::nullopt;
  }
  return found->second;
}

std::vector<const KeyFrame*> MapPoint::observingKeyFrames() const {
  std::vector<const KeyFrame*> keyFrames;
  keyFrames.reserve(mObservations.size());
  for (const auto& [keyFrame, observation] : mObservations) {
    keyFrames.push_back(keyFrame);
  }
  // 容器以指针为键，遍历顺序是地址序而非编号序；局部建图按编号取共视邻域，
  // 顺序必须稳定（否则同一份地图在不同进程里跑出不同结果），这里按编号重排。
  std::sort(keyFrames.begin(), keyFrames.end(),
            [](const KeyFrame* lhs, const KeyFrame* rhs) { return lhs->id() < rhs->id(); });
  return keyFrames;
}

void MapPoint::foldDepthObservation(const Eigen::Vector3d& positionFromDepth) {
  if (!positionFromDepth.allFinite()) {
    return;
  }
  ++mDepthObservationCount;
  const double weight = 1.0 / static_cast<double>(mDepthObservationCount);
  mPosition += weight * (positionFromDepth - mPosition);
}

void MapPoint::addObservation(const KeyFrame* keyFrame, const Observation& observation) {
  if (keyFrame == nullptr) {
    return;
  }
  mObservations[keyFrame] = observation;
}

void MapPoint::eraseObservation(const KeyFrame* keyFrame) {
  mObservations.erase(keyFrame);
}

}  // namespace sfc_slam::map
