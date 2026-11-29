#include "map/map_point.h"

#include <algorithm>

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
  return keyFrames;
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
