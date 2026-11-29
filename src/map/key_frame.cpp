#include "map/key_frame.h"

#include <utility>

namespace sfc_slam::map {

KeyFrame::KeyFrame(std::uint64_t id, double timestamp, const utils::Mat4& pose,
                   features::Features features, cv::Mat depthMeters,
                   const camera::Camera* camera)
    : mId(id),
      mTimestamp(timestamp),
      mPose(pose),
      mFeatures(std::move(features)),
      mDepthMeters(std::move(depthMeters)),
      mCamera(camera) {}

bool KeyFrame::observes(const MapPoint* mapPoint) const {
  return mObservations.find(mapPoint) != mObservations.end();
}

std::optional<std::size_t> KeyFrame::featureIndexOf(const MapPoint* mapPoint) const {
  const auto found = mObservations.find(mapPoint);
  if (found == mObservations.end()) {
    return std::nullopt;
  }
  return found->second;
}

std::vector<const MapPoint*> KeyFrame::observedMapPoints() const {
  std::vector<const MapPoint*> mapPoints;
  mapPoints.reserve(mObservations.size());
  for (const auto& [mapPoint, featureIndex] : mObservations) {
    mapPoints.push_back(mapPoint);
  }
  return mapPoints;
}

void KeyFrame::addObservation(const MapPoint* mapPoint, std::size_t featureIndex) {
  if (mapPoint == nullptr) {
    return;
  }
  mObservations[mapPoint] = featureIndex;
}

void KeyFrame::eraseObservation(const MapPoint* mapPoint) {
  mObservations.erase(mapPoint);
}

}  // namespace sfc_slam::map
