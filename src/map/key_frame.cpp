#include "map/key_frame.h"

#include <algorithm>
#include <utility>

#include "map/map_point.h"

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
  // 同 MapPoint::observingKeyFrames：std::map 的键是指针，遍历给的是地址序。
  // 对外承诺「按编号升序」，这里补排序，避免调用方拿到随分配器变化的结果。
  std::sort(mapPoints.begin(), mapPoints.end(),
            [](const MapPoint* lhs, const MapPoint* rhs) { return lhs->id() < rhs->id(); });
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
