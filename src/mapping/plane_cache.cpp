/**
 * @file plane_cache.cpp
 * @brief 主导平面量测缓存的实现。
 */

#include "mapping/plane_cache.h"

#include <utility>

#include "map/key_frame.h"

namespace sfc_slam::mapping {

std::optional<PlaneObservation> PlaneCache::lookup(const map::KeyFrame& frame) {
  {
    const std::lock_guard<std::mutex> lock(mMutex);
    const auto found = mEntries.find(frame.id());
    if (found != mEntries.end()) {
      return found->second;
    }
  }
  // 提取放在锁外：RANSAC 是毫秒级，没必要让别的查询排队等它。极端情况下同一帧
  // 会被算两次，结果相同，写回时后到的那份覆盖先到的，不影响正确性。
  std::optional<PlaneObservation> plane;
  if (!frame.depthMeters().empty() && frame.camera() != nullptr) {
    plane = extractDominantPlane(frame.depthMeters(), *frame.camera(), mConfig);
  }
  {
    const std::lock_guard<std::mutex> lock(mMutex);
    mEntries[frame.id()] = plane;
  }
  return plane;
}

std::size_t PlaneCache::size() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mEntries.size();
}

void PlaneCache::clear() {
  const std::lock_guard<std::mutex> lock(mMutex);
  mEntries.clear();
}

}  // namespace sfc_slam::mapping
