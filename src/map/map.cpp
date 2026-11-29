#include "map/map.h"

#include <utility>

namespace sfc_slam::map {
namespace {

/**
 * @brief 收集某个地图点除指定关键帧外的所有观测者。
 *
 * 观测增删都要调整「除自己以外的观测者两两之间」的共视权重，抽出来避免
 * 两条路径各写一遍过滤逻辑而出偏差。
 */
std::vector<const KeyFrame*> otherObservers(const MapPoint& mapPoint,
                                           const KeyFrame* excluded) {
  std::vector<const KeyFrame*> others;
  for (const KeyFrame* observer : mapPoint.observingKeyFrames()) {
    if (observer != excluded) {
      others.push_back(observer);
    }
  }
  return others;
}

}  // namespace

KeyFrame* Map::addKeyFrame(double timestamp, const utils::Mat4& pose,
                           features::Features features, cv::Mat depthMeters,
                           const camera::Camera* camera) {
  const std::uint64_t id = mNextKeyFrameId++;
  auto owned = std::make_shared<KeyFrame>(id, timestamp, pose, std::move(features),
                                          std::move(depthMeters), camera);
  KeyFrame* raw = owned.get();
  mKeyFrames.emplace(id, std::move(owned));
  touch();
  return raw;
}

MapPoint* Map::addMapPoint(const Eigen::Vector3d& position) {
  const std::uint64_t id = mNextMapPointId++;
  auto owned = std::make_shared<MapPoint>(id, position);
  MapPoint* raw = owned.get();
  mMapPoints.emplace(id, std::move(owned));
  touch();
  return raw;
}

bool Map::addObservation(KeyFrame* keyFrame, MapPoint* mapPoint, std::size_t featureIndex) {
  if (keyFrame == nullptr || mapPoint == nullptr) {
    return false;
  }
  // 只比编号不够：两个不同的 Map 各自都会从 1 开始发号，编号撞上不代表是本图
  // 的对象。这里比指针身份，才能真的挡住「把别的图的对象塞进来」。
  const auto frameSlot = mKeyFrames.find(keyFrame->id());
  const auto pointSlot = mMapPoints.find(mapPoint->id());
  if (frameSlot == mKeyFrames.end() || frameSlot->second.get() != keyFrame ||
      pointSlot == mMapPoints.end() || pointSlot->second.get() != mapPoint) {
    return false;
  }

  // 已存在就是纯更新：特征索引可能因为重新匹配而变，但共视权重不该再涨。
  const bool existed = mapPoint->isObservedBy(keyFrame);
  keyFrame->addObservation(mapPoint, featureIndex);
  mapPoint->addObservation(keyFrame, Observation{featureIndex});
  if (!existed) {
    for (const KeyFrame* other : otherObservers(*mapPoint, keyFrame)) {
      mCovisibility.addWeight(keyFrame, other, 1);
    }
  }
  touch();
  return true;
}

bool Map::eraseObservation(KeyFrame* keyFrame, MapPoint* mapPoint) {
  if (keyFrame == nullptr || mapPoint == nullptr) {
    return false;
  }
  if (!mapPoint->isObservedBy(keyFrame)) {
    return false;
  }

  for (const KeyFrame* other : otherObservers(*mapPoint, keyFrame)) {
    mCovisibility.addWeight(keyFrame, other, -1);
  }
  keyFrame->eraseObservation(mapPoint);
  mapPoint->eraseObservation(keyFrame);
  touch();
  return true;
}

bool Map::eraseKeyFrame(KeyFrame* keyFrame) {
  if (keyFrame == nullptr) {
    return false;
  }
  const auto found = mKeyFrames.find(keyFrame->id());
  if (found == mKeyFrames.end() || found->second.get() != keyFrame) {
    return false;
  }

  // 先摘观测：这一步会把与其它帧的共视权重大部分减回去。
  for (const MapPoint* mapPoint : keyFrame->observedMapPoints()) {
    // observedMapPoints 返回 const 指针，而 eraseObservation 要改两边；
    // 用编号取回可写指针，顺便二次确认它仍在图中。
    MapPoint* mutablePoint = mapPoint == nullptr ? nullptr : this->mapPoint(mapPoint->id());
    if (mutablePoint != nullptr) {
      eraseObservation(keyFrame, mutablePoint);
    }
  }
  // eraseObservation 已经按观测对减过权重，这里再兜一次：万一存在只连边
  // 没有观测的残留（历史数据或手工构造），eraseKeyFrame 能保证不留悬挂邻接。
  mCovisibility.eraseKeyFrame(keyFrame);
  mKeyFrames.erase(found);
  touch();
  return true;
}

bool Map::eraseMapPoint(MapPoint* mapPoint) {
  if (mapPoint == nullptr) {
    return false;
  }
  const auto found = mMapPoints.find(mapPoint->id());
  if (found == mMapPoints.end() || found->second.get() != mapPoint) {
    return false;
  }

  // 摘掉本点后，原本「一起看到它」的每一对关键帧共视权重都要减 1。
  // 用两两枚举而不是走 eraseObservation：后者是逐条减，减完最后一对时会
  // 因为 mapPoint 已经没有任何观测而漏掉中间的那些配对。
  const std::vector<const KeyFrame*> observers = mapPoint->observingKeyFrames();
  for (std::size_t i = 0; i < observers.size(); ++i) {
    for (std::size_t j = i + 1; j < observers.size(); ++j) {
      mCovisibility.addWeight(observers[i], observers[j], -1);
    }
  }
  for (const KeyFrame* observer : observers) {
    KeyFrame* mutableFrame = observer == nullptr ? nullptr : keyFrame(observer->id());
    if (mutableFrame != nullptr) {
      mutableFrame->eraseObservation(mapPoint);
    }
  }
  // 这里不再 setBad()：Map 是唯一所有者，erase 之后对象立即析构，标标记无人能看到。
  // 「坏点」这个状态由 LocalMapping 在请求摘除**之前**自己置上（P7.3），
  // 那是给同一帧内还在读它的代码看的。
  mMapPoints.erase(found);
  touch();
  return true;
}

KeyFrame* Map::keyFrame(std::uint64_t id) const {
  if (id == 0) {
    return nullptr;
  }
  const auto found = mKeyFrames.find(id);
  return found == mKeyFrames.end() ? nullptr : found->second.get();
}

MapPoint* Map::mapPoint(std::uint64_t id) const {
  if (id == 0) {
    return nullptr;
  }
  const auto found = mMapPoints.find(id);
  return found == mMapPoints.end() ? nullptr : found->second.get();
}

std::vector<const KeyFrame*> Map::keyFrames() const {
  std::vector<const KeyFrame*> result;
  result.reserve(mKeyFrames.size());
  for (const auto& [id, keyFrame] : mKeyFrames) {
    result.push_back(keyFrame.get());
  }
  return result;
}

std::vector<const MapPoint*> Map::mapPoints() const {
  std::vector<const MapPoint*> result;
  result.reserve(mMapPoints.size());
  for (const auto& [id, mapPoint] : mMapPoints) {
    result.push_back(mapPoint.get());
  }
  return result;
}

std::vector<const KeyFrame*> Map::bestCovisibilityKeyFrames(const KeyFrame* keyFrame,
                                                           std::size_t maxCount) const {
  std::vector<const KeyFrame*> result;
  for (const auto& [neighbor, weight] : mCovisibility.bestNeighbors(keyFrame, maxCount)) {
    result.push_back(neighbor);
  }
  return result;
}

}  // namespace sfc_slam::map
