#include "mapping/local_culling.h"

#include <algorithm>
#include <cstddef>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"

namespace sfc_slam {
namespace mapping {
namespace {

/**
 * @brief 数一个地图点上还有多少个「活着」的观测帧。
 * @param mapPoint 待统计的地图点。
 * @return 未被标记为坏的关键帧数。
 *
 * 不能用 MapPoint::observationCount()：那是观测条数，包含已判坏的帧。坏帧不再贡献任何约束，
 * 把它算进「已充分约束」会让冗余比例虚高，把该保留的帧判成冗余。
 */
std::size_t liveObserverCount(const map::MapPoint& mapPoint) {
  std::size_t count = 0;
  for (const map::KeyFrame* observer : mapPoint.observingKeyFrames()) {
    if (observer != nullptr && !observer->isBad()) {
      ++count;
    }
  }
  return count;
}

double ratioOf(std::size_t numerator, std::size_t denominator) {
  if (denominator == 0) {
    return 0.0;
  }
  return static_cast<double>(numerator) / static_cast<double>(denominator);
}

CullingError makeError(CullingErrorCode code, std::string message) {
  CullingError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/**
 * @brief 收集要摘除的地图点编号（先全部判定，再统一执行）。
 * @param map 目标地图。
 * @param config 提供 minObservationsPerPoint。
 * @param summary 累计 examinedMapPoints，并接收被摘除的编号。
 * @return 需要摘除的编号列表，按编号升序。
 */
std::vector<std::uint64_t> collectWeakMapPoints(map::Map& map, const LocalCullingConfig& config,
                                               CullingSummary& summary) {
  std::vector<std::uint64_t> doomed;
  for (const map::MapPoint* mapPoint : map.mapPoints()) {
    if (mapPoint == nullptr) {
      continue;
    }
    ++summary.examinedMapPoints;
    if (liveObserverCount(*mapPoint) < config.minObservationsPerPoint) {
      doomed.push_back(mapPoint->id());
    }
  }
  std::sort(doomed.begin(), doomed.end());
  return doomed;
}

/**
 * @brief 按编号摘除地图点，并在摘除前置上坏点标记。
 * @param map 目标地图。
 * @param ids 待摘除的编号。
 * @param summary 接收实际摘除成功的编号。
 *
 * 先 setBad 再 erase 是 map 模块约定的分工：Map 只负责摘除与维护共视图，不判断「这个点该不该死」；
 * 判定属于局部建图。置坏还能让并发的跟踪立刻跳过它，而不是等 erase 生效。
 */
void eraseMapPointsById(map::Map& map, const std::vector<std::uint64_t>& ids, CullingSummary& summary) {
  for (const std::uint64_t id : ids) {
    map::MapPoint* mapPoint = map.mapPoint(id);
    if (mapPoint == nullptr) {
      continue;
    }
    mapPoint->setBad();
    if (map.eraseMapPoint(mapPoint)) {
      summary.removedMapPointIds.push_back(id);
    }
  }
}

/**
 * @brief 收集候选关键帧：当前帧的共视邻居，排除坏帧与自身。
 * @param map 目标地图。
 * @param current 当前关键帧。
 * @param maxCount 邻居上限。
 * @return 候选列表，顺序沿用 bestCovisibilityKeyFrames（权重降序、并列按编号升序）。
 */
std::vector<map::KeyFrame*> collectCandidates(map::Map& map, const map::KeyFrame& current,
                                              std::size_t maxCount) {
  std::vector<map::KeyFrame*> candidates;
  for (const map::KeyFrame* neighbour : map.bestCovisibilityKeyFrames(&current, maxCount)) {
    if (neighbour == nullptr || neighbour->id() == current.id() || neighbour->isBad()) {
      continue;
    }
    map::KeyFrame* writable = map.keyFrame(neighbour->id());
    if (writable != nullptr) {
      candidates.push_back(writable);
    }
  }
  return candidates;
}

struct PendingRemoval {
  map::KeyFrame* keyFrame = nullptr;
  double redundantRatio = 0.0;
};

/**
 * @brief 对候选帧逐个判定，收集要摘除的那些。
 * @param candidates 候选帧。
 * @param config 判定配置。
 * @param examined 累计 examinedKeyFrames。
 * @return 待摘除项，比例降序（先摘冗余得最彻底的）。
 */
std::vector<PendingRemoval> collectRedundantKeyFrames(const std::vector<map::KeyFrame*>& candidates,
                                                      const LocalCullingConfig& config,
                                                      std::size_t& examined) {
  std::vector<PendingRemoval> doomed;
  for (map::KeyFrame* candidate : candidates) {
    if (candidate == nullptr) {
      continue;
    }
    ++examined;
    const KeyFrameCullingDecision decision = decideKeyFrameRemoval(inspectKeyFrame(*candidate, config), config);
    if (!decision.remove) {
      continue;
    }
    PendingRemoval pending;
    pending.keyFrame = candidate;
    pending.redundantRatio = decision.redundantRatio;
    doomed.push_back(pending);
  }
  std::sort(doomed.begin(), doomed.end(), [](const PendingRemoval& lhs, const PendingRemoval& rhs) {
    if (lhs.redundantRatio != rhs.redundantRatio) {
      return lhs.redundantRatio > rhs.redundantRatio;
    }
    return lhs.keyFrame->id() < rhs.keyFrame->id();
  });
  return doomed;
}

/**
 * @brief 按快照摘除关键帧。
 * @param map 目标地图。
 * @param doomed 待摘除项。
 * @param summary 接收实际摘除成功的编号。
 *
 * 置坏先于 erase：Map::eraseKeyFrame 之后对象立即析构，若还留着观测就会让别处的
 * 「共视邻居」查询短暂指向已死对象；置坏让这些查询立刻把它滤掉。
 */
void eraseKeyFrames(map::Map& map, const std::vector<PendingRemoval>& doomed, CullingSummary& summary) {
  for (const PendingRemoval& pending : doomed) {
    if (pending.keyFrame == nullptr) {
      continue;
    }
    const std::uint64_t id = pending.keyFrame->id();
    pending.keyFrame->setBad();
    if (map.eraseKeyFrame(pending.keyFrame)) {
      summary.removedKeyFrameIds.push_back(id);
      spdlog::debug("LocalCulling: 摘除冗余关键帧 {}（冗余比例 {:.2f}）", id, pending.redundantRatio);
    }
  }
}

}  // namespace

std::string KeyFrameCullingDecision::describe() const {
  switch (reason) {
    case CullingReason::kRemoved:
      return "冗余比例 " + std::to_string(redundantRatio) + " 达到阈值，剔除";
    case CullingReason::kCurrentKeyFrame:
      return "当前关键帧，恒不剔除";
    case CullingReason::kAlreadyBad:
      return "已标记为坏帧，跳过";
    case CullingReason::kTooFewObservations:
      return "有效地图点太少，冗余比例没有统计意义";
    case CullingReason::kRatioBelowThreshold:
      return "冗余比例 " + std::to_string(redundantRatio) + " 未达阈值";
  }
  return "未知原因";
}

std::string CullingError::describe() const {
  return message;
}

std::string validateLocalCullingConfig(const LocalCullingConfig& config) {
  if (config.minObservationsPerPoint < 1) {
    return "minObservationsPerPoint 必须大于等于 1";
  }
  if (config.redundantObservationThreshold <= config.minObservationsPerPoint) {
    return "redundantObservationThreshold 必须大于 minObservationsPerPoint";
  }
  if (!(config.redundantKeyFrameRatio >= 0.0) || !(config.redundantKeyFrameRatio <= 1.0)) {
    return "redundantKeyFrameRatio 必须落在 [0, 1] 区间";
  }
  if (config.minKeyFrameObservations < 1) {
    return "minKeyFrameObservations 必须大于等于 1";
  }
  if (config.maxCovisibleKeyFrames < 1) {
    return "maxCovisibleKeyFrames 必须大于等于 1";
  }
  return {};
}

KeyFrameCullingInput inspectKeyFrame(const map::KeyFrame& keyFrame, const LocalCullingConfig& config) {
  KeyFrameCullingInput input;
  input.isBad = keyFrame.isBad();
  for (const map::MapPoint* mapPoint : keyFrame.observedMapPoints()) {
    if (mapPoint == nullptr || mapPoint->isBad()) {
      continue;
    }
    ++input.observedMapPoints;
    if (liveObserverCount(*mapPoint) >= config.redundantObservationThreshold) {
      ++input.redundantMapPoints;
    }
  }
  return input;
}

KeyFrameCullingDecision decideKeyFrameRemoval(const KeyFrameCullingInput& input, const LocalCullingConfig& config) {
  KeyFrameCullingDecision decision;
  decision.redundantRatio = ratioOf(input.redundantMapPoints, input.observedMapPoints);
  if (input.isBad) {
    decision.reason = CullingReason::kAlreadyBad;
    return decision;
  }
  if (input.isCurrentKeyFrame) {
    decision.reason = CullingReason::kCurrentKeyFrame;
    return decision;
  }
  if (input.observedMapPoints < config.minKeyFrameObservations) {
    decision.reason = CullingReason::kTooFewObservations;
    return decision;
  }
  // 严格大于阈值才剔除：等于 0.9 时该帧还有 10% 的点是独有的，摘掉就丢了这部分约束。
  if (!(decision.redundantRatio > config.redundantKeyFrameRatio)) {
    decision.reason = CullingReason::kRatioBelowThreshold;
    return decision;
  }
  decision.remove = true;
  decision.reason = CullingReason::kRemoved;
  return decision;
}

CullingOutcome cullMapPoints(map::Map& map, const LocalCullingConfig& config) {
  const std::string reason = validateLocalCullingConfig(config);
  if (!reason.empty()) {
    return makeError(CullingErrorCode::kInvalidConfig, "LocalCulling: " + reason);
  }
  CullingSummary summary;
  const std::vector<std::uint64_t> doomed = collectWeakMapPoints(map, config, summary);
  eraseMapPointsById(map, doomed, summary);
  spdlog::debug("LocalCulling: 检查 {} 个地图点，摘除 {} 个观测不足的点", summary.examinedMapPoints,
                summary.removedMapPointIds.size());
  return summary;
}

CullingOutcome cullKeyFrames(map::Map& map, const map::KeyFrame& current, const LocalCullingConfig& config) {
  const std::string reason = validateLocalCullingConfig(config);
  if (!reason.empty()) {
    return makeError(CullingErrorCode::kInvalidConfig, "LocalCulling: " + reason);
  }
  if (map.keyFrame(current.id()) != &current) {
    return makeError(CullingErrorCode::kInvalidInput, "LocalCulling: 当前关键帧不属于这张地图");
  }
  CullingSummary summary;
  const std::vector<map::KeyFrame*> candidates =
      collectCandidates(map, current, config.maxCovisibleKeyFrames);
  const std::vector<PendingRemoval> doomed =
      collectRedundantKeyFrames(candidates, config, summary.examinedKeyFrames);
  eraseKeyFrames(map, doomed, summary);
  spdlog::debug("LocalCulling: 检查 {} 个邻域关键帧，摘除 {} 个冗余帧", summary.examinedKeyFrames,
                summary.removedKeyFrameIds.size());
  return summary;
}

CullingOutcome cullLocalMap(map::Map& map, map::KeyFrame& current, const LocalCullingConfig& config) {
  const std::string reason = validateLocalCullingConfig(config);
  if (!reason.empty()) {
    return makeError(CullingErrorCode::kInvalidConfig, "LocalCulling: " + reason);
  }
  CullingOutcome points = cullMapPoints(map, config);
  if (const auto* error = std::get_if<CullingError>(&points)) {
    return *error;
  }
  CullingOutcome frames = cullKeyFrames(map, current, config);
  if (const auto* error = std::get_if<CullingError>(&frames)) {
    return *error;
  }
  CullingSummary merged = std::get<CullingSummary>(std::move(points));
  const CullingSummary& frameSummary = std::get<CullingSummary>(frames);
  merged.removedKeyFrameIds = frameSummary.removedKeyFrameIds;
  merged.examinedKeyFrames = frameSummary.examinedKeyFrames;
  return merged;
}

}  // namespace mapping
}  // namespace sfc_slam
