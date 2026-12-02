#include "system/map_connectivity.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <string>
#include <utility>

#include <spdlog/spdlog.h>

#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"

namespace sfc_slam {
namespace system {

namespace {

// 跨度分桶的下界（关键帧序号差）。0/1/2/4/8/16/32 是 2 的幂，
// 因为「多跳共视」的收益本来就是对数的：间距翻倍，约束强度才明显变化。
constexpr std::size_t kSpanEdges[] = {0U, 1U, 2U, 4U, 8U, 16U, 32U};
constexpr std::size_t kSpanEdgeCount = sizeof(kSpanEdges) / sizeof(kSpanEdges[0]);

// 帧对间距的分桶同理，但上限开到 128：fr2 有 236 个关键帧，
// 只有超过这个量级的帧对才算「真的把两头系住了」。
constexpr std::size_t kPairGapEdges[] = {1U, 2U, 4U, 8U, 16U, 32U, 64U, 128U};
constexpr std::size_t kPairGapEdgeCount = sizeof(kPairGapEdges) / sizeof(kPairGapEdges[0]);

/** @brief 返回 value 在分桶里的下标（落在 [edges[i], edges[i+1]) 的第 i 桶，超出归最后一桶）。 */
std::size_t bucketIndex(const std::size_t* edges, std::size_t edgeCount, std::size_t value) {
  for (std::size_t index = 0; index + 1 < edgeCount; ++index) {
    if (value < edges[index + 1]) {
      return index;
    }
  }
  return edgeCount - 1;
}

/** @brief 生成分桶标签，例如 "0"、"1"、"2-3"、"32+"。 */
std::string bucketLabel(const std::size_t* edges, std::size_t edgeCount, std::size_t index) {
  const std::size_t lower = edges[index];
  if (index + 1 >= edgeCount) {
    return std::to_string(lower) + "+";
  }
  const std::size_t upper = edges[index + 1] - 1;
  if (upper <= lower) {
    return std::to_string(lower);
  }
  return std::to_string(lower) + "-" + std::to_string(upper);
}

}  // namespace

void ConnectivityBucket::add(double value) {
  ++count;
  sum += value;
}

double ConnectivityBucket::mean() const {
  if (count == 0) {
    return 0.0;
  }
  return sum / static_cast<double>(count);
}

double MapConnectivityReport::longRangePairRatio() const {
  if (framePairsTotal == 0) {
    return 0.0;
  }
  return static_cast<double>(longRangeFramePairs) / static_cast<double>(framePairsTotal);
}

MapConnectivityReport collectMapConnectivity(const map::Map& map, const MapConnectivityConfig& config) {
  MapConnectivityReport report;
  report.longRangeKeyFrameGap = config.longRangeKeyFrameGap;

  // 关键帧序号不是连续的（剔除会留洞），所以先建「地图里第几个关键帧」的映射，
  // 跨度按这个拓扑位置算而不是按 id 差值——否则一次剔除就能把跨度虚高几十。
  const std::vector<const map::KeyFrame*> keyFrames = map.keyFrames();
  report.keyFrames = keyFrames.size();
  std::map<const map::KeyFrame*, std::size_t> positionOf;
  for (std::size_t index = 0; index < keyFrames.size(); ++index) {
    positionOf.emplace(keyFrames[index], index);
  }

  report.bySpan.resize(kSpanEdgeCount);
  report.byPairGap.resize(kPairGapEdgeCount);

  // 帧对共享点数：pair(first, second) -> 共享的地图点数，first < second。
  std::map<std::pair<std::size_t, std::size_t>, std::size_t> pairCounts;
  std::vector<bool> hasLongRangeLink(keyFrames.size(), false);

  for (const map::MapPoint* point : map.mapPoints()) {
    if (point == nullptr || point->isBad()) {
      continue;
    }
    // 单遍收集观测者的拓扑位置，之后所有统计都在这份小列表上做——
    // 不要再回去调用 point->observingKeyFrames()，那是另一遍遍历。
    std::vector<std::size_t> observers;
    observers.reserve(point->observationCount());
    for (const map::KeyFrame* frame : point->observingKeyFrames()) {
      if (frame == nullptr || frame->isBad()) {
        continue;
      }
      const auto slot = positionOf.find(frame);
      if (slot == positionOf.end()) {
        continue;
      }
      observers.push_back(slot->second);
    }
    if (observers.empty()) {
      continue;
    }
    ++report.mapPoints;
    report.observations += observers.size();

    std::sort(observers.begin(), observers.end());
    const std::size_t span = observers.back() - observers.front();
    report.bySpan[bucketIndex(kSpanEdges, kSpanEdgeCount, span)].add(static_cast<double>(span));

    if (observers.size() == 1U) {
      ++report.singleObserverPoints;
    }
    if (span >= config.longRangeKeyFrameGap) {
      ++report.longRangePoints;
      hasLongRangeLink[observers.front()] = true;
      hasLongRangeLink[observers.back()] = true;
    }

    // 只有两个及以上观测者才有帧对；跨度大的点产生的每一对都记一次。
    for (std::size_t outer = 0; outer < observers.size(); ++outer) {
      for (std::size_t inner = outer + 1; inner < observers.size(); ++inner) {
        ++pairCounts[std::make_pair(observers[outer], observers[inner])];
      }
    }
  }

  for (const auto& entry : pairCounts) {
    const std::size_t gap = entry.first.second - entry.first.first;
    report.byPairGap[bucketIndex(kPairGapEdges, kPairGapEdgeCount, gap)]
        .add(static_cast<double>(entry.second));
    ++report.framePairsTotal;
    if (gap >= config.longRangeKeyFrameGap) {
      ++report.longRangeFramePairs;
    }
  }

  for (const bool linked : hasLongRangeLink) {
    if (linked) {
      ++report.keyFramesWithLongRangeLink;
    }
  }
  return report;
}

void logMapConnectivity(const MapConnectivityReport& report) {
  if (report.keyFrames == 0 || report.mapPoints == 0) {
    spdlog::info("连通性: 地图为空，跳过");
    return;
  }

  spdlog::info("连通性: {} 关键帧 / {} 地图点 / {} 条观测（平均每点 {:.2f} 次）",
               report.keyFrames, report.mapPoints, report.observations,
               static_cast<double>(report.observations) / static_cast<double>(report.mapPoints));
  spdlog::info("连通性: 单观测点 {}（{:.1f}%），跨度 ≥ {} 的长程点 {}（{:.1f}%），"
               "带长程链路的关键帧 {}（{:.1f}%）",
               report.singleObserverPoints,
               100.0 * static_cast<double>(report.singleObserverPoints)
                   / static_cast<double>(report.mapPoints),
               report.longRangeKeyFrameGap, report.longRangePoints,
               100.0 * static_cast<double>(report.longRangePoints)
                   / static_cast<double>(report.mapPoints),
               report.keyFramesWithLongRangeLink,
               100.0 * static_cast<double>(report.keyFramesWithLongRangeLink)
                   / static_cast<double>(report.keyFrames));
  spdlog::info("连通性: 有共享点的帧对 {}，其中间距 ≥ {} 的 {}（{:.2f}%）",
               report.framePairsTotal, report.longRangeKeyFrameGap, report.longRangeFramePairs,
               100.0 * report.longRangePairRatio());

  // 跨度分布用「点数占比 + 平均跨度」一起看：只有点数多而跨度小，说明全是短链。
  spdlog::info("连通性: 地图点按共视跨度分布");
  for (std::size_t index = 0; index < report.bySpan.size(); ++index) {
    const ConnectivityBucket& bucket = report.bySpan[index];
    if (bucket.count == 0) {
      continue;
    }
    spdlog::info("连通性:   跨度 {:>6}  {:>7} 点  占比 {:>5.1f}%  平均跨度 {:.2f}",
                 bucketLabel(kSpanEdges, kSpanEdgeCount, index), bucket.count,
                 100.0 * static_cast<double>(bucket.count) / static_cast<double>(report.mapPoints),
                 bucket.mean());
  }

  spdlog::info("连通性: 帧对按序号差分布（每对平均共享点数）");
  for (std::size_t index = 0; index < report.byPairGap.size(); ++index) {
    const ConnectivityBucket& bucket = report.byPairGap[index];
    if (bucket.count == 0) {
      continue;
    }
    spdlog::info("连通性:   间距 {:>6}  {:>7} 对  占比 {:>5.1f}%  每对 {:.2f} 点",
                 bucketLabel(kPairGapEdges, kPairGapEdgeCount, index), bucket.count,
                 100.0 * static_cast<double>(bucket.count)
                     / static_cast<double>(report.framePairsTotal),
                 bucket.mean());
  }
}

}  // namespace system
}  // namespace sfc_slam
