#include "map/covisibility_graph.h"

#include <algorithm>

#include "map/key_frame.h"

namespace sfc_slam::map {
namespace {

/**
 * @brief 邻居排序：权重降序，权重相同时按关键帧编号升序。
 *
 * 并列时用编号兜底是必须的——否则同一份观测数据在不同运行下可能给出不同的
 * 邻居顺序，局部建图取前 N 个邻居的结果随之漂移，问题会伪装成「精度不稳」。
 */
bool neighborLess(const CovisibilityGraph::Neighbor& lhs,
                  const CovisibilityGraph::Neighbor& rhs) {
  if (lhs.second != rhs.second) {
    return lhs.second > rhs.second;
  }
  return lhs.first->id() < rhs.first->id();
}

}  // namespace

void CovisibilityGraph::addWeight(const KeyFrame* first, const KeyFrame* second, int delta) {
  if (first == nullptr || second == nullptr || first == second || delta == 0) {
    return;
  }

  auto applyDelta = [delta](std::map<const KeyFrame*, std::map<const KeyFrame*, int>>& adjacency,
                            const KeyFrame* from, const KeyFrame* to) {
    auto node = adjacency.find(from);
    if (node == adjacency.end()) {
      node = adjacency.emplace(from, std::map<const KeyFrame*, int>{}).first;
    }
    const int updated = node->second[to] + delta;
    if (updated > 0) {
      node->second[to] = updated;
    } else {
      node->second.erase(to);
    }
    // 邻接表空了就连节点一起摘掉，不留权重为 0 的残留：nodeCount 与
    // edgeCount 才是可断言的数字。
    if (node->second.empty()) {
      adjacency.erase(node);
    }
  };

  applyDelta(mAdjacency, first, second);
  applyDelta(mAdjacency, second, first);
}

void CovisibilityGraph::eraseKeyFrame(const KeyFrame* keyFrame) {
  if (keyFrame == nullptr) {
    return;
  }

  const auto node = mAdjacency.find(keyFrame);
  if (node == mAdjacency.end()) {
    return;
  }

  // 先复制一份邻居列表再改，否则边遍历边删除同一个容器。
  const std::vector<const KeyFrame*> adjacent = [&node]() {
    std::vector<const KeyFrame*> collected;
    collected.reserve(node->second.size());
    for (const auto& [neighbor, weight] : node->second) {
      collected.push_back(neighbor);
    }
    return collected;
  }();

  for (const KeyFrame* neighbor : adjacent) {
    const auto other = mAdjacency.find(neighbor);
    if (other == mAdjacency.end()) {
      continue;
    }
    other->second.erase(keyFrame);
    if (other->second.empty()) {
      mAdjacency.erase(other);
    }
  }
  mAdjacency.erase(keyFrame);
}

int CovisibilityGraph::weight(const KeyFrame* first, const KeyFrame* second) const {
  if (first == nullptr || second == nullptr) {
    return 0;
  }
  const auto node = mAdjacency.find(first);
  if (node == mAdjacency.end()) {
    return 0;
  }
  const auto edge = node->second.find(second);
  return edge == node->second.end() ? 0 : edge->second;
}

bool CovisibilityGraph::hasEdge(const KeyFrame* first, const KeyFrame* second) const {
  return weight(first, second) > 0;
}

std::vector<CovisibilityGraph::Neighbor> CovisibilityGraph::neighbors(
    const KeyFrame* keyFrame) const {
  std::vector<Neighbor> result;
  if (keyFrame == nullptr) {
    return result;
  }
  const auto node = mAdjacency.find(keyFrame);
  if (node == mAdjacency.end()) {
    return result;
  }

  result.reserve(node->second.size());
  for (const auto& [neighbor, weight] : node->second) {
    result.emplace_back(neighbor, weight);
  }
  std::sort(result.begin(), result.end(), neighborLess);
  return result;
}

std::vector<CovisibilityGraph::Neighbor> CovisibilityGraph::bestNeighbors(
    const KeyFrame* keyFrame, std::size_t maxCount) const {
  std::vector<Neighbor> result = neighbors(keyFrame);
  if (result.size() > maxCount) {
    result.resize(maxCount);
  }
  return result;
}

std::size_t CovisibilityGraph::edgeCount() const {
  std::size_t directed = 0;
  for (const auto& [node, adjacency] : mAdjacency) {
    directed += adjacency.size();
  }
  // 每条无向边被两侧各记一次。
  return directed / 2;
}

}  // namespace sfc_slam::map
