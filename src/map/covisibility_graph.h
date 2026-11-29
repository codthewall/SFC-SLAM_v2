#pragma once

/**
 * @file covisibility_graph.h
 * @brief 共视图：关键帧之间的加权无向图，权重为两帧共同观测到的地图点数。
 *
 * 为什么要单独一个类而不是让 KeyFrame 自己存邻居：
 * 共视图的权重是「观测关系的派生量」。派生量如果散落在各个 KeyFrame 里手写
 * 更新，一旦某条路径忘了维护，图和数据就永久不一致，而这种不一致只会表现为
 * 「局部建图偶尔少优化了几帧」——极难定位。所以这里把图做成唯一的一份，
 * 且**只允许通过 addWeight 的增量接口修改**，由 Map 在观测增删时统一驱动。
 */

#include <cstddef>
#include <map>
#include <utility>
#include <vector>

namespace sfc_slam::map {

class KeyFrame;

/**
 * @brief 共视图。
 *
 * 存储为 `map<KeyFrame*, map<KeyFrame*, int>>`：用有序容器是为了让邻居查询
 * 在权重并列时按关键帧编号给出确定的顺序——测试与日志都需要可复现，
 * 而哈希容器在权重并列时的顺序依赖插入历史。
 *
 * 线程安全性：不做内部加锁，调用方（Map）持锁。
 */
class CovisibilityGraph {
 public:
  /// 一个邻居及其共视权重。
  using Neighbor = std::pair<const KeyFrame*, int>;

  /**
   * @brief 调整两帧之间的共视权重。
   *
   * 两帧相同时直接忽略（不产生自环）。权重降到 0 及以下时删除这条边，
   * 所以「先加后减」能精确回到没有边的状态，不留下权重为 0 的残留。
   *
   * @param first 关键帧甲，空指针忽略。
   * @param second 关键帧乙，空指针忽略。
   * @param delta 权重增量，可为负。
   */
  void addWeight(const KeyFrame* first, const KeyFrame* second, int delta);

  /**
   * @brief 摘除某关键帧的全部边。
   * @param keyFrame 要摘除的关键帧；不在图中时无操作。
   */
  void eraseKeyFrame(const KeyFrame* keyFrame);

  /**
   * @brief 两帧之间的共视权重。
   * @return 无边时返回 0。
   */
  [[nodiscard]] int weight(const KeyFrame* first, const KeyFrame* second) const;

  /// 两帧之间是否存在边。
  [[nodiscard]] bool hasEdge(const KeyFrame* first, const KeyFrame* second) const;

  /**
   * @brief 某关键帧的全部邻居。
   * @return 按权重降序、权重并列时按关键帧编号升序排列的快照。
   */
  [[nodiscard]] std::vector<Neighbor> neighbors(const KeyFrame* keyFrame) const;

  /**
   * @brief 共视最强的前若干个邻居。
   * @param keyFrame 查询的关键帧。
   * @param maxCount 最多返回多少个；0 返回空。
   * @return 与 neighbors() 同序的前缀。
   */
  [[nodiscard]] std::vector<Neighbor> bestNeighbors(const KeyFrame* keyFrame,
                                                   std::size_t maxCount) const;

  /// 无向边的条数（每对只计一次）。
  [[nodiscard]] std::size_t edgeCount() const;

  /// 图中出现的节点数量（含只有出边记录、暂未连边的节点）。
  [[nodiscard]] std::size_t nodeCount() const { return mAdjacency.size(); }

 private:
  std::map<const KeyFrame*, std::map<const KeyFrame*, int>> mAdjacency;
};

}  // namespace sfc_slam::map
