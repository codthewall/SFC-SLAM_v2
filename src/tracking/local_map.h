#pragma once

/**
 * @file local_map.h
 * @brief 跟踪用的局部地图：候选地图点集合与它的描述子来源。
 *
 * 为什么单独一层：单帧参考跟踪会让可用地图点随关键帧切换断崖式缩水——参考帧换成
 * 新插入的关键帧后，只有它自己匹配成功的点还能用（实测 946 → 253 → 174 → 73），
 * 内点数随之单调下跌直到 LOST。把「该投影哪些点」从 Tracker 的求解流程里拆出来，
 * 一处负责选点、一处负责匹配与解位姿，两边都能单独测。
 *
 * 描述子必须跟着「真正看到了这个点的那一帧」走：邻居帧独有的点在参考帧里没有特征
 * 索引，拿参考帧去取描述子只会落进空分支。
 */

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sfc_slam::map {
class KeyFrame;
class Map;
class MapPoint;
}  // namespace sfc_slam::map

namespace sfc_slam::tracking::detail {

/// 一个待投影的地图点，以及它的描述子来源（关键帧 + 该帧里的特征索引）。
struct CandidateMapPoint {
  const map::MapPoint* point = nullptr;
  const map::KeyFrame* descriptorFrame = nullptr;
  std::size_t featureIndex = 0;
};

/// 局部地图的取点范围。
struct LocalMapRequest {
  /// 参考关键帧：它的点优先入列，描述子也优先用它。
  const map::KeyFrame* reference = nullptr;
  /// 地图；为空时退化为「只有参考帧自己的观测点」。
  const map::Map* map = nullptr;
  /// 最多纳入多少个共视关键帧（含参考帧）；0 表示不扩到邻居。
  std::size_t maxKeyFrames = 10;
};

/**
 * @brief 收集候选地图点：参考帧全部观测点 + 共视邻居的观测点（按编号去重）。
 *
 * 参考帧的点排在前面，所以同一个点的描述子优先取参考帧——它与当前帧位姿最接近，
 * 匹配成功率最高；邻居的点只补参考帧没覆盖的那部分视野。
 *
 * @param request 参考帧、地图与邻居上限。
 * @return 去重后的候选点，顺序稳定（先参考帧，再按共视权重降序的邻居）。
 */
[[nodiscard]] std::vector<CandidateMapPoint> collectCandidateMapPoints(const LocalMapRequest& request);

}  // namespace sfc_slam::tracking::detail
