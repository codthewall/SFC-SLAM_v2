#pragma once

/**
 * @file map_connectivity.h
 * @brief 度量优化图的连通跨度：一个地图点最多把相隔多少个关键帧连在一起。
 *
 * ## 为什么需要这个度量
 * 全局 BA 之后的重投影残差是 1.55 px（约 4.5 mm），轨迹 ATE 却是 32.2 mm，
 * 差了一个量级。这说明地图在**自己的残差意义下已经很自洽**，误差不在地图里，
 * 而在地图「看不到」的方向上。
 *
 * 重投影残差只约束「点与观测它的关键帧之间」。如果所有点都只被相邻几个关键帧
 * 共享，优化图就是一条链：链上的长程相对位姿没有任何共同观测去约束，漂移在这种
 * 图上是**数学上不可观测**的（不是 BA 没收敛，是 BA 没有信息）。这时唯一能打断
 * 累积的手段是闭环——而 fr2 全程只成功闭环 1 次。
 *
 * 反之，如果存在跨 20 个以上关键帧的共视点，漂移本该被观测到；那全局 BA 没压住
 * 就是 BA 的问题（权重、迭代、装配门槛），拧法完全不同。
 *
 * 所以这个指标是「下一步该拧前端还是拧地图」的唯一分叉点，必须先量出来。
 *
 * ## 为什么不放进 frontend_residuals
 * 那边量的是「残差有多大」，这边量的是「图连不连得起来」。一个是数值，一个是拓扑，
 * 混在一起会让两边的输出都不好读；而且拓扑统计不需要相机模型，跑得更快。
 */

#include <cstddef>
#include <vector>

namespace sfc_slam {

namespace map {
class Map;
}  // namespace map

namespace system {

/**
 * @brief 一个计分桶：累计个数与累计值，用来同时表达「有多少」与「平均多少」。
 */
struct ConnectivityBucket {
  std::size_t count = 0;
  double sum = 0.0;

  /** @brief 记一次样本：个数加一，累加值加上 value。 */
  void add(double value);

  /** @brief 平均值；没有样本时返回 0。 */
  [[nodiscard]] double mean() const;
};

/**
 * @brief 连通性统计的结果。
 */
struct MapConnectivityReport {
  std::size_t keyFrames = 0;
  std::size_t mapPoints = 0;
  std::size_t observations = 0;

  /** @brief 只被一个关键帧观测到的点数——这类点在优化里只贡献一个约束，等于没有基线。 */
  std::size_t singleObserverPoints = 0;

  /** @brief 跨度达到 longRangeKeyFrameGap 的点数。 */
  std::size_t longRangePoints = 0;

  /** @brief 本次判定「长程」用的关键帧序号差阈值。 */
  std::size_t longRangeKeyFrameGap = 20;

  /** @brief 按地图点跨度（最远与最近观测者之间的关键帧序号差）分桶。 */
  std::vector<ConnectivityBucket> bySpan;

  /** @brief 按帧对的共享点数分布：每桶记录该序号差区间内的「帧对数」与「每对平均共享点数」。 */
  std::vector<ConnectivityBucket> byPairGap;

  /** @brief 有共享点的帧对总数。 */
  std::size_t framePairsTotal = 0;

  /** @brief 序号差不小于阈值的帧对数。 */
  std::size_t longRangeFramePairs = 0;

  /** @brief 至少有一条长程共视链路的关键帧数。 */
  std::size_t keyFramesWithLongRangeLink = 0;

  /** @brief 长程帧对占比；总帧对为 0 时返回 0。 */
  [[nodiscard]] double longRangePairRatio() const;
};

/**
 * @brief 连通性统计的开关参数。
 */
struct MapConnectivityConfig {
  /** @brief 序号差不小于此值算「长程」。30 fps、每 12.5 帧一个关键帧时，20 约等于 8 秒。 */
  std::size_t longRangeKeyFrameGap = 20;
};

/**
 * @brief 遍历整张地图，统计共视跨度与帧对分布。
 * @param map 待统计的地图，只读。
 * @param config 阈值参数。
 * @return 统计结果。地图为空时各计数为 0，不抛异常。
 */
[[nodiscard]] MapConnectivityReport collectMapConnectivity(const map::Map& map,
                                                           const MapConnectivityConfig& config = {});

/**
 * @brief 把统计结果按段打印到日志。
 * @param report collectMapConnectivity 的返回值。
 */
void logMapConnectivity(const MapConnectivityReport& report);

}  // namespace system
}  // namespace sfc_slam
