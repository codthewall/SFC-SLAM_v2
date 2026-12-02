#pragma once

/**
 * @file frontend_residuals.h
 * @brief 前端残差归因：把整张地图的每条观测的像素残差按四个维度分桶统计。
 *
 * ## 为什么要做这件事
 * fr2_desk 全量标定后 ATE 32.5 mm，其中纯 VO（关掉局部/全局 BA 与闭环）就有
 * 44.7 mm——也就是后端只回收了 18%，剩下的大头全在「特征 → 匹配 → PnP → 三角化」
 * 这条前端链上。但「前端链」不是一个可执行的结论：它至少含四类互不相同的原因
 * （匹配错、深度噪声、三角化几何退化、位姿本身姿态偏差），改哪一端的代价与收益
 * 完全不同。这个模块把残差按原因维度切开，让下一步改哪里由数字决定，而不是由
 * 猜决定。
 *
 * ## 为什么在这里算，而不是在跟踪时顺手累加
 * 跟踪时只有当前帧、当代位姿，逐帧累加出来的数字混着「当时的位姿误差」；
 * 而这里是在 `System::shutdown()` 里、全局 BA 之后对**最终地图**重算一遍，
 * 残差只反映地图与位姿的最终自洽程度。两者回答的是不同问题，混在一起就没法
 * 用「BA 到底修好了多少」来解释。
 *
 * ## 度量口径
 * 残差是「地图点按该关键帧位姿投影」与「该关键帧上对应特征像素」之间的欧氏
 * 距离（像素）。投影复用 `tracking::detail::projectWorldPoint`，与跟踪、局部 BA
 * 用的是同一份几何，不另写一份——两套投影实现迟早会在畸变或位姿方向上分叉。
 */

#include <cstddef>
#include <string>
#include <vector>

#include "map/map.h"

namespace sfc_slam::system {

/**
 * @brief 残差分桶的配置。
 */
struct FrontendResidualConfig {
  /// 超过这个像素数即计入「大残差」（与 `Tracking.pnpReprojectionError` 同尺）。
  double inlierThresholdPixels = 4.0;
  /// 图像网格列数。
  int gridColumns = 8;
  /// 图像网格行数。
  int gridRows = 6;
};

/**
 * @brief 一组观测的残差聚合值。
 *
 * 存平方和与绝对值和两份：RMS 由平方和决定，对离群值敏感，用来回答「哪里最坏」；
 * 均值由绝对值和决定，用来回答「整体偏移有多大」。只看其中一个会误判——
 * 一批残差恒为 3 像素的观测与一批 0.1 像素里夹两条 40 像素的观测，RMS 可能相近，
 * 但成因完全不同。
 */
struct ResidualBucket {
  /// 样本数。
  std::size_t samples = 0;
  /// 残差平方和（像素平方）。
  double sumSquared = 0.0;
  /// 残差绝对值之和（像素）。
  double sumAbsolute = 0.0;
  /// 超过阈值的样本数。
  std::size_t overThreshold = 0;

  /**
   * @brief 记入一条残差。
   * @param pixels 该观测的重投影残差（像素，非负）。
   * @param threshold 大残差阈值（像素）。
   */
  void add(double pixels, double threshold);

  /// 均方根残差（像素）；无样本时为 0。
  [[nodiscard]] double rmsPixels() const;

  /// 平均绝对残差（像素）；无样本时为 0。
  [[nodiscard]] double meanPixels() const;

  /// 超阈值占比；无样本时为 0。
  [[nodiscard]] double overThresholdRatio() const;
};

/// 一条「标签 + 聚合值」的行，用于按维度铺开的结果。
struct ResidualRow {
  /// 该桶的标签（如 `depth=2-3m`、`source=measuredDepth`）。
  std::string label;
  /// 该桶的聚合值。
  ResidualBucket bucket;
};

/**
 * @brief 一次归因的完整结果。
 */
struct FrontendResidualReport {
  /// 参与统计的关键帧数。
  std::size_t keyFrames = 0;
  /// 参与统计的观测数。
  std::size_t observations = 0;
  /// 收集时用的大残差阈值（像素）。随报告一起带走，打印与判读才不必猜当时配了多少。
  double thresholdPixels = 0.0;
  /// 因关键帧被标坏而跳过的帧数。
  std::size_t skippedBadKeyFrame = 0;
  /// 因地图点被标坏而跳过的观测数。
  std::size_t skippedBadPoint = 0;
  /// 因找不到特征索引或索引越界而跳过的观测数。
  std::size_t skippedNoFeature = 0;
  /// 因关键帧没有相机模型而跳过的帧数。
  std::size_t skippedNoCamera = 0;
  /// 因点落在相机后方、投影失败而跳过的观测数。
  std::size_t skippedUnprojectable = 0;
  /// 全量聚合。
  ResidualBucket all;
  /// 按「该点被几个关键帧观测到」分桶。
  std::vector<ResidualRow> byObservationCount;
  /// 按建点来源分桶。
  std::vector<ResidualRow> bySource;
  /// 按观测像素处的实测深度分桶。
  std::vector<ResidualRow> byDepthBand;
  /// 按图像网格分桶。
  std::vector<ResidualRow> byGridCell;

  /**
   * @brief 某桶的残差平方贡献占比（该桶平方和 / 全量平方和）。
   *
   * 这是「哪个桶最该动」的直接排序依据：平方和按定义就是残差的总能量，
   * 占比最高的桶拿掉之后全局 RMS 下降最多。
   *
   * @param bucket 待比较的桶。
   * @return 占比，落在 [0, 1]；全量平方和为 0 时返回 0。
   */
  [[nodiscard]] double shareOf(const ResidualBucket& bucket) const;

  /**
   * @brief 假设剔除某个桶后，全局 RMS 会变成多少（像素）。
   *
   * 这是**离线估算**，不是实测：它只说明「这些观测在残差意义上有多脏」，
   * 不说明剔掉它们之后 ATE 会怎么变——那些观测同时也在约束位姿，剔掉会让
   * 某些关键帧失去约束。真正的结论必须回到数据集上跑一遍。
   *
   * @param bucket 待剔除的桶。
   * @return 剩余样本的 RMS；剩余样本为空或全量平方和为 0 时返回 0。
   */
  [[nodiscard]] double rmsWithout(const ResidualBucket& bucket) const;
};

/**
 * @brief 遍历地图，对每条观测算一次残差并按四个维度分桶。
 *
 * @param map 全局 BA 之后的地图（本函数只读）。
 * @param config 分桶配置。
 * @return 归因结果。
 */
[[nodiscard]] FrontendResidualReport collectFrontendResiduals(const map::Map& map,
                                                              const FrontendResidualConfig& config);

/**
 * @brief 把归因结果按 info 等级打到日志：先全量，再四个维度各一段，段内按贡献降序。
 *
 * 排序在打印前做，理由与 `StageTimings::logSummary` 相同：第一行永远是最该动的
 * 地方，省得读者自己在一堆数字里比。
 *
 * @param report 归因结果。
 */
void logFrontendResiduals(const FrontendResidualReport& report);

}  // namespace sfc_slam::system
