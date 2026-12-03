#pragma once

/**
 * @file keypoint_grid.h
 * @brief 当前帧关键点的均匀网格索引：把「半径内找邻居」从全表扫描降成邻域扫描。
 */

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "features/feature_extractor.h"

namespace sfc_slam::tracking::detail {

/**
 * @brief 按网格划分的关键点索引，供投影匹配做邻域查询。
 *
 * ## 为什么需要它
 * 每个候选地图点都要在 20 像素半径里找最近邻，而原实现是线性扫**全部**关键点：
 * 约 1000 个候选 × 约 1000 个特征 = 每帧百万次「算平方距离 + 比半径」，实测占
 * 单帧跟踪 21.5 ms，也就是 track 的 90%（见
 * `docs/aegis/analysis/2026-12-03-p6-track-breakdown.md`）。而半径内真正落进去的
 * 特征平均只有 4 个——99.6% 的比较都在筛掉远处的点，纯属浪费。
 *
 * ## 为什么不改变匹配结果
 * 查询的遍历顺序与线性扫描不同，所以最近邻的比较必须写成显式的 (距离, 下标)
 * 字典序：距离相同时取下标更小的那个。这正是线性扫描（按下标升序）在等距候选上
 * 的既有行为，两种顺序因此给出同一个最近邻下标；次近邻只记录**距离值**，本来
 * 就与顺序无关。这条等价性是 F3 验收「轨迹逐字节一致」的前提，改动比较逻辑前
 * 先读这一段。
 *
 * ## 为什么存下标而不是存点
 * 关键点数组在同一帧内不变，cell 里只放下标既省内存，也保证像素与层号只有
 * 一个权威副本（不会有「索引里的像素」和「特征里的像素」两份说法对不上）。
 */
class KeypointGrid {
 public:
  /**
   * @param keyPoints 当前帧关键点；本对象不持有它的所有权，生命周期须覆盖本对象。
   * @param cellSize 网格边长（像素）。取细匹配半径即可；查询时半径可以更小或更大。
   * @throws std::invalid_argument cellSize 不是正数。
   */
  KeypointGrid(const std::vector<features::KeyPoint>& keyPoints, double cellSize);

  /**
   * @brief 收集「以 center 为中心、边长 2·radius 的方框」覆盖到的所有关键点下标。
   *
   * 这里只做**方框粗筛**，精确的圆形判断（平方距离 <= radius²）仍由调用方做：
   * 网格只负责把候选从「全部关键点」缩到「邻域几格」。
   *
   * @param center 查询中心（像素）。
   * @param radius 查询半径（像素），必须非负。
   * @param out 追加写入（调用方负责先 clear）；顺序不保证，调用方不得依赖。
   */
  void collect(const Eigen::Vector2d& center, double radius, std::vector<std::uint32_t>& out) const;

  /// 索引是否为空（没有关键点，或网格退化成一格）。
  [[nodiscard]] bool empty() const noexcept;

  /// 横/纵向格数，仅供日志与单测核对划分是否合理。
  [[nodiscard]] int columns() const noexcept { return mColumns; }
  [[nodiscard]] int rows() const noexcept { return mRows; }

 private:
  /// 把像素坐标夹进 [0, 格数-1]：查询点可能落在图外一点点（投影判定用的边界与
  /// 这里不一致时不能让下标越界）。
  [[nodiscard]] int columnOf(double x) const;
  [[nodiscard]] int rowOf(double y) const;
  [[nodiscard]] std::size_t cellIndex(int column, int row) const;

  const std::vector<features::KeyPoint>* mKeyPoints = nullptr;
  double mCellSize = 1.0;
  int mColumns = 0;
  int mRows = 0;
  /// 行主序的 cell 表；每个 cell 里是升序（按构造顺序）的关键点下标。
  std::vector<std::vector<std::uint32_t>> mCells;
};

}  // namespace sfc_slam::tracking::detail
