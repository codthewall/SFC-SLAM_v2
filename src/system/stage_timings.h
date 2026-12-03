#pragma once

/**
 * @file stage_timings.h
 * @brief 逐帧分段耗时累加器（P0-2 埋点）。
 *
 * ## 为什么需要它
 * 633 帧跑一次要十几分钟，而「十几分钟花在哪」决定了下一步该动哪里：
 * 特征提取贵就该换线程或降特征数，局部建图贵就该把它搬出帧循环，
 * 读帧贵则是数据源的问题。只报一个总时长，这三种原因看起来完全一样。
 *
 * ## 分段与调用频率
 * `io` / `extract` / `track` 每帧一次；`fuse` / `triangulate` / `ba` / `cull`
 * 只在插帧时跑。因此它们不能直接比大小：报告里同时给出「总耗时」与「占全部
 * 时间的比例」，比例才是决定优先级的量。
 *
 * ## 为什么不用 rdtsc 或高精度计数
 * `steady_clock` 在 MSVC 上是 QueryPerformanceCounter，分辨率已到 100 ns 量级，
 * 而单段耗时通常 ≥0.1 ms；再高的精度换不来任何决策差异，只会让代码不可移植。
 */

#include <chrono>
#include <cstddef>

namespace sfc_slam::system {

/// 一次运行的分段耗时累加结果，单位毫秒。
struct StageTimings {
  double ioMillis = 0.0;           ///< 读帧与时间戳关联
  double extractMillis = 0.0;      ///< ORB 提取与去畸变
  double lineMillis = 0.0;         ///< 线段提取（LSD）；通道关闭时恒为 0
  double trackMillis = 0.0;        ///< 投影 + 匹配 + PnP + motion-only BA
  /**
   * track 的三个子段（诊断量，**不进 `totalMillis`**）。
   *
   * 三者是 `trackMillis` 的细分而不是新的一段：加起来应当略小于 `trackMillis`
   * （差额是 `TrackResult` 上几张大向量的 move/拷贝）。只统计成功返回位姿的帧，
   * 因此它们的均值分母是成功帧数，不是 `frames`。
   */
  double trackMapMillis = 0.0;     ///< track 内部：局部地图收集（参考帧 + 共视邻居去重）
  double trackMatchMillis = 0.0;   ///< track 内部：投影 + 邻域匹配 + 比值/深度门
  double trackSolveMillis = 0.0;   ///< track 内部：PnP RANSAC + 用最终位姿重算内点
  double trackRefineMillis = 0.0;  ///< track 内部：motion-only BA 与线精化
  double fuseMillis = 0.0;         ///< 新关键帧与局部地图的融合
  double triangulateMillis = 0.0;  ///< 深度直建 / 三角化新点
  double baMillis = 0.0;           ///< 局部 BA
  double cullMillis = 0.0;         ///< 局部剔除
  double loopMillis = 0.0;         ///< 闭环检测 + 位姿图 + 地图回写
  std::size_t frames = 0;          ///< 进入流水线的帧数
  std::size_t keyFrames = 0;       ///< 触发局部建图的关键帧数

  /// 各段之和，用来核对「有没有时间落在没埋点的地方」。
  [[nodiscard]] double totalMillis() const;
  /// 按 info 级别输出每段的总耗时、每帧均摊与占比（每帧均值按 frames 计）。
  void logSummary() const;
  /// 输出 track 三个子段的耗时与「占 track 的比例」；`trackMillis` 为 0 时直接返回。
  void logTrackBreakdown() const;
};

/**
 * @brief 作用域计时器：构造记起点，析构把耗时累加进目标累加器。
 *
 * 绑在目标上而不是返回时长，是为了让调用点只多一行、且不会被漏掉——
 * 提前 return 的分支照样会计时。
 */
class ScopedStageTimer {
 public:
  explicit ScopedStageTimer(double& target);
  ~ScopedStageTimer();
  ScopedStageTimer(const ScopedStageTimer&) = delete;
  ScopedStageTimer& operator=(const ScopedStageTimer&) = delete;
  ScopedStageTimer(ScopedStageTimer&&) = delete;
  ScopedStageTimer& operator=(ScopedStageTimer&&) = delete;

 private:
  double& mTarget;
  std::chrono::steady_clock::time_point mStart;
};

}  // namespace sfc_slam::system
