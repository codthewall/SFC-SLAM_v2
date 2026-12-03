#pragma once

/**
 * @file backend_stats.h
 * @brief 后台优化线程的状态快照（VIEWER-DATA-REQUEST D3）。
 *
 * ## 为什么单独一个头
 * `System::backendStats()` 是公开接口，返回结构必须是**完整类型**，否则调用方
 * 无法取字段。但 `system_observation.h` 已经包含 `system.h`（它要用
 * `FrameStatus`），把结构定义放进去就成了循环依赖。这个头只依赖 `<cstddef>`，
 * 两个头都能安全包含。
 *
 * ## 为什么把「忙闲」和「累计计数」放进同一个结构
 * `busy` 是瞬时量，计数是累计量，两者生命周期不同。但 UI 需要的是「此刻在干什么
 * + 到现在为止干了多少」这一个一致视图；分两次调用取，中间可能正好写完一帧，
 * 面板就会显示「忙，且已写回，且排队 0」这种自相矛盾的组合。
 */

#include <cstddef>

namespace sfc_slam::system {

/**
 * @brief 后台局部 BA 的状态快照。
 *
 * 后台局部 BA 没启用（配置关掉，或线程启动失败退回同步路径）时：`busy` 恒假、
 * 所有计数为 0。调用方不必区分「没启用」和「启用了但一直空闲」——两者对 UI
 * 的含义相同（这一帧不会被后台改写）。
 */
struct BackendStats {
  /// 后台线程此刻是否在算（正在求解，或有排队的快照）。
  bool busy = false;
  /// 成功提交进队列的快照数。
  std::size_t submitted = 0;
  /// 因后台还在算而被覆盖掉的排队请求数。
  std::size_t droppedWhileBusy = 0;
  /// 成功写回地图的解数。
  std::size_t applied = 0;
  /// 被更新解覆盖、或写回时判定过期而丢弃的解数。
  std::size_t discarded = 0;
  /// 求解失败次数。
  std::size_t solverFailures = 0;
  /// 后台线程累计求解耗时（毫秒）。
  double totalSolveMillis = 0.0;
};

}  // namespace sfc_slam::system
