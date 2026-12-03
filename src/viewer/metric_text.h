#pragma once

/**
 * @file metric_text.h
 * @brief D2/D3 的数字转文字：分段耗时与后台 BA 状态。
 *
 * ## 为什么单独一个文件
 * 这两段文字要把「累计毫秒」翻成「每帧均值 + 占比」，还要挑出最贵的三段——
 * 那是判断，不是排版。放进 `main_window.cpp` 会埋在两百行布局代码里改不动；
 * 放进 `MonitorPanel` 又会让面板依赖 `system/stage_timings.h`（面板现在对观测
 * 结构完全无感，见 `monitor_panel.h` 的头注释）。单独成文件还能直接写单测。
 *
 * ## 口径（与文档 `VIEWER-DATA-REQUEST.md` §3/§4 一致）
 * - 占比的分母是**各段之和**（`StageTimings::totalMillis()`），不是墙钟总时长：
 *   没埋点的零碎时间不该摊到某一段头上。
 * - `fuse` / `triangulate` / `ba` / `cull` 只在插帧时跑，按**关键帧数**摊；
 *   其余按**帧数**摊。混着用 `frames` 除会把局部建图那几段算小一个数量级。
 * - 一个关键帧都没有时（刚开跑），局部建图四段显示为 0，不做除法。
 */

#include <QString>

#include "system/backend_stats.h"
#include "system/stage_timings.h"

namespace sfc_slam::viewer {

/// 面板那一行：按累计耗时降序取前三段，格式「名称 均值ms 占比%」，用 ` · ` 连接。
/// 全部为 0（还没跑到）时返回「—」。
[[nodiscard]] QString formatStageBreakdown(const system::StageTimings& timings);

/// tooltip 全文：九段逐行给总毫秒、均值、占比，末尾补帧数与关键帧数。
[[nodiscard]] QString formatStageDetail(const system::StageTimings& timings);

/// 后台局部 BA 一行：`待命` / `计算中` + 提交/写回/丢弃/失败计数，累计耗时非零时追加。
///
/// `enabled` 为假时直接返回「已关闭」：`BackendStats` 本身分不出「没启用」和
/// 「启用了一直空转」（两者字段都是全 0），面板不该替它编一个看不出来的状态。
[[nodiscard]] QString formatBackendLine(const system::BackendStats& stats, bool enabled);

}  // namespace sfc_slam::viewer
