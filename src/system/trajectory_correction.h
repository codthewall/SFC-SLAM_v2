#pragma once

/**
 * @file trajectory_correction.h
 * @brief 把「关键帧级」的位姿修正量摊到整条逐帧轨迹上。
 *
 * ## 为什么需要插值而不是逐帧重算
 * 全局 BA 只优化关键帧（每 10 帧左右一个），而轨迹是逐帧写出的 633 行。
 * 直接把每帧挂到最近的关键帧上会让轨迹在关键帧边界处出现台阶——轨迹评测
 * 会把台阶当成运动，RPE 立刻劣化，而人眼看图只是「线有点毛」。
 *
 * ## 插值口径
 * 修正量是刚体变换 `delta`。两个关键帧之间取 `delta(α) = slerp(R_a, R_b, α)`
 * 与 `t(α) = (1-α)·t_a + α·t_b`：按时间线性给 α，而不是按索引，
 * 因为关键帧间隔本身不均匀（间隔由跟踪质量决定，不是固定周期）。
 * 区间外的帧沿用端点修正量（不做外推）：外推会让开头/结尾的几十帧被放大。
 */

#include <vector>

#include "mapping/global_ba.h"
#include "system/trajectory_sink.h"

namespace sfc_slam::system {

/**
 * @brief 把关键帧修正量按时间插值后左乘到每一条轨迹采样上。
 *
 * @param corrections 关键帧修正量，必须按时间戳升序（`refineGlobally` 已保证）。
 * @param trajectory 逐帧轨迹，被就地修改。
 * @note `corrections` 为空时不做任何事；单条修正量时整条轨迹统一施加该修正。
 */
void applyKeyFrameCorrections(const std::vector<mapping::KeyFrameCorrection>& corrections,
                              std::vector<TrajectoryEntry>& trajectory);

}  // namespace sfc_slam::system
