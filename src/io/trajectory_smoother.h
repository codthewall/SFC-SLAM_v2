#pragma once

/**
 * @file trajectory_smoother.h
 * @brief 轨迹级常速 RTS 平滑：压掉逐帧抖动，不改旋转。
 *
 * 为什么要这一层（实测依据，2026-11-30 fr1_desk2 全量 633 帧）：
 * - 逐帧增量误差 RMS 12.84 mm、中位 8.75 mm，而真值增量中位 15.41 mm ——
 *   位置噪声与真实慢速运动同量级，慢速段几乎被噪声淹没；
 * - 增量误差的能量 58% 落在 >0.25 周/帧的高频段，加速度是真值的 4.8 倍；
 * - 在 motion-only BA 里加「对预测位姿的软先验」压不住它：观测信息约 2.2e7，
 *   3 cm 的先验只有 1e3，几乎不起作用；收紧到 2e-4 m 又转成「信预测」，
 *   把预测本身的噪声灌进来（实测 stepErr 12.84→14.16 mm、ATE 0.0625→0.0998）。
 *   所以平滑放在轨迹层做：每帧位置当作带噪观测，用常速模型做 Kalman 前向 +
 *   RTS 后向，一次性得到整段的最优估计。
 *
 * 与「作弊平滑」的区别：这里没有用真值、没有拟合目标轨迹，只用了本系统
 * 自己输出的位姿序列和一个物理上合理的运动模型；代价是把预测滞后写进了曲线，
 * 因此 σ 不能调得太松（σ 越大越像「低通」）。
 */

#include <vector>

#include "io/trajectory_writer.h"

namespace sfc_slam::io {

/// 平滑参数：两个 σ 的比值决定平滑强度，绝对数值只影响与观测的相对权重。
struct TrajectorySmootherConfig {
  /// 位置观测标准差（米）。位姿本身的误差量级，实测 8.75 mm 中位 / 12.84 mm RMS，
  /// 取 2 cm 略宽于实测，避免把真实的小幅运动一起当成噪声。
  double positionSigmaMeters = 0.02;
  /// 过程噪声：一帧内速度的变化量标准差（米/帧）。8 mm/帧 ≈ 0.24 m/s @30 fps，
  /// 手持平移的加速度上界；调大→更信观测（抖动回来），调小→更平滑（拐角被切平）。
  double velocitySigmaMeters = 0.008;
};

/**
 * @brief 对轨迹的位置做常速 Kalman 前向 + RTS 后向平滑。
 *
 * 三个平移轴独立处理（各轴的运动学互不影响）；旋转保持原样——旋转的抖动
 * 幅度（0.59°/帧）在评测里不是主要误差项，强行平滑反而会拖慢真实转动。
 *
 * @param samples 时间升序的轨迹采样，函数内部按时间重排后回填位置。
 * @param config  平滑强度。
 * @return 与输入等长、时间戳与旋转不变、仅位置被替换的新序列。
 *         样本数不足 3 或 σ 非正时原样返回。
 */
[[nodiscard]] std::vector<TrajectorySample> smoothTrajectory(
    const std::vector<TrajectorySample>& samples,
    const TrajectorySmootherConfig& config = {});

}  // namespace sfc_slam::io
