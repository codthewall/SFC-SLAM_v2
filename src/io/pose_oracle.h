#pragma once

#include <optional>
#include <vector>

#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam::io {

/**
 * @brief 在真值轨迹上按时间戳插值出位姿（平移线性、旋转四元数球面线性）。
 *
 * 用于「oracle 位姿注入」诊断：把真值位姿当作每帧的跟踪初值，量的是「给定一个
 * 精确初值，观测能把位姿拉到多准」，而不是「整条轨迹能走多准」。真值按 30 Hz
 * 采样、帧时间戳基本不对齐采样点，所以必须插值；取最近邻会给初值引入最多半帧
 * （约 1.7 cm）的台阶，正好把要量的毫米级效应盖掉。
 *
 * @param samples 真值采样，必须按时间戳升序（调用方负责，函数内不再排序）。
 * @param timestamp 目标时刻（秒）。
 * @return 插值位姿；采样为空或时间戳落在覆盖范围之外时返回空——宁可让调用方退回
 *         运动模型，也不要外插一个凭空的位姿。
 */
[[nodiscard]] std::optional<utils::Mat4> interpolatePose(const std::vector<TrajectorySample>& samples,
                                                         double timestamp);

}  // namespace sfc_slam::io
