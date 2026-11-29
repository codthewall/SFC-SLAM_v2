#pragma once

/**
 * @file trajectory_sink.h
 * @brief 轨迹行格式化与落盘。
 *
 * 从 `system.cpp` 抽出来的原因：格式细节（TUM 官方 8 列：时间戳 + 平移 + 四元数
 * qx qy qz qw）与「怎么写文件」跟编排逻辑无关，且是唯一需要被评测工具反向校验的
 * 输出契约——它值得单独占一个文件，让格式变化在 diff 里一眼可见。
 *
 * 为什么用四元数而不是旋转矩阵：TUM 评测脚本（`evaluate_ate.py` / `evo`）读的是
 * 四元数，转成 3x3 再转回来会多一次正交化，误差白白翻倍。
 */

#include <cstddef>
#include <string>
#include <vector>

#include "utils/se3.h"

namespace sfc_slam::system {

/// 轨迹中的一行：时间戳 + 该帧位姿。
struct TrajectoryEntry {
  /// 图像时间戳（秒）。
  double timestamp = 0.0;
  /// 位姿 `T_world_camera`。
  utils::Mat4 pose = utils::identityTransform();
};

/**
 * @brief 把一条轨迹格式化成 TUM 的一行（不含换行）。
 * @param entry 轨迹条目。
 * @return 8 个以空格分隔的数：`timestamp tx ty tz qx qy qz qw`，定点 6 位小数。
 */
[[nodiscard]] std::string formatTrajectoryLine(const TrajectoryEntry& entry);

/**
 * @brief 把整条轨迹写成 TUM 格式文件（覆盖写，无表头）。
 * @param path 目标路径；父目录不存在时自动创建。
 * @param entries 轨迹条目。
 * @return 写出的行数；路径为空或文件打不开返回 0（调用方据此决定是否告警）。
 */
std::size_t writeTrajectoryFile(const std::string& path,
                                const std::vector<TrajectoryEntry>& entries);

}  // namespace sfc_slam::system
