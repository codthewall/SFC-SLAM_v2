#pragma once

/**
 * @file trajectory_writer.h
 * @brief TUM 轨迹文件的读写与行格式化。
 *
 * 格式就是 TUM RGB-D 官方那八列，不带表头：
 * `timestamp tx ty tz qx qy qz qw`
 * 这样 `evo_traj`、`evaluate_ate.py`、`evaluate_rpe.py` 都能直接吃，不需要转换。
 *
 * ## 为什么用四元数而不是旋转矩阵
 * TUM 的评测脚本读的就是四元数。写旋转矩阵再让下游转回来，多一次正交化，
 * 会让本来就只到毫米级的误差白翻一倍——而这个项目的验收标准正是毫米级。
 *
 * ## 为什么读也要自己做
 * 没有读取就无法闭环验证「写出去的东西能被读回来且含义不变」，评测模块也只能
 * 靠外部工具喂数据。读写放在同一个文件里，最容易保证两者对格式的理解一致。
 */

#include <cstddef>
#include <string>
#include <variant>
#include <vector>

#include "utils/se3.h"

namespace sfc_slam::io {

/// 一条轨迹采样：时间戳 + 位姿（T_world_camera）。
struct TrajectorySample {
  double timestamp = 0.0;
  utils::Mat4 pose = utils::identityTransform();
};

/// 轨迹文件读写失败的原因。
enum class TrajectoryErrorCode {
  kFileNotFound,  ///< 文件不存在或打不开。
  kParseError,    ///< 某一行字段数不够或数值非法。
  kInvalidPose,   ///< 四元数退化，拼不出合法刚体变换。
};

/// 带字段定位的错误，便于直接指出坏在第几行。
struct TrajectoryError {
  TrajectoryErrorCode code = TrajectoryErrorCode::kParseError;
  std::string field;
  std::string message;

  [[nodiscard]] std::string describe() const;
};

using TrajectoryErrors = std::vector<TrajectoryError>;

/**
 * @brief 把一条采样格式化成 TUM 八列（不含换行）。
 *
 * 定点 6 位小数：TUM 原始数据的时间戳精度到微秒，位置到微米已经远超本项目的
 * 精度上限，再多的位数只是把浮点噪声写进文件。
 *
 * @param sample 待格式化的采样。
 * @return 单行文本，字段以单个空格分隔。
 */
[[nodiscard]] std::string formatTrajectoryLine(const TrajectorySample& sample);

/**
 * @brief 把整条轨迹写到文件，父目录不存在时自动创建。
 *
 * @param path 目标路径；为空时直接返回 0（调用方可能刻意关掉轨迹输出）。
 * @param samples 轨迹采样，按时间戳升序。
 * @return 实际写出的行数；路径为空或文件打不开时返回 0。
 */
std::size_t writeTrajectoryFile(const std::string& path,
                                const std::vector<TrajectorySample>& samples);

/**
 * @brief 从 TUM 轨迹文件读出采样。
 *
 * 跳过空行与 `#` 开头的注释行；字段多于 8 个时忽略多余部分（有些工具会追加
 * 速度或协方差列）。
 *
 * @param path 轨迹文件路径。
 * @return 成功时按文件顺序返回采样；失败时返回错误列表。
 */
[[nodiscard]] std::variant<std::vector<TrajectorySample>, TrajectoryErrors> parseTrajectoryFile(
    const std::string& path);

}  // namespace sfc_slam::io
