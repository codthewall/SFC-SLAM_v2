#pragma once

/**
 * @file pnp_solver.h
 * @brief 跟踪内部实现：把 3D-2D 对应解成一个位姿（PnP RANSAC）。
 *
 * 单独拆出来的理由和 projection_match 不同：这里最容易被写反的是**外参方向**
 * ——OpenCV 习惯 world → camera，项目习惯 `T_world_camera`，两处转换都写在
 * 同一个文件里，改动时能一眼看全，不必在 400 行的编排代码里翻找。
 *
 * 同样放在 `tracking::detail`：P6.3/P6.4 不应该直接调它。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

namespace sfc_slam::tracking::detail {

/// PnP 的下限：SOLVEPNP_ITERATIVE 至少 6 点才有唯一解（5 点会落到退化分支）。
constexpr std::size_t kMinimumPnpPoints = 6;

/// 一次 PnP 求解的输入（打包以满足 R-014 的参数数量上限）。
struct PnpRequest {
  /// 3D-2D 对应（世界点 + 当前帧像素）。
  const std::vector<TrackedCorrespondence>* correspondences = nullptr;
  /// 成像相机模型，提供内参与畸变系数。
  const camera::Camera* camera = nullptr;
  // 这里刻意没有一个「位姿初值」字段：RANSAC 必须自己解（见 pnp_solver.cpp 里
  // 关于 useExtrinsicGuess 的注释）。初值只属于跟踪器，用来把地图点投影到图上。
  /// RANSAC 重投影误差上限（像素）。
  double reprojectionError = 4.0;
  /// RANSAC 最大迭代次数。
  int iterations = 200;
  /// RANSAC 置信度，落在 (0, 1)。
  double confidence = 0.99;
};

/**
 * @brief 解 PnP RANSAC。
 *
 * 全程 `useExtrinsicGuess = true`：内点比例高时迭代次数大幅下降，且能在纹理
 * 重复的场景里避开整片错误解——这正是恒速模型预测的价值所在。
 *
 * @param request 对应、相机与初值。
 * @param inliers 输出：内点在 `correspondences` 中的下标。
 * @return 位姿 `T_world_camera`；对应不足、OpenCV 抛异常或无解时返回空。
 */
[[nodiscard]] std::optional<utils::Mat4> solvePnpPose(const PnpRequest& request,
                                                     std::vector<int>& inliers);

}  // namespace sfc_slam::tracking::detail
