#pragma once

/**
 * @file dense_map_geometry.h
 * @brief 稠密点云的体素融合几何：一帧相机系采样点 + 位姿 → 不可变顶点/三角形。
 *
 * 从 `system_dense_map.cpp` 里拆出来（R-012 单文件 ≤400 行）不是为了复用，而是
 * 为了让「融合数学」和「线程编舞」各自可读：这里全是纯函数，输入是一组已冻结的
 * 帧 + 参数，输出是一份快照，不碰锁、不碰线程、不碰 System。
 */

#include <cstdint>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "system/system_dense_map.h"
#include "utils/se3.h"

namespace sfc_slam::system::dense {

/// 一帧的几何贡献：相机系采样点 + 0–1 RGB（已由服务端冻结）。
struct FrameContribution {
  utils::Mat4 pose = utils::identityTransform();
  std::shared_ptr<const DenseMapService::PreparedFrame> frame;
};

/// 一个体素累积的全部观测（位置与颜色都是求和，除平均在出点时才做）。
struct VoxelAccum {
  Eigen::Vector3d positionSum = Eigen::Vector3d::Zero();
  Eigen::Vector3d colorSum = Eigen::Vector3d::Zero();
  Eigen::Vector3i coord = Eigen::Vector3i::Zero();
  std::uint32_t count = 0;
};

/**
 * @brief 把一组帧按体素融合成一份快照（位置与颜色取观测平均）。
 *
 * 这是 D5 §5.6 验收里「同一体素多次观测取平均」的唯一实现点：同一体素的多个
 * 观测在这里相加，`minObservations` 过滤掉只被看到一次的体素（那些多半是深度
 * 边缘噪声），`maxPoints` 按观测次数降序裁剪。
 *
 * @param contributions 已冻结的帧（位姿 + 相机系采样点）。
 * @param config 重建参数。
 * @return 顶点/颜色/法向/三角形齐备的快照；`revision` 等元信息由调用方填。
 */
[[nodiscard]] DenseMapSnapshot buildSnapshot(
    const std::vector<FrameContribution>& contributions, const DenseMapConfig& config);

/// 体素坐标 → 64 位键（21 位/轴，2 cm 体素下覆盖 ±419 m）。
[[nodiscard]] std::uint64_t voxelKey(const Eigen::Vector3i& coord);

}  // namespace sfc_slam::system::dense
