/**
 * @file depth_fold.h
 * @brief 用**跟踪阶段已经确认的对应**把实测深度回灌进地图点位置。
 *
 * ## 为什么需要（与 local_fuse 的补挂不是一回事）
 *
 * fr2 全量诊断：55.9% 的地图点只有一条观测，位置在建点那一刻就被冻结，之后
 * 参与不了任何 BA（`minObservationsPerPoint` 都是 2 起）。它们的重投影残差
 * RMS 是 8.3 px，是观测数 ≥4 那批的 5.4 倍。
 *
 * `LocalMapper::attachDepthPointObservations`（到共视帧上按描述子半径找伙伴补挂）
 * 实测是负收益：30 px 搜索半径里捞到的匹配混着错挂，把点拖偏的量超过多一条约束
 * 赚回来的量。
 *
 * 本模块换一条路：**不再自己找匹配**，只吃跟踪器已经给出的对应。那一对
 * （地图点 ↔ 当前帧特征）已经通过了描述子比值检验、深度门、以及 PnP 求解；
 * 用它在该帧实测到的深度反投影，就得到这条地图点的**一份独立深度量测**，
 * 按 1/n 运行平均折进位置（`MapPoint::foldDepthObservation`）。
 *
 * 效果是把「建点时的单次量测」变成「多次量测的平均」：深度噪声按 1/√n 衰减，
 * 而且点会随视角变化不断被重新居中，不再是冻结值。注意它**不增加观测条数**
 * （不调 `Map::addObservation`），所以不改变 BA 的装配与权重结构——风险面比补挂小。
 */

#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "utils/se3.h"

namespace sfc_slam::map {
class Map;
}

namespace sfc_slam::mapping {

/**
 * @brief 深度回灌的配置。
 *
 * 默认 `enabled = false`：不启用时 `foldTrackingDepths` 立即返回空汇总，
 * 调用方与轨迹逐位不变（R-034）。
 */
struct DepthFoldConfig {
  /// 总开关。
  bool enabled = false;
  /**
   * 与地图点当前位置的距离上限（米）。
   *
   * 超过就判为「这条对应挂错了点」（描述子撞上邻近的另一个物理点），既不折平均
   * 也不记样本。取 0.10：比 `attachDepthMismatchMeters`（0.05，按描述子匹配的
   * 质量给）宽一倍，因为跟踪器的对应已经过 PnP 确认，量级更可信；但仍要留一道
   * 上限，否则一次错挂会把点拖出十几厘米。
   */
  double maxPositionDeltaMeters = 0.10;
  /**
   * 用最终位姿复核的重投影上限（像素）。0 表示不复核。
   *
   * `TrackResult::correspondences` 是**进入** PnP 之前的全集，其中一部分会被求解器
   * 判成外点。把地图点用最终位姿投回本帧，与对应像素差超过此值的一律跳过——
   * 这是唯一能在不把 PnP 的内点掩码搬出来的前提下，把外点挡在折平均之外的办法。
   * 取 4.0 与 `Tracker.pnpReprojectionError` 同口径。
   */
  double maxReprojectionPixels = 4.0;
  /**
   * 只回灌观测数**不超过**该值的地图点；0 表示不限。
   *
   * 默认 1（即只折「单观测点」）。理由：多观测点已经被局部 BA 求解过，位置里有
   * 其它帧的几何约束，此时再拿一次单帧深度去拉它，等于用噪声更大的一方去修正
   * 噪声更小的一方。而单观测点根本进不了 BA（门槛都是 2 起），位置自建点起就
   * 冻结在一次性量测上——那正是这条通道要修的对象（fr2 实测占 55.9%，却贡献
   * 96.1% 的前端残差能量）。
   */
  std::size_t maxObservationsToFold = 1;
};

/// 一份待折入的深度样本：跟踪器认定「这个地图点就是当前帧这个特征」。
struct DepthFoldSample {
  /// 目标地图点编号（`MapPoint::id()`）。
  std::uint64_t pointId = 0;
  /// 该特征在相机系下的单位方向（`features::KeyPoint::bearing`）。
  Eigen::Vector3d bearing = Eigen::Vector3d::Zero();
  /// 该特征的像素坐标，用于重投影复核。
  Eigen::Vector2d pixel = Eigen::Vector2d::Zero();
  /// 该像素处的实测深度（米），非正值表示无深度。
  double depthMeters = 0.0;
};

/// 一轮回灌的漏斗计数：只看到「折了几次」分不清「没深度」和「挂错点」。
struct DepthFoldSummary {
  std::size_t samples = 0;             ///< 输入样本数。
  std::size_t folded = 0;              ///< 真正折入位置的样本数。
  std::size_t skippedNoPoint = 0;      ///< 地图点已不存在（被剔除）。
  std::size_t skippedNoDepth = 0;      ///< 该像素没有有效深度。
  std::size_t skippedReprojection = 0; ///< 用最终位姿复核判定为外点。
  std::size_t skippedDelta = 0;        ///< 反投影位置与点当前位置差超上限。
  std::size_t skippedObservationCount = 0; ///< 观测数已达上限（已进 BA，不必再折）。
};

/**
 * @brief 把一批深度样本折进各自的地图点位置。
 *
 * @param map 地图（点按编号查，已删除的点跳过）。
 * @param camera 相机模型，用于重投影复核。
 * @param pose 本帧的 T_world_camera，即跟踪结果的最终位姿。
 * @param samples 待处理的样本，顺序无要求；同一个点出现多次时按出现顺序依次折。
 * @param config 配置；`enabled == false` 时直接返回空汇总。
 * @return 漏斗计数。
 *
 * 前置条件：`config.maxPositionDeltaMeters > 0`、`pose` 有限。地图不做内部加锁，
 * 本函数须在持有地图的线程（首版即主线程）调用。
 */
DepthFoldSummary foldTrackingDepths(map::Map& map, const camera::Camera& camera,
                                   const utils::Mat4& pose, const std::vector<DepthFoldSample>& samples,
                                   const DepthFoldConfig& config);

}  // namespace sfc_slam::mapping
