#pragma once

/**
 * @file pose_graph.h
 * @brief 位姿图优化（闭环后端，计划 P2.2）。
 *
 * ## 为什么是位姿图而不是全局 BA
 * 闭环发生时，全量 BA 要把 98 个关键帧和 5 万个地图点一起解；位姿图只解 98 个
 * 位姿（每个 6 自由度），代价低两个数量级，而且闭环要解决的本来就是「累计漂移」
 * 这类只有位姿层面的误差。地图点的位置在 `applyLoopCorrection` 里按参考帧的
 * 修正量整体搬过去，不再单独优化——这是 ORB-SLAM 一类系统的标准做法。
 *
 * ## 边与量测的方向约定
 * 位姿沿用全项目的 `T_world_camera`（X_w = T * X_c）。一条边连接 `from` 与 `to`，
 * 量测 `fromTo` 满足 `pose(to) = pose(from) * fromTo`，即
 * `fromTo = se3Relative(pose(from), pose(to))`。这与 `utils::se3Relative` 的定义
 * 逐字对应，测试里用真值图反向验证了这一点。
 */

#include <cstddef>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "optimization/optimizer.h"
#include "utils/se3.h"

namespace sfc_slam::optimization {

/**
 * @brief 位姿图中的一条相对位姿约束。
 */
struct PoseGraphEdge {
  /// 起点位姿下标（从 0 开始）。
  std::size_t from = 0;
  /// 终点位姿下标。
  std::size_t to = 0;
  /// T_from_to，满足 pose(to) = pose(from) * fromTo。
  utils::Mat4 fromTo = utils::identityTransform();
  /// 该边的权重，乘到单位信息矩阵上。闭环边取 4.0（比里程计信 4 倍），
  /// 让闭合误差主要靠分摊里程计修正来吸收，而不是把闭环边自身拉歪。
  double weight = 1.0;
  /**
   * @brief 旋转分量的权重；负值表示与 weight 相同。
   *
   * 单独给旋转一个权重，是因为两者的噪声量级差得远：闭环 PnP 的平移在厘米级
   * 可信，旋转却会因为对应点少、基线短而抖 1–2°（desk2 实测闭环转角与里程计
   * 转角差 0.3–2.5°，而整条序列的旋转漂移才 0.6°/帧）。用同一个权重时，这点
   * 旋转噪声会被摊到整条链上，RPE 旋转反而变差。
   */
  double rotationWeight = -1.0;
};

/**
 * @brief 位姿图求解结果。
 */
struct PoseGraphResult {
  /// 优化后的位姿，顺序与输入一致。
  std::vector<utils::Mat4> poses;
  /// 初始 chi2。
  double initialChi2 = 0.0;
  /// 结束 chi2。
  double finalChi2 = 0.0;
  /// 实际迭代轮数。
  int iterations = 0;
  /// 是否因相对下降小于阈值而收敛。
  bool converged = false;
};

/// 位姿图求解结果或错误。
using PoseGraphOutcome = std::variant<PoseGraphResult, OptimizationError>;

/**
 * @brief 求解位姿图。
 * @param poses 全部节点的初始位姿（T_world_camera），下标即节点编号。
 * @param edges 相对位姿约束；至少要有一条，且下标必须落在 poses 范围内。
 * @param anchoredIndex 被钉住的节点下标，通常取首帧——位姿图整体有 6 自由度
 *        零空间，不钉住的话求解器会把整张图平移/旋转到任意位置。
 * @param config 复用优化器的迭代/收敛/阻尼参数。
 * @return 优化结果；输入非法或求解失败时返回 `OptimizationError`。
 */
[[nodiscard]] PoseGraphOutcome optimizePoseGraph(const std::vector<utils::Mat4>& poses,
                                                const std::vector<PoseGraphEdge>& edges,
                                                std::size_t anchoredIndex,
                                                const OptimizerConfig& config);

}  // namespace sfc_slam::optimization
