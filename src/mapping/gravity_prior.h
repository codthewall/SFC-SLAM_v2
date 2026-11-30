#pragma once

/**
 * @file gravity_prior.h
 * @brief 从关键帧的深度图里估计世界系重力方向，并装配成 BA 的重力先验。
 *
 * ## 做法
 * 1. 在若干关键帧上跑 `extractDominantPlane`，得到相机系法向 `n_c`；
 * 2. 用该帧位姿旋到世界系 `n_w = R · n_c`；
 * 3. 把所有 `n_w` 统一符号后求平均方向。**一致性**由平均合成向量的长度衡量：
 *    所有法向完全一致时该值为 1，方向乱成一团时趋近 0。
 *
 * ## 为什么要求一致性
 * desk2 这类序列里，桌面上方还有显示器、书架。若某些帧抽到的是显示器背面，
 * 它与桌面法向差 90°，硬凑一个「平均方向」会得到谁也不像的斜向量，把整张地图
 * 掰歪。所以一致性低于阈值时**放弃整条先验**，而不是打折使用——倾斜漂移在
 * 62 mm 的 ATE 里只占毫米级，为它冒掰歪地图的风险不值。
 *
 * ## 符号约定
 * 平面法向由 `extractDominantPlane` 统一成「指向相机」，因此对同一块桌面，
 * 不同帧旋到世界系后都指向同一侧（朝上）。符号对齐只作为防御：取第一个有效
 * 法向为参考，其余与它点积为负就翻转。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include "map/key_frame.h"
#include "optimization/optimizer.h"

namespace sfc_slam::mapping {

/// 重力先验的构建参数。
struct GravityPriorBuildConfig {
  /// 每隔多少个关键帧抽一帧做平面提取（太密没必要：相邻帧的法向几乎相同）。
  std::size_t frameStride = 2;
  /// 最多用多少帧投票，控制离线耗时。
  std::size_t maxFrames = 240;
  /// 至少要有这么多帧给出可用平面，否则不建先验。
  std::size_t minFrames = 5;
  /// 平均合成向量长度的下限（0–1）。低于它认为各帧平面不一致，放弃先验。
  double minAgreement = 0.8;
  /// 传给求解器的 σ（度）。
  double sigmaDegrees = 2.0;
};

/// 估计结果，附带诊断数字（一致性、参与帧数），方便日志与测试断言。
struct GravityEstimate {
  optimization::GravityPrior prior;  ///< 可直接交给 `localBundleAdjustment`
  double agreement = 0.0;            ///< 平均合成向量长度（0–1）
  std::size_t usedFrames = 0;        ///< 实际投票的帧数
};

/**
 * @brief 从关键帧集合估计重力方向并装配先验。
 * @param frames 参与全局 BA 的关键帧，顺序即 `BaFrame` 的下标顺序。
 * @param config 构建参数。
 * @return 估计成功时返回先验；帧数不足、平面不可用或一致性不足时返回 `std::nullopt`。
 */
[[nodiscard]] std::optional<GravityEstimate> buildGravityPrior(
    const std::vector<map::KeyFrame*>& frames, const GravityPriorBuildConfig& config = {});

}  // namespace sfc_slam::mapping
