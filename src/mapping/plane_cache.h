#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <unordered_map>

#include "mapping/plane_extractor.h"

namespace sfc_slam::map {
class KeyFrame;
}

namespace sfc_slam::mapping {

/**
 * @file plane_cache.h
 * @brief 关键帧的主导平面量测缓存。
 *
 * ## 为什么需要缓存
 * 重力方向估计按「每帧提一次主导平面 → 旋到世界系 → 聚类投票」工作。局部 BA 的
 * 窗口只有十来个帧，样本量根本不够分辨「桌面 vs 墙面」，于是要借用窗口外的帧投票
 * （见 `buildGravityPrior` 的 context 参数）。窗口外一借就是几十上百帧，每次 BA
 * 都重算一遍平面提取，代价按 BA 次数线性增长（fr2_desk 上 238 次局部 BA）。
 *
 * 平面量测只依赖**深度图本身**，与位姿无关：同一帧无论被借去投票多少次，结果都一样。
 * 这是本缓存成立的唯一前提，也是它的边界——若将来深度图被改写（重投影、补洞），
 * 必须调用 `clear()`。
 *
 * ## 线程
 * 装配在主线程、求解在后台线程，两边都可能触发查询（后台只在装配时查，实际是主线程
 * 单点查询）。这里仍然用锁保护：缓存是跨阶段共享状态，按 R-021 走互斥量，代价可以
 * 忽略（一次哈希查找）。
 */
class PlaneCache {
 public:
  /// 构造时指定提取参数（缓存的结果强依赖于它，所以不允许事后修改）。
  explicit PlaneCache(PlaneExtractorConfig config = {}) : mConfig(config) {}

  /// 查询（必要时计算）一帧的主导平面；该帧无可用平面时缓存「空」结果。
  [[nodiscard]] std::optional<PlaneObservation> lookup(const map::KeyFrame& frame);

  /// 已缓存的条目数（含「没有平面」的否定缓存）。
  [[nodiscard]] std::size_t size() const;

  /// 清空缓存（深度图被改写时调用）。
  void clear();

 private:
  PlaneExtractorConfig mConfig;
  mutable std::mutex mMutex;
  std::unordered_map<std::uint64_t, std::optional<PlaneObservation>> mEntries;
};

}  // namespace sfc_slam::mapping
