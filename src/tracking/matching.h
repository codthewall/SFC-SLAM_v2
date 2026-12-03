/**
 * @file matching.h
 * @brief 投影匹配阶段：候选点 → 投影 → 半径内描述子匹配 → 深度门。
 *
 * 从 `tracker.cpp` 里独立出来，一是单文件规模（R-012），二是职责：这里是
 * 「谁和谁配对」的判定，`tracker.cpp` 负责「拿到配对之后怎么求位姿」。两者
 * 失败原因的排查手段完全不同（前者看匹配漏斗计数，后者看 PnP 内点数），
 * 混在一个翻译单元里容易互相掩盖。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "camera/camera.h"
#include "map/key_frame.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

namespace sfc_slam::tracking::detail {

/// 投影 + 匹配阶段的结果（漏斗计数在这里逐级累加）。
struct MatchingResult {
  /// 通过的对应，可直接喂给 PnP。
  std::vector<TrackedCorrespondence> correspondences;
  /// 候选地图点总数（参考帧 + 共视邻居）。只作诊断，不要当跟踪比例的分母。
  std::size_t candidateCount = 0;
  /// 参考帧自己的点里投影落在图内的数量——这才是「本帧可见参考点数」。
  std::size_t referenceVisibleCount = 0;
  std::size_t skippedProjection = 0;
  std::size_t skippedMatch = 0;
  std::size_t rejectedByRatio = 0;
  std::size_t droppedConflict = 0;
  std::size_t rejectedByDepth = 0;
  /// 因观测数不足被门槛挡掉的候选（只有 `minPointObservationsForTracking > 1` 时才非零）。
  std::size_t skippedFewObservations = 0;
  /// 因深度超过 `maxMatchingDepthMeters` 被挡掉的候选（门槛为 0 时恒为 0）。
  std::size_t skippedFarPoints = 0;
  /**
   * 局部地图收集（`collectCandidateMapPoints`）的耗时，毫秒。
   *
   * 诊断量：只给 `TrackBreakdown` 归因用，不参与任何判据。命中率统计与耗时统计
   * 分开记，是因为「候选变少」既可能来自地图真的变小，也可能来自去重变严格，
   * 用耗时去推原因一定会推错。
   */
  double timingMapMillis = 0.0;
};

/**
 * @brief 把候选地图点投影到当前帧，并在投影邻域内做描述子匹配。
 *
 * 候选点由 `tracking/local_map.h` 给出（参考帧 + 共视邻居，去重）。
 * PnP 求解本身在 `tracking/pnp_solver.h` 里，与这里分开：一个是「谁和谁配对」，
 * 一个是「给定配对解位姿」，分开后两边的失败原因不会互相掩盖。
 *
 * @param config 跟踪配置（搜索半径、比值检验、深度门、金字塔匹配等）。
 * @param input 当前帧输入。
 * @param reference 参考关键帧。
 * @param camera 相机模型。
 * @param initialPose 本次使用的位姿初值，`T_world_camera`。
 * @return 对应集合与逐级漏斗计数。
 */
[[nodiscard]] MatchingResult collectCorrespondences(const TrackerConfig& config,
                                                    const TrackInput& input,
                                                    const map::KeyFrame& reference,
                                                    const camera::Camera& camera,
                                                    const utils::Mat4& initialPose);

/**
 * @brief 当前帧相对参考关键帧的中位视差（度）。
 *
 * 逐点算「参考相机中心 → 点」与「当前相机中心 → 点」两条视线的夹角，取中位数。
 * 纯旋转时几乎为 0，相机真的横移了才会张开；用中位数而不是均值，是为了让少数
 * 远处点（夹角接近 0）不把整体拉平，也让少数错配点（夹角异常大）不把整体拉爆。
 *
 * @param correspondences 本帧通过的对应。
 * @param referencePose 参考关键帧位姿。
 * @param pose 本帧位姿。
 * @return 中位视差角（度）；对应少于 2 条时返回 0（表示「未测量」）。
 */
[[nodiscard]] double medianParallaxDegrees(const std::vector<TrackedCorrespondence>& correspondences,
                                           const utils::Mat4& referencePose, const utils::Mat4& pose);

/**
 * @brief 把对应里的地图点编号抽成升序去重的快照，供下一帧的 tie-break 历史使用。
 *
 * 快照而不是引用：对应集在 PnP / BA 之后就地作废，而历史要活到下一帧；同时
 * 「同一批次点被两个特征各配一次」在这里被压掉，历史集合只表达「出现过」。
 *
 * @param correspondences 本帧通过的对应。
 * @return 升序的地图点编号。
 */
[[nodiscard]] std::vector<std::uint64_t> matchedPointIds(
    const std::vector<TrackedCorrespondence>& correspondences);

}  // namespace sfc_slam::tracking::detail
