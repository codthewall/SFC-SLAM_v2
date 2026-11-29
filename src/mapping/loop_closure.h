#pragma once

/**
 * @file loop_closure.h
 * @brief 把位姿图的结果写回地图（计划 P2.3）。
 *
 * ## 为什么地图点要跟着关键帧一起搬
 * 闭环修正的是位姿，但地图点的坐标是「建它那一帧的位姿 × 深度/三角化」算出来的。
 * 只改位姿不改点，下一帧投影就会把点打到错误位置，跟踪立刻退化。所以每个地图点
 * 都要按**参考关键帧**（观测它的关键帧里编号最小的那个）的修正量整体搬过去：
 * 同一个点只搬一次，避免被多个观测者重复变换。
 *
 * ## 为什么用「最小 id 的观测者」当参考
 * 最小 id 的观测者就是首次观测到它的关键帧，也就是给它赋初值的那一帧。用它的
 * 修正量搬点，等价于「假设这个点的局部几何是对的、只是整体被那帧的位姿误差带偏了」。
 * 换成最大 id 或加权平均都会把后期的漂移重新注入早期地图，闭环就白做了。
 */

#include <cstddef>
#include <cstdint>
#include <vector>

#include "utils/se3.h"

namespace sfc_slam::map {
class Map;
}  // namespace sfc_slam::map

namespace sfc_slam::mapping {

/**
 * @brief 闭环修正的规模统计，用于日志与验收。
 */
struct LoopCorrectionSummary {
  /// 被移动的关键帧数（修正量大于机器精度的）。
  std::size_t movedKeyFrames = 0;
  /// 被移动的地图点数。
  std::size_t movedMapPoints = 0;
  /// 所有关键帧修正量里的最大平移，米。
  double maxTranslationShift = 0.0;
  /// 所有关键帧修正量里的最大旋转，弧度。
  double maxRotationShiftRadians = 0.0;
};

/**
 * @brief 按位姿图结果修正地图中的关键帧位姿与地图点位置。
 * @param map 地图，会被就地修改。
 * @param keyFrameIds 参与优化的关键帧编号，顺序与 `correctedPoses` 一致。
 * @param correctedPoses 对应的新位姿（T_world_camera）。
 * @return 修正规模统计。
 *
 * 编号在 `keyFrameIds` 里找不到对应关键帧（被剔除）时跳过该条，不影响其余修正。
 */
[[nodiscard]] LoopCorrectionSummary applyLoopCorrection(
    map::Map& map, const std::vector<std::uint64_t>& keyFrameIds,
    const std::vector<utils::Mat4>& correctedPoses);

}  // namespace sfc_slam::mapping
