#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "mapping/local_ba.h"
#include "optimization/optimizer.h"

namespace sfc_slam::mapping {

class PlaneCache;

namespace local {

/// 局部窗口：自由帧（可动）+ 固定帧（只读观测）+ 只投票的上下文帧。
struct Window {
  std::vector<map::KeyFrame*> freeFrames;   ///< 参与优化、位姿可改
  std::vector<map::KeyFrame*> fixedFrames;  ///< 参与优化、位姿不动
  /**
   * @brief 只参与重力方向投票、不进 BA 的历史帧。
   *
   * 窗口里的平面样本只有三到九个（fr2_desk 实测每次局部 BA 抽到 3–9 帧），
   * 这么点样本在「桌面 vs 墙面」之间分不出胜负：238 次局部 BA 里有 182 次卡在
   * 「前两大簇势均力敌」。把地图里已有的关键帧借来投票（它们只影响方向，不装边、
   * 不进 `frames`），样本量才够。
   */
  std::vector<map::KeyFrame*> contextFrames;
};

/// 组装一条优化错误（错误码 + 原样消息），供装配与写回两侧共用。
[[nodiscard]] optimization::OptimizationError makeError(
    optimization::OptimizationErrorCode code, std::string message);

/**
 * @brief 收集以 `keyFrame` 为中心的局部窗口。
 *
 * 自由帧是当前帧加它的共视邻居；固定帧是这些自由帧的共视邻居里不在自由帧中的那些。
 * 固定帧不是可选项：窗口里若只有自由帧，整个窗口存在 6 自由度规范不变性，LM 会在
 * 零空间里乱走。
 *
 * @param map 地图，只读（返回的是可写指针，供 BA 之后的写回使用）。
 * @param keyFrame 刚插入的关键帧，必须已属于 `map`。
 * @param config 参数（只用到 `maxCovisibleKeyFrames`）。
 * @return 窗口；相机不一致或已被标坏的帧不会进窗口。
 */
[[nodiscard]] Window collectWindow(map::Map& map, map::KeyFrame& keyFrame,
                                   const LocalBaConfig& config);

/**
 * @brief 选出参与优化的地图点。
 *
 * 少于 `minObservations` 次观测的点沿视线方向没有约束，交给求解器只会被自由位姿推到
 * 任意深度。
 *
 * 唯一的例外是 `config.allowSingleObservationPoints`：单观测点在重投影上确实没有
 * 纵向约束，但只要那一帧在该像素有实测深度，BA 就会给它建一条 `DepthXyzEdge`，
 * 纵向自由度由深度边钉住。此时要求「观测不足 2 次的点必须有实测深度」，
 * 没深度的点仍然按原规则丢弃。
 *
 * @param map 地图，只读。
 * @param window 局部窗口。
 * @param config 参数；用到 `minObservationsPerPoint` 与 `allowSingleObservationPoints`。
 * @param droppedUnderConstrained 输出：因观测不足被丢弃的点数。
 * @return 地图点，按编号升序。
 */
[[nodiscard]] std::vector<map::MapPoint*> collectPoints(map::Map& map, const Window& window,
                                                        const LocalBaConfig& config,
                                                        std::size_t& droppedUnderConstrained);

/**
 * @brief 把窗口与点装配成一份快照（含可选的窗口内重力先验）。
 *
 * 钉住哪一帧就是选 gauge 落在哪一帧：`pinOldestKeyFrame` 时钉窗口里最老的自由帧
 * （当前帧可以动），否则钉当前帧。没有固定帧时只能钉当前帧，否则整窗平移是零空间。
 *
 * @param window 局部窗口。
 * @param points 参与优化的地图点。
 * @param config 参数。
 * @param cache 平面量测缓存（可为空；只影响速度，不影响结果）。
 * @return 快照；`camera` 等字段仍需调用方补齐。
 */
[[nodiscard]] LocalBaSnapshot buildInput(const Window& window,
                                         const std::vector<map::MapPoint*>& points,
                                         const LocalBaConfig& config, PlaneCache* cache = nullptr);


}  // namespace local

}  // namespace sfc_slam::mapping
