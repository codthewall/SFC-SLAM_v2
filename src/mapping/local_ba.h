#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "optimization/optimizer.h"

namespace sfc_slam::mapping {

/**
 * @brief 局部 BA 的参数。
 *
 * `maxCovisibleKeyFrames` 与 `LocalMapperConfig` 的同名字段必须取同一个值：
 * 局部窗口和三角化窗口不一样大时，刚建出来的点会被 BA 直接排除在外，
 * 「建了点却从没被优化过」这类问题极难从地图上看出来。
 */
struct LocalBaConfig {
  /// 当前帧的共视邻域大小（不含当前帧自身），决定窗口里有多少个自由帧。
  std::size_t maxCovisibleKeyFrames = 10;
  /// 一个地图点至少在窗口里被观测几次才参与优化。
  /// 少于 2 次时点沿视线方向没有约束，自由位姿能把它推到任意深度。
  std::size_t minObservationsPerPoint = 2;
  /// 是否把窗口里最新的关键帧钉住（即 adjustLocalMap 的第一个参数）。
  ///
  /// 默认必须开。本项目的局部 BA 只用重投影残差，地图点没有深度先验，于是
  /// 「整窗平移 + 所有点跟着平移」是 Hessian 的近似零空间：解在这一维上几乎不花
  /// 代价，Levenberg 的 lambda=1e-5 拉不住它。实测把这一帧放开（fixedFrames 非空
  /// 时）会滑出去 0.6~1.7 m，chi2 依旧收敛、残差仍约 1 像素——也就是「几何自洽
  /// 但位置荒谬」，下一帧跟踪立刻退化（内点/对应 0.53 -> 0.47，80 帧内紧急插帧
  /// 从 14 涨到 20）。想让最新帧参与优化，前提是先给地图点加深度先验或加
  /// gauge prior，否则只能钉住。
  bool pinNewestKeyFrame = true;
};

/// 窗口里的一个关键帧：`fixed` 为真表示只提供观测、位姿不动。
struct LocalBaFrame {
  map::KeyFrame* keyFrame = nullptr;
  bool fixed = false;
};

/**
 * @brief 一次局部 BA 的结论与统计。
 *
 * `window` 与 `windowPoints` 的顺序，就是交给求解器的 `BaFrame` / `BaPoint`
 * 顺序。保留这个顺序不是为了好看：想拿同一份输入去直调 g2o 对拍，或者想把
 * 求解器输出按编号对回地图，都只能靠它。
 */
struct LocalBaSummary {
  /// 参与优化的关键帧，自由帧在前、固定帧在后。
  std::vector<LocalBaFrame> window;
  /// 参与优化的地图点，按编号升序。
  std::vector<map::MapPoint*> windowPoints;
  /// 实际交给求解器的观测条数。
  std::size_t observationCount = 0;
  /// 因窗口内观测次数不足而被排除的地图点数。
  std::size_t droppedUnderConstrainedPoints = 0;
  /// 求解器报告的初始/终止卡方（像素平方量纲）。
  double initialChi2 = 0.0;
  double finalChi2 = 0.0;
  /// 迭代次数与是否收敛。
  int iterations = 0;
  bool converged = false;
  /// 求解器跳过的观测数（点在相机后方或去畸变失败）。
  std::size_t skippedObservations = 0;
};

/// 成功返回统计，失败返回原因；失败时地图一个字节都不改。
using LocalBaOutcome = std::variant<LocalBaSummary, optimization::OptimizationError>;

/**
 * @brief 对当前关键帧及其共视邻域做一次局部光束法平差。
 *
 * 窗口构成：
 *  - 自由帧：当前关键帧的共视邻域（按权重降序取前 `maxCovisibleKeyFrames` 个）；
 *  - 固定帧：自由帧的共视邻居中不在窗口里的那些，位姿不动，只提供观测。
 *
 * 锚定来自两处，缺一不可：当前关键帧被钉住，消掉整窗的平移旋转；固定帧的
 * 观测把地图点接到地图其余部分上，否则窗口可以连同点一起缩放而残差不变。
 *
 * 回填是原子的：先校验所有解都是刚体变换、数量与输入一致，再统一写回。
 * 中途发现异常就整体放弃，宁可不优化，也不留下「一半新一半旧」的地图。
 *
 * @param map 地图，观测与位姿的唯一写入口。
 * @param keyFrame 刚插入（或刚被判定需要优化）的关键帧，必须已属于 `map`。
 * @param optimizer 优化后端，通过抽象接口调用。
 * @param config 参数，非法时返回 `kInvalidConfig` 而不是抛异常。
 * @return 统计或错误原因。
 */
[[nodiscard]] LocalBaOutcome adjustLocalMap(map::Map& map,
                                            map::KeyFrame& keyFrame,
                                            const optimization::Optimizer& optimizer,
                                            const LocalBaConfig& config = {});

/**
 * @brief 校验参数；合法返回空字符串。
 */
[[nodiscard]] std::string validateLocalBaConfig(const LocalBaConfig& config);

}  // namespace sfc_slam::mapping
