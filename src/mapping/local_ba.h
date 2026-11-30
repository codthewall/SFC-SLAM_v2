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

namespace sfc_slam::camera {
class Camera;
}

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

/**
 * @brief 局部 BA 的一份快照：装配时刻的位姿、点位置与观测。
 *
 * 存在的理由是**把求解挪到别的线程**。地图对象（`KeyFrame` / `MapPoint`）本身
 * 没有任何锁，装配与写回都只能在主线程做；求解只碰这份纯数据副本，因此后台线程
 * 完全不需要访问地图。`mapFrames` / `mapPoints` 在写回时用来把解对回对象，
 * `posesAtCapture` / `positionsAtCapture` 用来判断「这份快照是不是已经过期」。
 */
struct LocalBaSnapshot {
  std::vector<LocalBaFrame> mapFrames;       ///< 与 `frames` 一一对应的写回目标
  std::vector<map::MapPoint*> mapPoints;     ///< 与 `points` 一一对应的写回目标
  std::vector<optimization::BaFrame> frames;
  std::vector<optimization::BaPoint> points;
  std::vector<optimization::BaObservation> observations;
  std::vector<utils::Mat4> posesAtCapture;   ///< 装配时各帧位姿（过期判定用）
  std::vector<Eigen::Vector3d> positionsAtCapture;  ///< 装配时各点位置（过期判定用）
  /// 装配前因窗口内观测不足而被排除的点数（只进统计，不参与求解）。
  std::size_t droppedUnderConstrainedPoints = 0;
  /// 相机模型（属于地图外部、生命周期比快照长）；后台线程求解时要用它。
  const camera::Camera* camera = nullptr;
};

/// 快照装配结果：成功给出快照，失败给出原因。
using LocalBaSnapshotOutcome = std::variant<LocalBaSnapshot, optimization::OptimizationError>;

/**
 * @brief 在主线程装配一份局部 BA 快照（不做求解、不写地图）。
 *
 * @param map 地图；只读。
 * @param keyFrame 刚插入的关键帧，必须已属于 `map` 且带相机模型。
 * @param config 参数。
 * @return 快照，或装配失败的原因（配置非法、关键帧不属于地图、窗口内没有观测）。
 */
[[nodiscard]] LocalBaSnapshotOutcome captureLocalBaSnapshot(map::Map& map,
                                                            map::KeyFrame& keyFrame,
                                                            const LocalBaConfig& config = {});

/// 写回结果：被采纳时 `summary` 有效；过期项单独计数而不是整体放弃。
struct LocalBaApplyReport {
  bool accepted = false;      ///< 解通过校验并至少写回了一项
  std::string message;        ///< 未采纳的原因
  LocalBaSummary summary;     ///< 采纳时的统计（chi2、迭代次数、窗口）
  std::size_t staleFrames = 0;  ///< 求解期间被剔除或已被别的写入改过、因而跳过的帧
  std::size_t stalePoints = 0;  ///< 同上，地图点
  std::size_t appliedFrames = 0;  ///< 实际写回的帧数
  std::size_t appliedPoints = 0;  ///< 实际写回的点数
};

/**
 * @brief 把求解结果写回地图（主线程调用）。
 *
 * 异步求解期间地图可能被剔除过：被标坏的帧/点、或者位姿/位置已经不等于快照值的
 * 对象，一律跳过而不是硬写——写回一个基于旧地图的解，比不写回更糟。
 */
[[nodiscard]] LocalBaApplyReport applyLocalBaSolution(const LocalBaSnapshot& snapshot,
                                                      const optimization::OptimizationResult& result,
                                                      std::uint64_t keyFrameId = 0);

}  // namespace sfc_slam::mapping
