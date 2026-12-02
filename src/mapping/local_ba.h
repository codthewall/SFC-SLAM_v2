#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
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

class PlaneCache;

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
  /**
   * @brief 允许「只被观测到 1 次、但那一帧有实测深度」的点进入局部 BA。
   *
   * 上面那条「少于 2 次时点沿视线方向没有约束」的前提是**只有重投影**。
   * 一旦开了 `OptimizerConfig::depthSigmaMeters`，`DepthXyzEdge` 会把点沿视线
   * 钉在实测深度上——重投影管横向、深度边管纵向，单观测点在两个方向上都受约束，
   * 前提就不再成立。
   *
   * 为什么需要：fr2_desk 实测 55.9% 的地图点只有一条观测，这些点的重投影残差
   * RMS 8.32 px、占全图残差能量的 45.8%，而它们**从来没进过任何 BA**。
   * `globalBaMinObservations` 从 4 降到 2 只让地图 RMS 从 5.79 掉到 3.95 px、
   * ATE 动 0.4 mm，就是因为这批点一直不在优化范围里。
   *
   * 默认关闭：它改变的是「哪些点参与优化」这一根本约定（R-034），必须单独
   * A/B。打开时 `minObservationsPerPoint` 必须取 1，由校验函数保证。
   */
  bool allowSingleObservationPoints = false;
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
  /**
   * @brief 改成钉住窗口里**最老**的一帧。
   *
   * 钉最新帧时整窗都不许动，当前帧的姿态无论偏多少都改不了：地图与当前帧之间的
   * 差只能靠下一帧重新观测来「追」。钉最老帧则相反——最老帧已经和地图其余部分
   * 咬合好了，把它当锚点后当前帧可以自由修正，重力边也才能作用在真正要改的那一帧上。
   *
   * 默认关闭：它改变的是 gauge 落点，必须和有绝对参考（重力先验）一起评估。
   */
  bool pinOldestKeyFrame = false;
  /**
   * @brief 是否在局部 BA 里装重力先验边。
   *
   * 全局 BA 只在最后（或闭环后）跑一次，fr2_desk 上 roll/pitch 的 0.8–1.0° 倾斜是
   * 25 s 周期的振荡：两次全局 BA 之间，倾斜已经被写进地图并传给后续帧。把同一条
   * 先验挂到每次局部 BA 上，才能在倾斜形成时就压住它。
   *
   * 默认关闭。先验只在窗口内自由帧上装边（被钉住的最新帧没有变量，装上去只是常数），
   * 帧数少于 `gravityMinFrames` 或平面/一致性不合格时不装，行为退回到没有先验的局部 BA。
   */
  bool gravityPriorEnabled = false;
  /// 局部 BA 重力边的 σ（度）。取值依据见 `GravityPriorBuildConfig::sigmaDegrees`。
  double gravitySigmaDegrees = 2.0;
  /// 局部 BA 重力先验的聚类精修门（度，0 表示不精修）。
  double gravityRefineDegrees = 2.0;
  /// 每隔多少个窗口帧抽一帧做平面提取。窗口只有十来个帧，取 1 更稳、取 2 更快。
  std::size_t gravityFrameStride = 2;
  /// 至少要有这么多帧给出可用平面才装先验；不足时退回无先验的局部 BA。
  std::size_t gravityMinFrames = 5;
  /**
   * @brief 额外借多少张历史关键帧来投票（0 表示只用窗口内的帧）。
   *
   * 窗口里能拿到平面的帧只有三到九张（fr2_desk 实测），这么点样本在「桌面 vs 墙面」
   * 之间分不出胜负：238 次局部 BA 里有 182 次卡在「前两大簇势均力敌」，装上先验的
   * 只有 2 次。历史帧的位姿在本次求解里是固定的，给它们装边只会往 chi2 里加常数，
   * 所以它们只投票、不进 `frames`；借来的帧越多，方向估计越稳，代价是每次 BA 多几次
   * 平面查询（有 `PlaneCache` 兜着，同一帧只算一次）。
   *
   * 默认 0：借帧改变的是先验的来源，必须单独评估。
   */
  std::size_t gravityContextKeyFrames = 0;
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
 * @param cache 平面量测缓存（可为空；只影响重力先验的构建速度，不影响结果）。
 * @return 统计或错误原因。
 */
[[nodiscard]] LocalBaOutcome adjustLocalMap(map::Map& map,
                                            map::KeyFrame& keyFrame,
                                            const optimization::Optimizer& optimizer,
                                            const LocalBaConfig& config = {},
                                            PlaneCache* cache = nullptr);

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
  /**
   * @brief 本次局部 BA 使用的重力先验；没装先验时为空。
   *
   * 先验在这里装配而不是求解时现算：装配在主线程（可以读地图与深度图），求解在
   * 后台线程只碰这份副本。观测里的帧下标对应 `frames`，因此只用窗口里靠前的自由帧
   * （固定帧在 `frames` 末尾，装上去也只会得到常数残差）。
   */
  std::optional<optimization::GravityPrior> gravity;
};

/// 快照装配结果：成功给出快照，失败给出原因。
using LocalBaSnapshotOutcome = std::variant<LocalBaSnapshot, optimization::OptimizationError>;

/**
 * @brief 在主线程装配一份局部 BA 快照（不做求解、不写地图）。
 *
 * @param map 地图；只读。
 * @param keyFrame 刚插入的关键帧，必须已属于 `map` 且带相机模型。
 * @param config 参数。
 * @param cache 平面量测缓存（可为空）。
 * @return 快照，或装配失败的原因（配置非法、关键帧不属于地图、窗口内没有观测）。
 */
[[nodiscard]] LocalBaSnapshotOutcome captureLocalBaSnapshot(map::Map& map,
                                                            map::KeyFrame& keyFrame,
                                                            const LocalBaConfig& config = {},
                                                            PlaneCache* cache = nullptr);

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
