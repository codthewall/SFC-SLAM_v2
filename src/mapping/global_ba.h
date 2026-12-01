#pragma once

/**
 * @file global_ba.h
 * @brief 全局光束法平差：用整张地图的全部观测优化一次所有关键帧位姿与地图点。
 *
 * ## 为什么需要它（和局部 BA 差在哪）
 * 局部 BA 只优化「当前关键帧 + 共视邻域」，窗口外的位姿与点一个不动。于是每一
 * 段窗口的误差各自独立地留在轨迹里：逐帧增量看着都对，整条轨迹却缓慢鼓出去
 * ——633 帧全量实测的中位误差只有 6 cm、最大却到 21 cm，形态是低频摆动而不是
 * 白噪声（误差自相关 lag1≈0.99）。这种误差只能在**全局**层面被重新分配。
 *
 * ## 为什么全局 BA 不会把整张地图一起漂走
 * 重投影残差对「整图相似变换」是不敏感的：把位姿和点一起旋转平移，像素残差
 * 一模一样。唯一的绝对约束来自深度残差——每条观测都带该帧实测深度，
 * `(R·X + t).z = d` 不是相似变换不变式（缩放会让所有深度线性偏差），
 * 所以把 `measuredDepthMeters` 一起送进 BA 是这里不可省略的一步，而不是
 * 可选的「精度增强」。第一帧位姿另外被固定住，消掉剩余的 6 自由度。
 *
 * ## 用法
 * 只在整段数据跑完之后调一次（`System::shutdown` 里、写轨迹之前），
 * 它不属于实时路径：中途调用会让还没到来的帧基于「被重排过的地图」跟踪，
 * 那正是闭环回写当年把 RPE 顶坏 38% 的原因（见 ModuleConfigs::loopClosureEnabled）。
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>

#include "map/map.h"
#include "optimization/optimizer.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::mapping {

/// 全局 BA 的参数。
struct GlobalBaConfig {
  /// 参与优化的关键帧数低于此值直接跳过（点太少时全局 BA 只是噪声放大器）。
  std::size_t minKeyFrames = 8;
  /// 一个地图点至少要有的观测数；只有 1 次观测的点没有重投影约束，只靠深度边。
  std::size_t minObservationsPerPoint = 2;
  /// 是否装配重力/平面先验（倾斜漂移的唯一绝对参考）。
  bool gravityPriorEnabled = true;
  /// 平面法向与重力方向的允许偏差（1σ，度）。
  double gravitySigmaDegrees = 2.0;
  /// 各帧平面法向的一致性下限（0–1）；低于它放弃整条先验。
  double gravityMinAgreement = 0.8;
  /// 聚类后精修门（度），只保留与主群夹角不超过该值的帧；0 表示不精修。
  double gravityRefineDegrees = 2.0;
  /// 构建先验时的抽帧步长（1 = 逐帧投票）。与局部 BA 共用 `Optimization` 段的同名键。
  std::size_t gravityFrameStride = 2;
  /// 求解参数（迭代次数、Huber 阈值、深度 σ 都在这里）。
  optimization::OptimizerConfig solver;
};

/// 一个关键帧的位姿修正量：`delta = T_new * T_old^{-1}`，作用在旧位姿的左侧。
struct KeyFrameCorrection {
  double timestamp = 0.0;  ///< 该关键帧的时间戳，用于把修正插值到中间帧
  utils::Mat4 delta = utils::identityTransform();
};

/// 一条观测的残差分布（残差审计用）。
///
/// 为什么值得单独统计：全局 BA 的卡方除以观测数常年停在 500 附近
/// （折算像素残差约 22 px），而像素阈值只有 4 px —— 说明送进全局问题的观测里
/// 混着一批错配。这个结构把「错配有多少条、极端到什么程度」摊开，而不是让
/// 二次型把它糊成一个总数。
struct ResidualSummary {
  std::size_t count = 0;      ///< 参与统计的观测数（投到相机后方的观测不计）
  double rmsPixels = 0.0;     ///< 重投影残差 RMS（像素）
  double medianPixels = 0.0;  ///< 重投影残差中位（像素）
  double p90Pixels = 0.0;     ///< 重投影残差 90 分位（像素）
  double maxPixels = 0.0;     ///< 重投影残差最大（像素）
  std::size_t withinTwoPixels = 0;    ///< 残差 ≤ 2 px
  std::size_t withinFourPixels = 0;   ///< 残差 ≤ 4 px（等于跟踪用的内点阈值）
  std::size_t withinEightPixels = 0;  ///< 残差 ≤ 8 px
  std::size_t beyondOutlierPixels = 0;  ///< 残差 > 8 px，按错配看待
  std::size_t depthCount = 0;           ///< 有实测深度的观测数
  double depthRmsMeters = 0.0;          ///< 深度残差 RMS（米）
  double depthMedianMeters = 0.0;       ///< 深度残差中位（米）
  double depthMaxMeters = 0.0;          ///< 深度残差最大（米）
  // 深度残差分档：σ 只有 5 mm，而深度残差中位 15 mm、RMS 116 mm、最大 2 m，
  // 是一个典型的重尾分布。chi2/观测 ≈ 600 里绝大部分来自这条尾巴，不是来自
  // 重投影——只看总数会误判成「大量错配」。
  std::size_t depthWithinTwoCm = 0;
  std::size_t depthWithinFiveCm = 0;
  std::size_t depthWithinTenCm = 0;
  std::size_t depthWithinFiftyCm = 0;
  std::size_t depthBeyondFiftyCm = 0;
};

/// 单个关键帧的残差聚合，用来定位「错配集中在哪几帧」。
struct FrameResidual {
  std::uint64_t keyFrameId = 0;
  double timestamp = 0.0;
  std::size_t observations = 0;
  double rmsPixels = 0.0;
  double maxPixels = 0.0;
  double depthRmsMeters = 0.0;
};

/// 一次全局 BA 的统计。
struct GlobalBaReport {
  /// 是否真的在校验通过后写回了地图。为 false 时地图一个字节都没改。
  bool applied = false;
  /// 跳过或失败的原因（applied 为 true 时为空）。
  std::string message;
  std::size_t frames = 0;        ///< 参与优化的关键帧数（含 1 个固定帧）
  std::size_t points = 0;        ///< 参与优化的地图点数
  std::size_t observations = 0;  ///< 实际装配的观测量
  double initialChi2 = 0.0;      ///< 优化前卡方（像素平方量纲）
  double finalChi2 = 0.0;        ///< 优化后卡方
  int iterations = 0;            ///< 实际迭代次数
  double meanFrameShiftMeters = 0.0;  ///< 关键帧平移修正量的均值
  double maxFrameShiftMeters = 0.0;   ///< 关键帧平移修正量的最大值
  /// 每个关键帧的修正量，按时间戳升序；供上层把修正插值到完整轨迹。
  std::vector<KeyFrameCorrection> corrections;
  /// 优化前的残差分布（用装配时的位姿与点位置算）。
  ResidualSummary before;
  /// 优化后的残差分布（用求解器返回的位姿与点位置算）。
  ResidualSummary after;
  /// 每帧残差，按 RMS 从大到小排序；用于定位错配集中的帧。
  std::vector<FrameResidual> worstFrames;
};

/// `refineGlobally` 的结果：成功返回统计，失败返回带原因的优化错误。
using GlobalBaOutcome = std::variant<GlobalBaReport, optimization::OptimizationError>;

/**
 * @brief 对整张地图做一次全局 BA，并把解写回地图。
 *
 * @param map 地图，位姿与点位置的唯一写入口。
 * @param camera 相机模型。
 * @param optimizer 优化后端。
 * @param config 参数；`minKeyFrames` / `minObservationsPerPoint` 不满足时返回
 *        `applied=false` 的报告而不是错误——「数据不够」不是故障。
 * @return 统计或错误原因。
 */
[[nodiscard]] GlobalBaOutcome refineGlobally(map::Map& map, const camera::Camera& camera,
                                             const optimization::Optimizer& optimizer,
                                             const GlobalBaConfig& config);

/// 校验参数；合法返回空字符串。
[[nodiscard]] std::string validateGlobalBaConfig(const GlobalBaConfig& config);

}  // namespace sfc_slam::mapping
