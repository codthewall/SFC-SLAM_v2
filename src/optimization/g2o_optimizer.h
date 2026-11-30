#pragma once

/**
 * @file g2o_optimizer.h
 * @brief 基于 g2o（Levenberg-Marquardt）的 Optimizer 实现。
 *
 * 求解器装配（BlockSolverX + LinearSolverEigen）：
 * - 用 `BlockSolverX`（pose/landmark 维度都取 Dynamic）而不是 `BlockSolver_6_3`：
 *   motion-only BA 里没有点顶点、local BA 里帧数可变，固定维度要求块大小在编译期
 *   确定；Dynamic 版本能同时覆盖两种形状，实现只有一份。
 * - 用 `LinearSolverEigen` 而不是 CHOLMOD/SuiteSparse：前者只依赖 Eigen 本身，
 *   不必在 Windows 上再处理一套 SuiteSparse DLL 依赖；本项目局部窗口的规模
 *   （几十帧、几千点）用 SimplicialLLT 足够。
 *
 * 鲁棒核的所有权：`OptimizableGraph::Edge::~Edge()` 里有
 * `release(_robustKernel)` —— **边自己释放鲁棒核**。所以每条边各 new 一个
 * `g2o::RobustKernelHuber` 并交给边，绝不可以在外面再套一层 unique_ptr
 * （那是 double free，在 Debug 下表现为进程 0xC0000005 而调用栈是空的）。
 * 也不共享同一个实例：`setDelta` 是成员状态，共享后一处改阈值会让所有边静默变形。
 */

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "optimization/optimizer.h"

namespace sfc_slam::optimization {

/**
 * @brief g2o 后端实现。
 *
 * 配置非法时构造函数抛 `std::invalid_argument`：配置错误属于编程错误，
 * 启动时立刻暴露比跑到第 300 帧才发现好。运行期失败
 * （观测不足、求解器拒绝初值）仍然走返回值。
 */
class G2oOptimizer final : public Optimizer {
 public:
  explicit G2oOptimizer(OptimizerConfig config = {});

  [[nodiscard]] const OptimizerConfig& config() const override { return mConfig; }

  [[nodiscard]] PoseOutcome refinePose(
      const camera::Camera& camera, const utils::Mat4& initialPose,
      const std::vector<PoseObservation>& observations,
      const std::optional<PosePrior>& prior = std::nullopt) const override;

  [[nodiscard]] BaOutcome localBundleAdjustment(
      const camera::Camera& camera, const std::vector<BaFrame>& frames,
      const std::vector<BaPoint>& points,
      const std::vector<BaObservation>& observations,
      const GravityPrior* gravity = nullptr) const override;

 private:
  OptimizerConfig mConfig;
};

}  // namespace sfc_slam::optimization
