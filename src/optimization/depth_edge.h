#pragma once

/**
 * @file depth_edge.h
 * @brief 相机系 z 方向的一元深度边，供 motion-only BA 用实测深度约束位姿。
 *
 * 为什么需要它：
 * 重投影边把世界点约束到一条**射线上**，对「沿射线方向的深度」完全不敏感。
 * desk2 这类桌面场景里共视点近似共面，位姿在这个退化方向上没有约束，
 * 表现为位姿在几十帧里缓慢摆动（实测俯仰 ±10°、ATE 约 0.10 m），
 * 而重投影 chi2 始终很小 —— 局部自洽、全局错位。
 * RGB-D 的实测深度恰好张成这个缺失方向，所以补一条深度边。
 *
 * 误差定义（米）：
 *   e = (R * X_world + t).z() - measurement
 * 其中 `R, t` 来自 `g2o::VertexSE3Expmap` 的估计值，其约定是
 * `Y_camera = R * X_world + t`（即存的是 T_camera_world，与项目 T_world_camera 差一个逆，
 * 转换在 g2o_optimizer.cpp 的 toSe3Quat 里做）。
 *
 * 顶点更新约定：`VertexSE3Expmap::oplusImpl` 为左乘，增量顺序是 `[omega(3); upsilon(3)]`，
 * 雅可比据此推导（见 depth_edge.cpp）。
 */

#include <Eigen/Core>

#include <g2o/core/base_unary_edge.h>
#include <g2o/types/sba/vertex_se3_expmap.h>

namespace sfc_slam::optimization {

/**
 * @brief 观测一个地图点沿相机 z 轴的实测深度。
 *
 * 顶点 0 是相机位姿（`g2o::VertexSE3Expmap`），地图点固定在该边的成员里：
 * motion-only BA 中地图点不参与优化，用不上顶点；
 * 用 BaseUnaryEdge 省掉一条固定顶点的装配，也避免图规模无谓翻倍。
 */
class DepthResidualEdge : public g2o::BaseUnaryEdge<1, double, g2o::VertexSE3Expmap> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  /// 被观测点的世界坐标（T_camera_world 约定下代入即可）。
  void setPointWorld(const Eigen::Vector3d& pointWorld) { mPointWorld = pointWorld; }

  /// 读取被观测点，供测试与日志使用。
  [[nodiscard]] const Eigen::Vector3d& pointWorld() const { return mPointWorld; }

  void computeError() override;
  void linearizeOplus() override;

  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;

  /**
   * @brief 误差对位姿增量 `[omega(3); upsilon(3)]` 的解析雅可比，1x6。
   *
   * 与 `ReprojectionEdge::jacobianWithRespectToPose` 同理单独暴露成返回值：
   * `_jacobianOplusXi` 是 `Eigen::Map`，只有 g2o 分配过 workspace 之后才可写，
   * 单测直接调 `linearizeOplus()` 会写到空指针上。
   */
  [[nodiscard]] Eigen::Matrix<double, 1, 6> jacobianWithRespectToPose() const;

  /**
   * @brief 深度残差的硬门（米）：超过它的观测整条丢掉。
   *
   * fr2_desk 全量实测：深度边残差 Huber 之后仍有 6.4 m 的离群（RMS 0.154 m、中位 0.011 m），
   * 这些点来自 RGB-D 在窗边/反光面上的失效读数。Huber 只是把权重压小，方向错的梯度照样进
   * 正规方程；硬门把整条边（误差与雅可比都置零）从这一轮里摘掉。
   */
  void setOutlierThreshold(double meters) { mOutlierMeters = meters; }

  /// 当前硬门（米）；<= 0 表示关闭。
  [[nodiscard]] double outlierThresholdMeters() const { return mOutlierMeters; }

  /// 相机系下的点；z <= 0 表示点在相机后方或贴着光心，该边没有意义。
  [[nodiscard]] Eigen::Vector3d pointInCamera() const;

  /// 归一化时允许的最小深度（米），与 ReprojectionEdge 保持一致。
  static constexpr double kMinimumDepth = 1e-6;

  /// 退化观测写入的误差量级，让 chi2 一眼看出异常。
  static constexpr double kDegenerateError = 1e6;

 private:
  Eigen::Vector3d mPointWorld = Eigen::Vector3d::Zero();
  /// 深度残差硬门，米；<= 0 关闭。
  double mOutlierMeters = 0.3;
  /// 上一次 computeError 是否被硬门摘掉（雅可比因此也必须置零）。
  bool mGated = false;
};

}  // namespace sfc_slam::optimization
