#pragma once

/**
 * @file reprojection_edge.h
 * @brief 归一化平面上的重投影边，供 motion-only BA 与局部 BA 共用。
 *
 * 为什么自己写边而不直接用 g2o 的 `EdgeProjectXYZ2UV`：
 * 那个边只接受一个 `focal_length`（fx == fy）。TUM 的 fx=517.3 / fy=516.5 并不相等，
 * 强行取平均会在主点之外引入系统性偏差。自己写边还能顺带满足 R-026 的对拍要求
 * ——解析雅可比可以与数值差分逐项比较。
 *
 * 误差定义在**去畸变后的归一化平面**上：
 *   e = (X/Z, Y/Z) - measurement
 * 信息矩阵取 diag(fx^2, fy^2)，因此 chi2 的量纲回到像素平方，
 * 鲁棒核阈值也就能直接按「像素」来理解。
 *
 * 顶点更新约定：`g2o::VertexSE3Expmap::oplusImpl` 做的是**左乘**
 * （`estimate = SE3Quat::exp(update) * estimate`），且 update 的分量顺序是
 * `[omega(3); upsilon(3)]` —— 旋转在前、平移在后，与本项目 `utils::Se3Vector`
 * 的 `[rho; phi]` 顺序相反。本文件的所有雅可比都按 g2o 的这个约定推导。
 */

#include <Eigen/Core>

#include <g2o/core/base_binary_edge.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

namespace sfc_slam::optimization {

/**
 * @brief 世界点投影到归一化平面的二元边。
 *
 * 顶点 0 是地图点（`g2o::VertexPointXYZ`，世界坐标），
 * 顶点 1 是相机位姿（`g2o::VertexSE3Expmap`，T_world_camera）。
 */
class ReprojectionEdge : public g2o::BaseBinaryEdge<2, Eigen::Vector2d, g2o::VertexPointXYZ,
                                                   g2o::VertexSE3Expmap> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  void computeError() override;
  void linearizeOplus() override;

  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;

  /**
   * @brief 误差对地图点（顶点 0）的解析雅可比，2x3。
   *
   * 单独暴露成返回普通矩阵的函数，而不是只藏在 `linearizeOplus()` 里：
   * `_jacobianOplus` 那几个成员是 `Eigen::Map`，只有在 g2o 的
   * `linearizeOplus(JacobianWorkspace&)` 分配过内存之后才指向有效地址，
   * 单测若直接调 `linearizeOplus()` 会往空指针写。
   * 把推导结果作为返回值公开，测试就能直接与数值差分对拍（R-026）。
   */
  [[nodiscard]] Eigen::Matrix<double, 2, 3> jacobianWithRespectToPoint() const;

  /**
   * @brief 误差对位姿（顶点 1）的解析雅可比，2x6。
   * @note 列顺序与 g2o `VertexSE3Expmap` 的增量一致：`[omega(3); upsilon(3)]`。
   */
  [[nodiscard]] Eigen::Matrix<double, 2, 6> jacobianWithRespectToPose() const;

  /// 判断该观测是否落在相机前方。深度为负的观测在优化里没有意义。
  [[nodiscard]] bool isDepthPositive() const;

  /// 归一化时允许的最小深度（米）。小于它的投影视为退化，误差置为大值。
  static constexpr double kMinimumDepth = 1e-6;

  /// 退化观测写入的误差量级。取得足够大，让 chi2 一眼看出异常。
  static constexpr double kDegenerateError = 1e6;
};

}  // namespace sfc_slam::optimization
