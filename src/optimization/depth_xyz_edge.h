#pragma once

/**
 * @file depth_xyz_edge.h
 * @brief 「位姿 + 地图点」的二元深度边，供局部 BA 用实测深度锚定地图点的深度。
 *
 * 与 `DepthResidualEdge`（一元，只连位姿）的分工：
 * - motion-only BA 中地图点固定不动，只需要位姿上的深度残差；
 * - 局部 BA 中位姿与点都在动，深度残差必须同时给出对两者的雅可比，
 *   才能把点沿视线方向「钉」在实测深度上。
 *
 * 为什么局部 BA 需要它：地图点由建图帧的位姿反投影得到，位姿误差会整片复制到点里；
 * 之后跟踪这些点又会复现同样的误差（自洽但不正确）。重投影对「点沿视线方向的偏移」
 * 完全不敏感，这个误差因此可以无限累积。实测深度是唯一直接观测该自由度的量。
 *
 * 误差定义（米）：e = (R * X_world + t).z - measurement
 */

#include <Eigen/Core>

#include <g2o/core/base_binary_edge.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

namespace sfc_slam::optimization {

/**
 * @brief 一条「某帧观测到某点，测得深度 z」的约束。
 *
 * 顶点 0 是地图点（世界坐标），顶点 1 是相机位姿
 * （`g2o::VertexSE3Expmap`，g2o 约定存 T_camera_world）。
 */
class DepthXyzEdge : public g2o::BaseBinaryEdge<1, double, g2o::VertexPointXYZ,
                                                g2o::VertexSE3Expmap> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  /// 深度残差硬门（米）；<= 0 关闭。语义与 DepthResidualEdge::setOutlierThreshold 一致。
  void setOutlierThreshold(double meters) { mOutlierMeters = meters; }

  void computeError() override;
  void linearizeOplus() override;

  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;

  /// 误差对位姿增量 `[omega(3); upsilon(3)]` 的解析雅可比，1x6（同 DepthResidualEdge）。
  [[nodiscard]] Eigen::Matrix<double, 1, 6> jacobianWithRespectToPose() const;

  /// 误差对世界点的雅可比，1x3：深度只对点在相机系 z 方向的位移敏感，即 R 的第三行。
  [[nodiscard]] Eigen::Matrix<double, 1, 3> jacobianWithRespectToPoint() const;

  /// 相机系下的点（z <= 0 表示在相机后方，该边无意义）。
  [[nodiscard]] Eigen::Vector3d pointInCamera() const;

  static constexpr double kMinimumDepth = 1e-6;
  static constexpr double kDegenerateError = 1e6;

 private:
  /// 深度残差硬门，米；<= 0 关闭。
  double mOutlierMeters = 0.3;
  /// 上一次 computeError 是否被硬门摘掉（雅可比因此也必须置零）。
  bool mGated = false;
};

}  // namespace sfc_slam::optimization
