#pragma once

/**
 * @file pose_prior_edge.h
 * @brief 单帧位姿的软先验边：把 VertexSE3Expmap 拴在一个给定位姿上。
 *
 * 为什么不用 g2o 自带的 `g2o::EdgeSE3Prior`：它定义在 **VertexSE3**（Iso­metry3）
 * 上，而本项目的位姿顶点是 sba 的 `VertexSE3Expmap`。两者是不同类，`setVertex`
 * 收的是基类指针，编译期过得去、运行期 `static_cast` 到错误类型直接访问违例
 * （Debug 下表现为 0xC0000005，调用栈是空的）。所以这里自己写一条一元边。
 *
 * 残差：`e = log(Z^-1 · X)`，前三维是平移（米）、后三维是旋转（弧度）。
 *
 * 雅可比用**数值差分**而不是解析式：残差对 6 维拨动的导数取决于顶点
 * `oplusImpl` 是左乘还是右乘（g2o 各版本不一致，sba 的顶点是左乘），
 * 猜错方向的后果是梯度指向错误、LM 第一次迭代就因 chi2 不降而放弃——实测
 * 表现是「加了先验却一点都没拉动」。这里直接调 `vdots`/`oplus` 让顶点自己算，
 * 与主求解器用的约定逐位一致；一元边每轮多 6 次残差求值，代价可以忽略。
 */

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <g2o/core/base_unary_edge.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/se3quat.h>

namespace sfc_slam::optimization {

/// 6 维一元先验边：measurement 是预测位姿，information 是 1/σ² 的对角块。
class PosePriorEdge final : public g2o::BaseUnaryEdge<6, g2o::SE3Quat, g2o::VertexSE3Expmap> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// 覆盖 setMeasurement，同时缓存逆，避免每次 computeError 都求一次逆。
  void setMeasurement(const g2o::SE3Quat& measurement) override {
    _measurement = measurement;
    mInverseMeasurement = measurement.inverse();
  }

  void computeError() override {
    const auto* vertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
    _error = (mInverseMeasurement * vertex->estimate()).toMinimalVector();
  }

  /// 数值雅可比：把 6 个拨动依次交给顶点的 oplus，再差分残差。
  void linearizeOplus() override {
    auto* vertex = static_cast<g2o::VertexSE3Expmap*>(_vertices[0]);
    const g2o::SE3Quat original = vertex->estimate();
    const Eigen::Matrix<double, 6, 1> base = (mInverseMeasurement * original).toMinimalVector();
    constexpr double kStep = 1e-6;
    for (int axis = 0; axis < 6; ++axis) {
      Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
      delta(axis) = kStep;
      vertex->oplus(delta.data());
      const Eigen::Matrix<double, 6, 1> shifted =
          (mInverseMeasurement * vertex->estimate()).toMinimalVector();
      _jacobianOplusXi.col(axis) = (shifted - base) / kStep;
      vertex->setEstimate(original);
    }
  }

  bool read(std::istream&) override { return false; }
  bool write(std::ostream&) const override { return false; }

 private:
  /// measurement 的逆，只在 setMeasurement 时更新。
  g2o::SE3Quat mInverseMeasurement = g2o::SE3Quat();
};

}  // namespace sfc_slam::optimization
