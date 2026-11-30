#pragma once

/**
 * @file gravity_edge.h
 * @brief 把「这一帧测到的平面法向应与世界重力方向一致」写成 g2o 一元边。
 *
 * ## 残差怎么取
 * 量测是**相机坐标系**下的平面法向 `n_c`（由 `mapping::extractDominantPlane` 给出，
 * 指向相机）。顶点是 `VertexSE3Expmap`，估出 `R` 之后把法向转到世界系：
 * `n_w = R · n_c`。约束要求 `n_w ≈ g`（世界系重力方向）。
 *
 * 直接用 `n_w - g` 是 3 维，但其中一个方向是冗余的（两个单位向量之差里，沿 `g`
 * 的分量恒等于 `n_w·g - 1`，而 `‖n_w‖ = 1` 已经把这一维吃掉了）。所以残差取
 * 垂直于 `g` 的两个切向分量，是干净的 2 自由度：一条边不会被「长度必须为 1」
 * 这个恒等式污染成病态。
 *
 * ## 为什么雅可比用数值差分
 * 「g2o 顶点更新是左乘还是右乘」在不同版本、不同顶点类型之间并不统一：本项目的
 * 顶点来自 sba 的 `VertexSE3Expmap`，更新约定与 g2o 自带的 `VertexSE3` 不同。
 * 解析雅可比一旦把左右乘搞反，梯度方向就反了，LM 第一次迭代 chi2 不降就放弃，
 * 现象是「加了约束却一点没拉动」（`PosePriorEdge` 就是这么踩过一次，见
 * `src/optimization/pose_prior_edge.h` 的注释）。2×6 的差分只多花 12 次残差计算，
 * 换来的是不依赖任何版本约定。
 */

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <g2o/core/base_unary_edge.h>
#include <g2o/types/sba/vertex_se3_expmap.h>

namespace sfc_slam::optimization {

/// 重力先验一元边：量测是相机系法向，约束是世界系下的方向。
class GravityDirectionEdge final : public g2o::BaseUnaryEdge<2, Eigen::Vector3d,
                                                             g2o::VertexSE3Expmap> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// 设置世界系重力方向（单位向量，内部会归一化）与该量测的 σ（度）。
  void setGravityDirection(const Eigen::Vector3d& worldDirection, double sigmaDegrees) {
    const double norm = worldDirection.norm();
    if (norm > 1e-12) {
      mWorldDirection = worldDirection / norm;
    } else {
      mWorldDirection = Eigen::Vector3d::UnitY();
    }
    mSigmaRadians = sigmaDegrees > 0.0 ? sigmaDegrees * 3.14159265358979323846 / 180.0 : 1e-3;
    // 与 g 正交的一组基：用来把三维差投影成两个切向残差。
    Eigen::Vector3d helper = Eigen::Vector3d::UnitZ();
    if (std::abs(mWorldDirection.z()) >= 0.9) {
      helper = Eigen::Vector3d::UnitX();
    }
    mTangentBasis.col(0) = mWorldDirection.cross(helper).normalized();
    mTangentBasis.col(1) = mWorldDirection.cross(mTangentBasis.col(0)).normalized();
  }

  void computeError() override {
    const auto* vertex = static_cast<const g2o::VertexSE3Expmap*>(_vertices[0]);
    const Eigen::Matrix3d rotation = vertex->estimate().rotation().toRotationMatrix();
    const Eigen::Vector3d rotated = rotation * _measurement;
    const Eigen::Vector3d difference = rotated - mWorldDirection;
    _error = (mTangentBasis.transpose() * difference) / mSigmaRadians;
  }

  void linearizeOplus() override {
    auto* vertex = static_cast<g2o::VertexSE3Expmap*>(_vertices[0]);
    const g2o::SE3Quat original = vertex->estimate();
    constexpr double kStep = 1e-6;
    for (int axis = 0; axis < 6; ++axis) {
      Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
      delta(axis) = kStep;
      vertex->setEstimate(g2o::SE3Quat::exp(delta) * original);
      computeError();
      const Eigen::Vector2d forward = _error;
      delta(axis) = -kStep;
      vertex->setEstimate(g2o::SE3Quat::exp(delta) * original);
      computeError();
      const Eigen::Vector2d backward = _error;
      _jacobianOplusXi.col(axis) = (forward - backward) / (2.0 * kStep);
    }
    vertex->setEstimate(original);
    computeError();
  }

  [[nodiscard]] bool read(std::istream& /*is*/) override { return false; }
  [[nodiscard]] bool write(std::ostream& /*os*/) const override { return false; }

 private:
  Eigen::Vector3d mWorldDirection = Eigen::Vector3d::UnitY();
  double mSigmaRadians = 0.035;  ///< 2° 的弧度值
  Eigen::Matrix<double, 3, 2> mTangentBasis = Eigen::Matrix<double, 3, 2>::Zero();
};

}  // namespace sfc_slam::optimization
