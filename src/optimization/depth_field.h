#pragma once

/**
 * @file depth_field.h
 * @brief 深度形变场的低阶多项式模型 + g2o 顶点 + 三元深度边（P3' 阶段 1）。
 *
 * ## 为什么需要它
 * 2026-12-03 的 P2 实测证明：**离线**多视比方程无法辨识形变场——把深度图乘上
 * 已知场（甚至平方）之后，方程输出一位不动。代数的原因是 `z_pred` 由
 * `s_j · d_j · ray` 投出，代回方程后场在两边精确抵消。
 *
 * 唯一能让场可辨识的地方是**优化器内部**：那里地图点位置是公共未知量，深度残差
 * `z_pred(X, T) - s(u,v)·d_meas` 对 `s` 的导数不为零，且同一个格被成百上千条
 * 观测共享，样本量足够。
 *
 * ## 模型
 * `d_true(u,v) = d_meas · s(u,v)`，
 * `s = c0 + c1·x + c2·y + c3·x·y + c4·x² + c5·y²`，
 * `x = (u - W/2)/(W/2)`、`y = (v - H/2)/(H/2)`，取值在 [-1, 1]。
 *
 * 用 6 项低阶多项式而不是 8x6 网格，是阶段 1 的判决性取舍：
 * - 参数少（6 个）、装配简单、不会因为某些格无观测而秩亏；
 * - P2 的测量显示低阶面已经能解释 98.4–99.9% 的格间变化；
 * - 阶段 1 只回答「场在优化器里能不能被解出有意义的结构」，不是最终交付形态。
 * 若阶段 1 通过，再换成 8x6 双线性网格（届时同一套顶点/边结构只需换基函数）。
 *
 * ## 与 depthScaleCorrection 的关系
 * 常数列 `c0` 与 `Camera.depthScaleCorrection` 语义重叠（都是整体尺度）。阶段 1
 * 不做 gauge 固定：让优化器自己分配，看总尺度会不会从 1.0 跑掉，本身就是诊断信息。
 */

#include <Eigen/Core>

#include <g2o/core/base_multi_edge.h>
#include <g2o/core/base_vertex.h>
#include <g2o/types/sba/vertex_se3_expmap.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>

namespace sfc_slam::optimization {

/// 多项式基函数个数（`c0..c5`）。
// 常数项固定为 1、不进优化：均匀尺度与「整图沿相机 z 的整体平移」可互相抵消（重投影看不见该
// 方向，深度边是唯一约束），若让常数项自由，优化器会用「s -> 0 + 地图整体漂移」把深度项吃掉
// （fr2_desk 实测 ATE 1.759 m、关键帧位移 2.3 m）。因此只估 5 个形状系数，均匀部分留给
// Camera.depthScaleCorrection（R-038）。
constexpr int kDepthFieldCoefficientCount = 5;

/// 系数向量类型。
using DepthFieldCoefficients = Eigen::Matrix<double, kDepthFieldCoefficientCount, 1>;

/**
 * @brief 深度形变场的多项式工具函数。
 */
struct DepthFieldModel {
  /**
   * @brief 归一化像素坐标：`x = (u - W/2)/(W/2)`，`y = (v - H/2)/(H/2)`。
   *
   * @param pixel 像素坐标（列, 行）。
   * @param width 图像宽度（像素），必须 > 0。
   * @param height 图像高度（像素），必须 > 0。
   * @return 归一化坐标，量纲为 1，图像中心为原点、边缘为 ±1。
   */
  [[nodiscard]] static Eigen::Vector2d normalizePixel(const Eigen::Vector2d& pixel, double width,
                                                      double height);

  /**
   * @brief 在归一化坐标处的基函数取值 `[x, y, x·y, x², y²]`（常数项恒为 1，不在向量里）。
   */
  [[nodiscard]] static DepthFieldCoefficients basis(double x, double y);

  /**
   * @brief 给定系数在归一化坐标处的尺度 `s = 1 + c·basis(x, y)`。
   */
  [[nodiscard]] static double scaleAt(const DepthFieldCoefficients& coefficients, double x,
                                      double y);

  /**
   * @brief 恒等场（`s ≡ 1`）的系数（全零）。
   */
  [[nodiscard]] static DepthFieldCoefficients identityCoefficients();

  /**
   * @brief 在整幅图像上取样得到的 `s` 极差（`max - min`），用于判定场是否仍是恒等。
   *
   * @param coefficients 系数。
   * @param samplesPerAxis 每个方向的取样点数（>= 2）。
   */
  [[nodiscard]] static double rangeOverImage(const DepthFieldCoefficients& coefficients,
                                             int samplesPerAxis);
};

/**
 * @brief 形变场系数顶点：6 维，加法更新（`c ← c + Δc`）。
 */
class DepthFieldVertex : public g2o::BaseVertex<kDepthFieldCoefficientCount, DepthFieldCoefficients> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  /// 初值重置为零向量；装配时显式 `setEstimate(identityCoefficients())`。
  void setToOriginImpl() override;

  /// 加法更新：系数本身就是欧氏量，不需要流形上的复合。
  void oplusImpl(const double* update) override;

  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;
};

/**
 * @brief 「地图点 + 位姿 + 形变场」的三元深度边。
 *
 * 误差（米）：`e = (R·X_world + t).z - s(u,v)·d_meas`
 *
 * 顶点顺序：0 = 地图点（`g2o::VertexPointXYZ`）、1 = 位姿（`g2o::VertexSE3Expmap`）、
 * 2 = 形变场（`DepthFieldVertex`）。
 *
 * 雅可比（相对 `DepthXyzEdge` 多出第三块）：
 * - 对点：`R` 的第三行（深度只对相机系 z 向位移敏感）；
 * - 对位姿：`[y_c, -x_c, 0, 0, 0, 1]`（与 `DepthXyzEdge` 同式）；
 * - 对场：`-d_meas · [1, x, y, xy, x², y²]`（线性，与当前估计无关）。
 */
class DepthFieldXyzEdge : public g2o::BaseMultiEdge<1, double> {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

  /// 构造：固定 3 个顶点。
  DepthFieldXyzEdge();

  /// 设该观测的归一化像素坐标（`DepthFieldModel::normalizePixel` 的结果）。
  void setNormalizedPixel(const Eigen::Vector2d& normalizedPixel) {
    mNormalizedPixel = normalizedPixel;
  }

  /// 深度残差硬门（米）；<= 0 关闭。
  void setOutlierThreshold(double meters) { mOutlierMeters = meters; }

  void computeError() override;
  void linearizeOplus() override;

  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;

  /// 相机系下的点（z <= 0 表示在相机后方）。
  [[nodiscard]] Eigen::Vector3d pointInCamera() const;

  static constexpr double kMinimumDepth = 1e-6;
  static constexpr double kDegenerateError = 1e6;

 private:
  /// 归一化像素坐标，量纲 1。
  Eigen::Vector2d mNormalizedPixel = Eigen::Vector2d::Zero();
  /// 深度残差硬门，米；<= 0 关闭。
  double mOutlierMeters = 0.0;
};

}  // namespace sfc_slam::optimization
