#pragma once

/**
 * @file depth_scale.h
 * @brief 用真值位姿检验「深度数据与真值是不是同一尺度」。
 *
 * ## 为什么需要这个量
 * 一条序列的 SE(3) 口径 ATE 里有相当一部分来自**整体尺度偏差**：Umeyama 对齐不含
 * 尺度（见 R-035），于是 `估计轨迹 = k · 真值轨迹` 这件事会整块落进 ATE。但 `k` 的
 * 来源有两种完全不同的可能：
 *  - 估计器把尺度算错了（深度权重、初值、外点门都在参与估计）——改代码能修；
 *  - 深度数据本身与真值差 k（传感器标定、量化、视差模型）——改代码只会拟合口径。
 * 「逐帧步长比」「路径总长比」区分不了这两者：逐帧抖动会把路径拉长，伪装成尺度
 * （R-036 记的就是这个坑）。
 *
 * ## 判据
 * 世界系里一块静止平面 `n · X = e`（`n` 单位），相机 i 的相机中心（世界系）为 `t_i`，
 * 相机到平面的有符号距离 `o_i = e - n · t_i`。深度被整体缩放 k 后
 *   `o_i^meas = k · e - k · (n · t_i)`
 * 记 `s_i = n · t_i`，这就是一条 `o^meas = c - k·s`（`c = k·e`）的直线：**斜率取负即 k**。
 *
 * ## 为什么法向必须来自量测而不是拟合
 * `(c, k·n)` 四个参数对 `t_i` 是线性的，看似可以直接最小二乘解出来。但手持桌面序列的
 * 相机中心几乎在**一个平面上运动**，此时 `(1, t_x, t_y, t_z)` 四个回归量线性相关，
 * 正规方程奇异（实测合成数据 600 次四元组抽样全部退化、内点数为 0）。所以这里用逐帧
 * **量测法向**（把 `n_cam` 旋转到世界系）定方向、再由位移定尺度：方向与尺度不互相纠缠。
 *
 * ## 用法与判读
 * 调用方（离线工具）负责读帧、提平面、配真值，把每帧的「相机系平面距离 + 世界系量测
 * 法向 + 真值相机中心」交进来。`k ≈ 1.0` 表示深度与真值同尺度（误差在估计器侧）；
 * `k ≈ 1.04` 表示深度比真值大 4%（误差在数据侧）。可信度看 `explainedR2` 与
 * `scaleError`。
 */

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace sfc_slam::mapping {

/// 一帧的深度平面量测 + 同帧真值（相机中心）。
struct DepthScaleSample {
  /// 帧时间戳（秒），只用于日志与排序，不参与估计。
  double timestamp = 0.0;
  /// 相机系测得的平面距离：`n_cam · X_cam = offsetMeters`（米）。
  double offsetMeters = 0.0;
  /// 世界系量测法向 `R · n_cam`（不必是单位向量，内部会归一化）。
  Eigen::Vector3d normalWorld = Eigen::Vector3d::UnitZ();
  /// 同帧真值相机中心（世界系，米）。
  Eigen::Vector3d centerWorld = Eigen::Vector3d::Zero();
};

/// 估计参数。
struct DepthScaleConfig {
  /// 判为「同一块平面」的残差带宽（米）。深度噪声 2 m 处约 1 cm，取 2 cm。
  double planeToleranceMeters = 0.02;
  /// 一块平面至少要有这么多内点，否则斜率是噪声。
  std::size_t minInliers = 20;
  /// 内点相机中心在族法向上的最小跨度（米）。斜率误差与 `rms / span` 成正比：跨度
  /// 0.02 m 时 1 mm 的平面噪声就是 5% 的尺度误差（fr2 实测同一族在 0.02 m 与 0.33 m
  /// 跨度下分别给出 0.89 与 0.34），所以跨度不足的族不进结果。
  double minSpanMeters = 1.0;
  double normalCosLimit = 0.98;
  /// 最多抽取几块平面（场景里通常只有地板/墙两三块）。
  std::size_t maxPlanes = 3;
};

/// 一块主导平面的估计结果。
struct DepthScaleFit {
  /// 族平均后的世界系平面法向（单位向量，方向取自 `o = e - n·t` 的定义）。
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  /// 深度相对真值的尺度 k：`k > 1` 表示深度比真值大（fr2 的 4.4% 偏大 → 1.044）。
  double scale = 1.0;
  /// k 的标准差估计（`rms / sqrt(Σ(s-s̄)²)`）。
  double scaleError = 0.0;
  /// 内点残差 RMS（米）。超过 1 cm 说明这一块混进了别的平面。
  double rmsMeters = 0.0;
  /// 内点的解释度（1 - SSres/SStot）。**这是判据可信度**：低于 0.9 不要采信 k。
  double explainedR2 = 0.0;
  /// 内点相机中心在法向上的跨度（米），衡量这块平面有没有被走遍。
  double spanMeters = 0.0;
  /// 参与估计的观测条数与最终内点数。
  std::size_t samples = 0;
  std::size_t used = 0;
};

/**
 * @brief 逐块抽取场景里的主导平面，并对每块估计深度相对真值的尺度 k。
 *
 * 先按世界系法向把样本聚成族（同一块物理平面的法向恒定），族内把「去均值的位移投影」
 * 与「去均值的量测距离」做两参数最小二乘，得到对所有平面共享的斜率，取负即 k；再按族
 * 算平面常数、用中位数 ± `planeToleranceMeters` 剔除平行但相距较远的另一层平面。
 *
 * @param samples 平面量测（每帧一条，可乱序）。
 * @param config 估计参数。
 * @return 每块平面一条结果，按 `spanMeters × used` 降序；样本不足时返回空。
 */
[[nodiscard]] std::vector<DepthScaleFit> estimateDepthScale(
    const std::vector<DepthScaleSample>& samples, const DepthScaleConfig& config = {});

}  // namespace sfc_slam::mapping
