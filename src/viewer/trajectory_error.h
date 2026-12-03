#pragma once

/**
 * @file trajectory_error.h
 * @brief 用数据集的 groundtruth 算「当前偏离多远、最远偏到多少」。
 *
 * ## 为什么要做对齐，不能直接把两个位姿相减
 * SLAM 的轨迹在**自己的世界系**里：第一帧相机在原点。TUM 的 groundtruth 在
 * 动捕世界系里，原点在房间某处。两者差一个刚体变换，直接相减得到的是「房间多大」，
 * 不是误差。
 *
 * ## 为什么不是「首帧单点对齐」（这条是踩过的坑）
 * 早期实现用第一对关联帧求一次固定变换 `T_align = GT₀ · est₀⁻¹` 之后不再调整。
 * 那是**用一个点估一个刚体变换**：那个点自己的位置残差恒为 0，但姿态误差原封不动
 * 留在 T_align 里，之后整条真值折线都绕首帧被转了一个角度。fr1_desk2 实测
 * （624 对关联帧）：
 *
 * | 对齐方式 | RMS | 峰值 |
 * | --- | --- | --- |
 * | 首帧单点固定（旧） | 99.41 mm | 165.12 mm @第 258 帧 |
 * | 累积最小二乘（现在） | 60.92 mm | 114.81 mm @第 98 帧 |
 *
 * 首帧对齐把误差整体放大了 **1.6 倍**，峰值位置也从第 98 帧挪到第 258 帧——
 * 那条被转开的真值折线在中段看起来就像「估计轨迹走反了方向」。这正是可视化里
 * 那段「方向和实际相反」的来源，不是轨迹本身反了。
 *
 * ## 做法：累积最小二乘刚体对齐（Kabsch/Umeyama，rotation-only）
 * 每帧把关联点对累加进三个量：`Σp`、`Σq`、`Σpqᵀ`。解 `T_align` 时用
 * `H = Σpqᵀ − (Σp)(Σq)ᵀ/n` 做 Kabsch，整步 O(1)，不需要重扫历史点。
 *
 * - **不放尺度**：SLAM 的米制可信，放尺度会把漂移算进「对齐」里、数字虚高。
 * - **共线保护**：第二奇异值 / 第一奇异值低于 `kDegenerateRatio` 时旋转不可辨识，
 *   此时保留上一次的解。轨迹近似一条直线时解出来的转角是任意的，用它会直接把
 *   整条真值折线转飞。
 * - 前 `kMinAlignmentSamples` 帧仍用首帧对齐，只为让灰线能先画出来。
 *
 * ## 关联方式
 * 按时间戳最近邻配，容差 `kAssociationWindowSeconds`（TUM 的惯例 0.02 s）。
 * 配不上的帧不参与统计——不要拿「最近的一帧」硬凑，那样误差曲线会出现假尖峰。
 *
 * 只在 UI 线程调用（读快照、算误差、喂画布）。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include <QString>

#include <Eigen/Core>

#include "io/trajectory_writer.h"
#include "system/system_observation.h"
#include "utils/se3.h"

namespace sfc_slam::viewer {

class TrajectoryErrorMeter final {
 public:
  /// 从数据集目录找 `groundtruth.txt` 并读入。没有该文件时返回 false（不是错误，
  /// 有些数据集本来就不带真值）。
  bool load(const QString& datasetPath);
  void reset();

  /// 吃一帧观测：把这一对关联点累加进最小二乘、重解对齐，然后更新当前/最大误差。
  void observe(const system::FrameObservation& observation);

  [[nodiscard]] bool hasGroundTruth() const { return !mSamples.empty(); }
  [[nodiscard]] bool hasError() const { return mHasError; }
  [[nodiscard]] double currentErrorMeters() const { return mCurrentError; }
  [[nodiscard]] double maxErrorMeters() const { return mMaxError; }
  /// 已对齐过的真值轨迹（世界坐标），用于画灰色参考线；未对齐时为空。
  [[nodiscard]] const std::vector<Eigen::Vector3f>& groundTruthPoints() const {
    return mGroundTruthPoints;
  }
  /// 真值折线的版本号（新增点或重解对齐都会涨），画布据此决定要不要重建折线。
  [[nodiscard]] std::size_t groundTruthRevision() const { return mGroundTruthRevision; }

 private:
  /// 时间戳最近邻查找，返回下标；超出容差返回空。
  [[nodiscard]] std::optional<std::size_t> nearestSample(double timestamp) const;

  /// 用累积的交叉协方差重解 `mAlignment`；点不够或退化时保持原值并返回 false。
  bool realign();

  /// 用当前 `mAlignment` 把已走过的真值折线整个重画一遍（对齐变了，旧点全作废）。
  void redrawGroundTruth();

  std::vector<io::TrajectorySample> mSamples;
  std::vector<Eigen::Vector3f> mGroundTruthPoints;
  std::size_t mGroundTruthRevision = 0;

  /// 最小二乘对齐的累积量：`mCrossCovariance = Σ p·qᵀ`（未中心化）。
  /// 中心化协方差由 `H − (Σp)(Σq)ᵀ/n` 现算，因此每帧只累加、不重扫历史。
  Eigen::Matrix3d mCrossCovariance = Eigen::Matrix3d::Zero();
  Eigen::Vector3d mEstimatedSum = Eigen::Vector3d::Zero();
  Eigen::Vector3d mTruthSum = Eigen::Vector3d::Zero();
  std::size_t mAlignmentSamples = 0;

  bool mAligned = false;
  utils::Mat4 mAlignment = utils::identityTransform();
  bool mHasError = false;
  double mCurrentError = 0.0;
  double mMaxError = 0.0;
  /// 真值点只画到「已经走过的时刻」，整条线全画出来会剧透后面要走的路。
  std::size_t mDrawnSamples = 0;
};

}  // namespace sfc_slam::viewer
