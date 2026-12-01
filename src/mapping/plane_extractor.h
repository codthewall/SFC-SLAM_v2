#pragma once

/**
 * @file plane_extractor.h
 * @brief 从一帧深度图里提取主导平面（桌面/地板/墙），给重力方向估计提供量测。
 *
 * ## 为什么要平面
 * 全局 BA 的重投影残差对「整图相似变换」不敏感，深度残差只约束尺度，于是
 * roll/pitch 的整体倾斜几乎是不可观测的：整张地图可以绕着水平轴慢慢倒下去而
 * 像素残差不变。RGB-D 的深度图里，桌面与地板这些大平面本身就是**绝对竖直参考**
 * ——它们的法向在世界系里必须与重力方向一致。把这条约束加进 BA，倾斜漂移才有
 * 被压住的力。
 *
 * ## 为什么抽主导平面而不是全部平面
 * 一张深度图里能同时看到桌面、地板、显示器背面。这里只取「内点最多、且在相机
 * 下方或前方成片出现」的那一个：单帧只贡献一条法向，多帧投票后重复出现的那个
 * 平面（桌子）自然胜出。多平面配准是另一个量级的工作，本阶段不做。
 *
 * ## 确定性
 * RANSAC 的采样来自固定种子的线性同余发生器，同一张深度图永远给出同一个平面。
 * 这一点是硬要求：本项目的所有对比实验都靠「同一输入两次跑出同一数字」判定改动
 * 是否有效。
 */

#include <cstddef>
#include <optional>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::mapping {

/// 主导平面提取的参数。
struct PlaneExtractorConfig {
  /// 采样步长（像素）：2 表示隔一个像素取一个，越大越快、越容易漏掉小平面。
  int downsampleStep = 4;
  /// 点到平面的距离容差（米）。深度噪声在这个量级，取太紧会把平面切碎。
  double distanceToleranceMeters = 0.04;
  /// RANSAC 迭代次数。
  int ransacIterations = 300;
  /// 有效深度区间（米），与相机配置的 depthMin/depthMax 保持一致。
  double minDepthMeters = 0.2;
  double maxDepthMeters = 8.0;
  /// 内点数下限：低于它认为这一帧没有可用的主导平面。
  std::size_t minInliers = 180;
  /// 内点占有效采样点的比例下限。
  double minInlierRatio = 0.12;

  /// 是否先按「深度连续」切成连通块、再在块内跑 RANSAC。
  ///
  /// 全图 RANSAC 不知道哪里是同一块物理平面：结构光深度图上散点也能凑出内点率 50% 的
  /// 平面，fr2 实测法向逐帧随机（`§14.18.4`）。切块后每个候选都必须来自一块深度连续的
  /// 表面，实测重力先验的可用帧从「107 张关键帧里 5 张」变成每个窗口都能装上。
  ///
  /// 默认**关闭**：开启后 fr2_desk 的 ATE 从 0.077940 变成 0.080026（+2.1 mm），RPE
  /// 也从 0.002585 变成 0.002704（见 §14.19）。按 R-034，序列相关的精度开关默认取不
  /// 回归的一侧，需要它的调用方显式打开。
  bool segmentFirst = false;
  /// 连通判据的绝对容差（米）：相邻采样格深度差超过它就不连。
  double segmentToleranceMeters = 0.03;
  /// 连通判据的相对容差（相对较近一侧的深度）：远处噪声更大，只给绝对容差会切碎。
  double segmentRelativeTolerance = 0.02;
  /// 一个连通块至少要有这么多采样格才作为候选（步长 4 时一帧约 19200 格）。
  std::size_t minComponentCells = 100;
  /// 块内「能被同一个平面解释」的比例下限：低于它说明这块本身不是平面（书架、椅子）。
  double minComponentInlierRatio = 0.55;
  /// 块内 RANSAC 的迭代次数（块小且干净，不需要很多）。
  int componentRansacIterations = 64;
  /// 切块失败（全被门挡掉）时是否回退到整幅图的 RANSAC。
  bool fallbackToGlobal = true;
};

/// 一帧的平面观测。
struct PlaneObservation {
  /// 单位法向，**指向相机**（即 `normal.dot(planeCenter) < 0`）。
  Eigen::Vector3d normalCamera = Eigen::Vector3d::UnitY();
  /// 平面方程 `normal · X = offset` 的常数项（米）。
  double offsetMeters = 0.0;
  /// 内点数与内点比例，用来给这帧的量测定权。
  std::size_t inlierCount = 0;
  double inlierRatio = 0.0;
};

/**
 * @brief 提取一帧深度图里的主导平面。
 * @param depthMeters 深度图（`CV_32F`，单位米，非正值表示无效）。
 * @param camera 相机模型，用来把像素反投影成相机坐标。
 * @param config 提取参数。
 * @return 找到合格平面时返回观测；深度图无效、有效点太少或内点不足时返回 `std::nullopt`。
 */
[[nodiscard]] std::optional<PlaneObservation> extractDominantPlane(
    const cv::Mat& depthMeters, const camera::Camera& camera,
    const PlaneExtractorConfig& config = {});

}  // namespace sfc_slam::mapping
