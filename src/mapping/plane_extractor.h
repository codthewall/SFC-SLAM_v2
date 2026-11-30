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
  double distanceToleranceMeters = 0.03;
  /// RANSAC 迭代次数。
  int ransacIterations = 300;
  /// 有效深度区间（米），与相机配置的 depthMin/depthMax 保持一致。
  double minDepthMeters = 0.2;
  double maxDepthMeters = 8.0;
  /// 内点数下限：低于它认为这一帧没有可用的主导平面。
  std::size_t minInliers = 400;
  /// 内点占有效采样点的比例下限。
  double minInlierRatio = 0.25;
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
