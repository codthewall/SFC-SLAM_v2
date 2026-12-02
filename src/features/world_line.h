#pragma once

/**
 * @file world_line.h
 * @brief 三维线段的表示、抬升与投影：点通道之外的第二条几何约束来源。
 *
 * ## 为什么需要三维线段
 *
 * `LineExtractor` 只产出**图像上**的线段（两个端点像素 + 两条去畸变射线）。
 * 图像线段本身没法进优化：它不知道自己对应空间里哪条直线。要在位姿估计里用它，
 * 必须先把它抬到世界系，成为一条有确定位置的 3D 线段，之后任何位姿下都能
 * 把它投影回图像、与当前帧观察到的线段比对。
 *
 * ## 端点深度的处理原则
 *
 * 抬升必须两个端点都有实测深度，缺一个就整条丢弃。不在线段上**插值**找深度：
 * 线段跨越的往往是深度不连续处（桌沿、门框），插值出来的深度既不属于前景
 * 也不属于背景，用它抬升出的三维线会稳定地落在两者之间——比丢弃更坏。
 * 实测 fr2_desk 上 38% 的线段至少缺一个端点深度（`tools/probe_lines.cpp`）。
 *
 * ## 方向与位姿约定
 *
 * 与全项目一致：`pose` 是 T_world_camera（X_w = T * X_c）。投影时先
 * `X_c = Rᵀ(X_w − t)`，再走 `camera.project`（含畸变）。
 */

#include <Eigen/Core>
#include <cstddef>
#include <optional>
#include <vector>

#include "camera/camera.h"
#include "features/line_extractor.h"
#include "utils/se3.h"

namespace sfc_slam::features {

/**
 * @brief 世界系里的一条三维线段。
 *
 * 只存两个端点，不存方向向量：方向和长度都能从端点算出来，而存冗余字段
 * 会在融合、修正时出现「端点改了方向没改」的不一致。
 */
struct WorldLine {
  /// 起点，世界系，米。
  Eigen::Vector3d startWorld = Eigen::Vector3d::Zero();
  /// 终点，世界系，米。
  Eigen::Vector3d endWorld = Eigen::Vector3d::Zero();
  /**
   * @brief 参考帧两条端点射线张成的解释平面法向，世界系单位向量。
   *
   * 与端点不同，这个法向**完全不含深度**：它只由 b1 × b2 与参考帧旋转决定。
   * 深度通道整体偏 3.8% 时，端点世界坐标在 2 m 处会偏 7.6 cm（投影回像素约
   * 20 px），但法向一位不受影响。因此位姿精化必须用这个法向，而不是端点。
   */
  Eigen::Vector3d normalWorld = Eigen::Vector3d::UnitZ();

  /// 线段在世界系里的长度，米。
  [[nodiscard]] double lengthMeters() const { return (endWorld - startWorld).norm(); }

  /// 线段中点，世界系，米。重投影只依赖方向时用它做参考点。
  [[nodiscard]] Eigen::Vector3d midpoint() const { return 0.5 * (startWorld + endWorld); }
};

/**
 * @brief 世界线段在某位姿下的图像投影。
 *
 * 起点/终点像素都在图内才算有效——只要有一端出界，这条线在该位姿下就
 * 无法与观测比对（观测是从完整可见的线段提取出来的）。
 */
struct ProjectedLine {
  /// 起点像素。
 Eigen::Vector2d startPixel = Eigen::Vector2d::Zero();
  /// 终点像素。
  Eigen::Vector2d endPixel = Eigen::Vector2d::Zero();

  /// 投影后的像素长度。
  [[nodiscard]] double lengthPixels() const { return (endPixel - startPixel).norm(); }

  /// 像素域单位方向向量。
  [[nodiscard]] Eigen::Vector2d direction() const {
    const Eigen::Vector2d delta = endPixel - startPixel;
    const double norm = delta.norm();
    if (!(norm > 0.0)) {
      return Eigen::Vector2d(1.0, 0.0);
    }
    return delta / norm;
  }
};

/**
 * @brief 把一帧的图像线段抬到世界系。
 *
 * @param segments 该帧的图像线段（`LineExtractor` 的输出）。
 * @param depthMeters 该帧的米制深度图，CV_32FC1，0 或非有限值表示深度洞。
 * @param camera 该帧的相机模型，用于端点反投影（内部做去畸变牛顿迭代）。
 * @param pose 该帧的 T_world_camera 位姿。
 * @return 抬升成功的世界线段；顺序与输入中被保留下来的线段一致。
 *
 * 端点深度在提取阶段已经算过射线，这里只需要取深度值并沿射线走。
 */
[[nodiscard]] std::vector<WorldLine> liftLinesToWorld(
    const std::vector<LineSegment>& segments, const cv::Mat& depthMeters,
    const camera::Camera& camera, const utils::Mat4& pose);

/**
 * @brief 把一条世界线段投影到给定位姿的图像上。
 *
 * @param camera 相机模型。
 * @param pose T_world_camera 位姿。
 * @param line 世界线段。
 * @return 两端都在图内、且深度为正时返回投影；否则 nullopt。
 *
 * 出界返回 nullopt 而不是钳制到边界：钳制会让一条本该被丢弃的线以错误的
 * 端点参与匹配，而匹配是按端点距离判的，错误端点会系统性地拉低匹配率。
 */
[[nodiscard]] std::optional<ProjectedLine> projectWorldLine(const camera::Camera& camera,
                                                            const utils::Mat4& pose,
                                                            const WorldLine& line);

/**
 * @brief 取深度图上某像素的米制深度。
 *
 * @param depthMeters CV_32FC1 深度图。
 * @param pixel 像素坐标（四舍五入到最近整数格，不插值）。
 * @return 有效深度（有限且 > 0）时返回值，否则 nullopt。
 *
 * 取样语义只有一份实现（`features::sampleDepthMeters`），这里保留窄接口是为了
 * 让线通道的调用点不必关心取样参数。不插值的理由：深度图在物体边界上是跳变的，
 * 插值出的中间值两边都不属于。
 */
[[nodiscard]] std::optional<double> depthAtPixel(const cv::Mat& depthMeters,
                                                 const Eigen::Vector2d& pixel);

}  // namespace sfc_slam::features
