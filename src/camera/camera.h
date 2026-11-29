#pragma once

/**
 * @file camera.h
 * @brief 相机模型抽象接口。
 *
 * 所有相机（针孔+畸变、未来可能的鱼眼/双目的单目通道）都实现本接口。
 * 上层 Tracking / LocalMapping 只依赖这个抽象，不依赖具体模型，
 * 满足 ADR-0002「模块可替换」。
 *
 * 坐标与单位约定（全项目统一）：
 * - 像素坐标：图像左上角为原点，x 向右、y 向下，单位像素。
 * - 相机坐标：x 向右、y 向下、z 向前（光轴），单位米。
 * - 世界坐标：右手系，单位米。
 * - 深度：米制真实距离（不是原始深度图整数）。
 */

#include <Eigen/Core>
#include <optional>

#include "utils/se3.h"

namespace sfc_slam::camera {

/// 2D 像素坐标。
using Pixel = Eigen::Vector2d;

/// 3D 点（相机坐标或世界坐标，由调用方语境决定）。
using Point3 = Eigen::Vector3d;

/**
 * @brief 相机内参与畸变参数的纯数据载体。
 *
 * 用结构体而不是长参数列表，便于配置读取与单元测试构造。
 */
struct CameraIntrinsics {
  /// 焦距（像素），x 方向。
  double fx = 0.0;
  /// 焦距（像素），y 方向。
  double fy = 0.0;
  /// 主点 x（像素）。
  double cx = 0.0;
  /// 主点 y（像素）。
  double cy = 0.0;
  /// 径向畸变 k1。
  double k1 = 0.0;
  /// 径向畸变 k2。
  double k2 = 0.0;
  /// 切向畸变 p1。
  double p1 = 0.0;
  /// 切向畸变 p2。
  double p2 = 0.0;
  /// 径向畸变 k3。
  double k3 = 0.0;
  /// 图像宽度（像素）。
  int width = 0;
  /// 图像高度（像素）。
  int height = 0;
};

/**
 * @brief 相机模型抽象基类。
 *
 * 不持有图像，只做几何换算；线程安全性：所有方法为 const 且无共享可变状态，
 * 可被多线程并发调用。
 */
class Camera {
 public:
  virtual ~Camera() = default;

  /**
   * @brief 相机内参。
   */
  [[nodiscard]] virtual const CameraIntrinsics& intrinsics() const = 0;

  /**
   * @brief 把相机坐标系的 3D 点投影到像素平面（含畸变）。
   * @param pointCamera 相机坐标系下的 3D 点，单位米。
   * @return 投影像素坐标；点在相机后方（z <= 0）时返回 std::nullopt。
   */
  [[nodiscard]] virtual std::optional<Pixel> project(const Point3& pointCamera) const = 0;

  /**
   * @brief 把像素坐标反投影成归一化平面上的射线（去畸变），深度归一化为 1。
   * @param pixel 像素坐标。
   * @return 相机坐标系下的方向向量，z 分量为 1；像素越界时返回 std::nullopt。
   */
  [[nodiscard]] virtual std::optional<Point3> unproject(const Pixel& pixel) const = 0;

  /**
   * @brief 判断像素是否落在图像范围内。
   * @param pixel 像素坐标。
   * @return 在范围内返回 true。
   */
  [[nodiscard]] bool isInsideImage(const Pixel& pixel) const;

  /**
   * @brief 把原始深度图整数换算成米制深度。
   * @param rawDepth 深度图原始像素值。
   * @param depthScale 原始值 → 米的换算系数（TUM 为 5000）。
   * @return 无效深度（原始值为 0）时返回 std::nullopt。
   */
  [[nodiscard]] static std::optional<double> rawDepthToMeters(int rawDepth, double depthScale);
};

}  // namespace sfc_slam::camera
