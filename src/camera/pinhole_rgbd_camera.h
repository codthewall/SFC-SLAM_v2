#pragma once

/**
 * @file pinhole_rgbd_camera.h
 * @brief RGB-D 针孔相机：径向 + 切向畸变，对外提供去畸变的几何换算。
 *
 * 这是首版唯一实现的相机模型（ADR-0006）。深度图与彩色图已对齐，
 * 因此同一个像素的彩色值与深度值对应同一个 3D 点。
 */

#include <Eigen/Core>
#include <optional>

#include "camera/camera.h"

namespace sfc_slam::camera {

/**
 * @brief 针孔 + Brown-Conrady 畸变模型（k1 k2 p1 p2 k3）。
 *
 * 畸变模型与 TUM RGB-D 数据集一致：
 *   x_d = x (1 + k1 r² + k2 r⁴ + k3 r⁶) + 2 p1 x y + p2 (r² + 2 x²)
 *   y_d = y (1 + k1 r² + k2 r⁴ + k3 r⁶) + p1 (r² + 2 y²) + 2 p2 x y
 * 其中 x, y 是归一化平面坐标，r² = x² + y²。
 *
 * 重要：当 k2 为负且幅值较大时（TUM freiburg1 的 k2 = -0.9531 就是如此），
 * 径向映射 r_d = r·(1 + k1 r² + k2 r⁴ + k3 r⁶) 在 r 增大到某点后不再单调，
 * 其最大值对应的 r_d 就是该镜头的去畸变有效域上界。超出上界的像素没有唯一的
 * 无畸变坐标，本实现返回 std::nullopt，而不是给出 NaN 或迭代失败的残值。
 * 这不是精度问题，是模型的真实定义域边界；调用方（帧处理）应丢弃这类角点。
 */
class PinholeRgbdCamera final : public Camera {
 public:
  /**
   * @brief 用内参构造。
   * @param intrinsics 内参与畸变系数；fx/fy 必须为正、宽高必须为正。
   * @throws std::invalid_argument 参数非法时抛出，附带具体原因。
   */
  explicit PinholeRgbdCamera(CameraIntrinsics intrinsics);

  [[nodiscard]] const CameraIntrinsics& intrinsics() const override;

  [[nodiscard]] std::optional<Pixel> project(const Point3& pointCamera) const override;

  /**
   * @brief 像素 → 去畸变归一化射线。
   * @note 像素越界、或落在畸变模型有效域之外（无唯一解）时返回 std::nullopt。
   */
  [[nodiscard]] std::optional<Point3> unproject(const Pixel& pixel) const override;

  /**
   * @brief 去畸变迭代的最大次数。
   *
   * 用牛顿法，正常镜头 2~4 次即收敛到 1e-12；给到 20 次是为了让
   * 「不收敛 → 判为有效域外」有一条确定的退出路径，而不是靠碰运气。
   */
  static constexpr int kUndistortIterations = 20;

  /**
   * @brief 去畸变收敛判据：|distort(x) - x_d| 的无穷范数上限（归一化坐标）。
   */
  static constexpr double kUndistortTolerance = 1e-12;

 private:
  /// 把归一化坐标按畸变模型扭曲。
  [[nodiscard]] Pixel distortNormalized(const Pixel& normalized) const;

  /// 把畸变后的归一化坐标用牛顿法还原；无唯一解时返回 std::nullopt。
  [[nodiscard]] std::optional<Pixel> undistortNormalized(const Pixel& distorted) const;

  /// 畸变函数的解析雅可比，供牛顿法使用。
  [[nodiscard]] Eigen::Matrix2d distortJacobian(const Pixel& normalized) const;

  CameraIntrinsics mIntrinsics;
};

}  // namespace sfc_slam::camera
