#pragma once

/**
 * @file line_extractor.h
 * @brief 线段特征提取（LSD），与角点特征并列的一条独立观测通道。
 *
 * ## 为什么要有这一层
 *
 * 现有前端全部建立在「点」上：角点被匹配、被三角化、被重投影。点法在
 * 无纹理表面（白墙、桌面、门板）上提不出东西，而 fr2_desk 恰恰是「桌面 + 墙面」
 * 主导的场景——T1 分桶实测 `obs=1` 的点占观测能量 45.8%，根因就是这些弱纹理
 * 区域只能靠深度反投影硬建点、没有匹配支撑。
 *
 * 线段提供的是**形状约束**：一条直线在图像上给出的是「点到线的距离」这一维
 * 残差，它不依赖沿线段方向的纹理。把线段的端点沿深度方向反投影后，一条 3D 线
 * 段能同时约束两个端点的横向位置，而点的重投影只约束单点。
 *
 * ## 为什么用 LSD 而不是 EDLines
 *
 * OpenCV 核心 `imgproc` 自带 `cv::LineSegmentDetector`（LSD），不需要 contrib、
 * 不引入新依赖；EDLines 需要自己实现或引第三方库，会破坏「零新依赖」这条约束。
 * LSD 的代价是慢（640×480 上约 10–20 ms），所以整条通道**默认关闭**，
 * 通过配置显式打开（R-034）。
 *
 * ## 与角点通道的关系
 *
 * 完全并列、互不替换：`LineExtractor` 不修改 `Features`，只是额外产出一组
 * `LineSegment`。这样关掉它时前端行为与现在逐位相同。
 */

#include <Eigen/Core>
#include <cstddef>
#include <opencv2/core.hpp>
#include <vector>

#include "camera/camera.h"
#include "features/feature_extractor.h"

namespace sfc_slam::features {

/**
 * @brief 一条图像上的线段，带两端点的去畸变射线。
 *
 * 端点像素与射线都在提取阶段算好：后续无论做端点重投影还是做「点到直线」残差，
 * 都不必再对每个端点重复一次牛顿迭代去畸变。
 */
struct LineSegment {
  /// 起点像素坐标（左上角为原点）。
  Pixel startPixel = Pixel::Zero();
  /// 终点像素坐标。
  Pixel endPixel = Pixel::Zero();
  /// 起点对应的去畸变归一化射线，z 分量为 1。
  Eigen::Vector3d startBearing = Eigen::Vector3d(0.0, 0.0, 1.0);
  /// 终点对应的去畸变归一化射线。
  Eigen::Vector3d endBearing = Eigen::Vector3d(0.0, 0.0, 1.0);
  /// 线段长度（像素），提取阶段顺带算好，用于后续按长度筛选。
  double lengthPixels = 0.0;

  /// 中点像素坐标。
  [[nodiscard]] Pixel midpoint() const { return 0.5 * (startPixel + endPixel); }

  /// 单位方向向量（像素域），由起点指向终点。
  [[nodiscard]] Pixel direction() const;
};

/**
 * @brief 线段提取的可配置参数，字段名与 config 的 LineExtractor 段对应。
 */
struct LineExtractorConfig {
  /// 是否启用线段通道。默认关闭（R-034：新通道必须显式打开才参与）。
  bool enabled = false;
  /// 最短线段长度（像素）。短于它的线段方向估计噪声太大，端点也容易落在同一格点上。
  double minLengthPixels = 30.0;
  /// 每帧最多保留的线段数（按长度降序截断）。LSD 在纹理复杂处能出上百条，
  /// 不做上限会让 BA 的边数失去控制。
  std::size_t maxSegments = 80;
  /// LSD 的尺度（0 = 自动）。0 时 OpenCV 用 0.8。
  double lsdScale = 0.8;
  /// LSD 的 sigma_scale（高斯滤波尺度相对值）。0.6 是 OpenCV 默认。
  double lsdSigmaScale = 0.6;
  /// LSD 的角度容差（度）。22.5 是 OpenCV 默认。
  double lsdAngleToleranceDeg = 22.5;
  /// LSD 的量化误差（像素）。2.0 是 OpenCV 默认。
  double lsdQuantError = 2.0;
  /// 端点距图像边界的最小距离（像素）：贴边的线段端点无法可靠去畸变。
  int edgeMarginPixels = 2;
};

/**
 * @brief 一帧的线段提取结果。
 */
struct LineFeatures {
  /// 所有线段。
  std::vector<LineSegment> segments;

  /// 线段数量。
  [[nodiscard]] std::size_t size() const { return segments.size(); }

  /// 是否为空。
  [[nodiscard]] bool empty() const { return segments.empty(); }
};

/**
 * @brief 线段提取器。
 *
 * 线程安全性：内部复用的 `cv::LineSegmentDetector` 带可变状态，
 * 因此**只保证单线程调用安全**，与 OrbExtractor 的约定一致。
 */
class LineExtractor {
 public:
  /**
   * @brief 构造。
   * @param camera 相机模型，生命周期必须覆盖本对象；不持有所有权。
   * @param config 提取参数。
   * @throws std::invalid_argument 参数非法时抛出，附带具体原因。
   */
  LineExtractor(const camera::Camera& camera, LineExtractorConfig config);

  /**
   * @brief 在灰度图上提取线段。
   *
   * `enabled` 为 false 时直接返回空结果，不构造 LSD、不做任何图像处理。
   *
   * @param image 单通道 8 位灰度图；三通道会被自动转灰度。空图返回空结果。
   * @return 线段集合，按长度降序、已按 `maxSegments` 截断；端点落在畸变有效域
   *         之外或距边界不足 `edgeMarginPixels` 的线段被丢弃。
   */
  [[nodiscard]] LineFeatures extract(const cv::Mat& image) const;

  /// 提取器配置。
  [[nodiscard]] const LineExtractorConfig& config() const { return mConfig; }

 private:
  const camera::Camera& mCamera;
  LineExtractorConfig mConfig;
};

}  // namespace sfc_slam::features
