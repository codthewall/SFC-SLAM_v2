#pragma once

/**
 * @file feature_extractor.h
 * @brief 特征提取的抽象接口与数据结构。
 *
 * 上层（Tracking / LocalMapping）只依赖 FeatureExtractor 抽象，
 * 首版由 OrbExtractor 实现（OpenCV ORB），后续自研 FAST/BRIEF 时
 * 只需换实现，不动调用方（ADR-0002、ADR-0003）。
 */

#include <Eigen/Core>
#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

namespace sfc_slam::features {

/// 图像上的像素坐标（double，便于亚像素精度与几何换算）。
using Pixel = Eigen::Vector2d;

/**
 * @brief 一个关键点（不含描述子）。
 *
 * 只存几何与尺度信息，描述子放在 Features 里按同一索引对齐存放，
 * 这样匹配阶段可以只搬描述子矩阵而不搬整块结构体。
 */
struct KeyPoint {
  /// 像素坐标，左上角为原点。
  Pixel pixel = Pixel::Zero();
  /// 所在金字塔层号（0 为原图）。
  int level = 0;
  /// 该层的尺度系数（原图为 1.0，第 n 层为 scaleFactor^n）。
  double scale = 1.0;
  /// 该关键点的去畸变归一化射线方向，z 分量为 1。
  ///
  /// 在提取阶段就填好，避免跟踪时对每个特征点重复做牛顿迭代去畸变。
  /// 落在畸变有效域之外的像素不会被保留，因此这里恒为有效值。
  Eigen::Vector3d bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
};

/**
 * @brief 一帧的特征提取结果。
 *
 * 关键点与描述子行数严格相等、索引一一对应。
 */
struct Features {
  /// 所有关键点。
  std::vector<KeyPoint> keyPoints;
  /// 描述子矩阵，每行一个描述子，类型为 CV_8U，宽度由提取器决定（ORB 为 32 字节 = 256 bit）。
  cv::Mat descriptors;

  /// 关键点数量。
  [[nodiscard]] std::size_t size() const { return keyPoints.size(); }

  /// 是否为空。
  [[nodiscard]] bool empty() const { return keyPoints.empty(); }
};

/**
 * @brief 特征提取器抽象接口。
 *
 * 线程安全性：extract 是 const 且不持有可变状态时，可被多线程并发调用；
 * 具体实现需在文档中声明。OrbExtractor 内部复用 OpenCV 的 ORB 对象，
 * 该对象有内部状态，因此 OrbExtractor 只保证单线程调用安全。
 */
class FeatureExtractor {
 public:
  virtual ~FeatureExtractor() = default;

  /**
   * @brief 在一张灰度图上提取特征。
   * @param image 单通道 8 位灰度图。
   * @param mask 可选掩码，非零像素才参与提取；空矩阵表示全图。
   * @return 提取结果；图像为空或参数非法时返回空结果（不抛异常）。
   */
  [[nodiscard]] virtual Features extract(const cv::Mat& image, const cv::Mat& mask) const = 0;

  /**
   * @brief 用更宽松的阈值再提一次，用于纹理塌方时自救。
   *
   * 默认实现直接退回 extract：不保证所有实现都有「更宽松」这档，
   * 声明它的目的是让上层（System）在只知道抽象接口的情况下也能提出这个请求，
   * 而不需要 dynamic_cast 到具体实现。
   *
   * @param image 单通道 8 位灰度图。
   * @param mask 可选掩码；空矩阵表示全图。
   * @return 提取结果；实现不支持降级时与 extract 完全一致。
   */
  [[nodiscard]] virtual Features extractRelaxed(const cv::Mat& image, const cv::Mat& mask) const {
    return extract(image, mask);
  }

  /**
   * @brief 提取器名称，用于日志与配置校验。
   */
  [[nodiscard]] virtual const char* name() const = 0;
};

}  // namespace sfc_slam::features
