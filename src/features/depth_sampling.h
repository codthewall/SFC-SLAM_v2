/**
 * @file depth_sampling.h
 * @brief 米制深度图的单点取样（深度通道的唯一取值入口）。
 */

#pragma once

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include <optional>

namespace sfc_slam::features {

/**
 * @brief 深度取样参数。
 *
 * 默认值等价于「取最近格单像素」——这正是 2026-12-01 之前 mapping / features 两条
 * 通道各自实现的行为，因此默认构造不改变任何既有序列的结果（R-034）。
 */
struct DepthSampleOptions {
  /// 取样窗口半径（像素）。0 表示只取四舍五入后的那一格。
  int radiusPixels = 0;
  /**
   * @brief 窗口内极差上限（米）；<= 0 表示不做跳变检查。
   *
   * 用途：物体边缘上一个像素里可能混了前景与背景两条深度的加权和，读数能偏出去
   * 几十厘米。窗口内极差超过这个值时，说明取样点落在深度跳变带上，此时两个候选
   * 值分属不同物体，中位数没有物理意义——宁可判为无效，让调用方走「无深度」分支。
   */
  double discontinuityMeters = 0.0;
};

/**
 * @brief 取深度图上某像素的米制深度。
 *
 * 像素先四舍五入到最近整数格（与特征提取的整数像素一致），再在
 * (2r+1)×(2r+1) 窗口内取所有有效样本（有限且 > 0）的中位数。不做插值：深度图在
 * 物体边缘是跳变的，插值出的中间值既不属于前景也不属于背景，用它建点比直接取
 * 最近格更糟。
 *
 * @param depthMeters CV_32FC1 的米制深度图（`io::convertDepthToMeters` 的输出）。
 * @param pixel 像素坐标；非有限值时直接判无效。
 * @param options 取样半径与跳变门限，默认即「最近格单像素」。
 * @return 深度值（米）；图无效、越界、窗口内无有效样本或越过跳变门限时返回 nullopt。
 */
[[nodiscard]] std::optional<double> sampleDepthMeters(const cv::Mat& depthMeters,
                                                      const Eigen::Vector2d& pixel,
                                                      const DepthSampleOptions& options = {});

}  // namespace sfc_slam::features
