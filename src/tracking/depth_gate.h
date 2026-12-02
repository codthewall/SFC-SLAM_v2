#pragma once

/**
 * @file depth_gate.h
 * @brief 用当前帧的实测深度否决「重投影看着对、三维位置其实错」的对应。
 *
 * 投影匹配 + 比值检验只能保证「描述子长得像、投影像素对得上」。在重复纹理场景里，
 * 一个错配可以同时满足这两条：描述子足够像，重投影误差也在 4 像素以内。但它的
 * **实测深度**和地图点在该位姿下的预测深度往往差很多——深度是第三个自由度，
 * 恰好是 2D 重投影约束观测不到的那一维。所以深度一致性是廉价的第四道筛子。
 *
 * 阈值取「绝对 + 相对」两者之和：绝对项覆盖预测位姿本身的误差（初值差 1 cm 时
 * 预测深度也跟着差 1 cm 量级），相对项覆盖深度随距离增长的噪声。单一绝对阈值在
 * 远点太紧、在近点太松。
 */

#include <optional>

#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace sfc_slam::tracking::detail {

/**
 * @brief 深度一致性判据的参数。
 */
struct DepthGateConfig {
  /// 允许的绝对差（米），吸收位姿初值误差与深度量化误差。
  double absoluteMeters = 0.03;
  /// 允许的相对差（相对预测深度的比例），吸收深度噪声随距离增长。
  double relativeFraction = 0.03;
  /// 取深度时的邻域半径（像素）：0 取单像素，1 取 3x3。
  int radiusPixels = 1;
};

/**
 * @brief 某像素邻域内的有效深度中位数。
 *
 * 取样本身只有一份实现：`features::sampleDepthMeters`。这里与
 * `mapping::detail::depthAtPixel` 的差别只剩参数——建点要「这个深度属于这个像素」，
 * 所以那边传半径 0；跟踪要的是「这个位置大概有多远」，特征点落在深度洞或物体
 * 边缘上时单像素取值会给出错误答案，所以这边传邻域半径取中位数。
 *
 * @param depthMeters CV_32FC1 米制深度图，0 或非有限值表示该像素无效。
 * @param pixel 像素坐标。
 * @param radiusPixels 邻域半径（像素），负值按 0 处理。
 * @return 邻域内有效深度的中位数（米）；邻域内一个有效值都没有时返回 nullopt。
 */
[[nodiscard]] std::optional<double> robustDepthAt(const cv::Mat& depthMeters,
                                                  const Eigen::Vector2d& pixel,
                                                  int radiusPixels);

/**
 * @brief 实测深度与预测深度是否一致。
 *
 * @param measuredMeters 当前帧在该特征像素上的实测深度（米）。
 * @param predictedMeters 地图点在该位姿下的预测深度（米，必须为正）。
 * @param config 判据参数。
 * @return 差值落在容差内返回 true；任一输入非有限或预测深度非正时返回 false。
 */
[[nodiscard]] bool depthAgrees(double measuredMeters, double predictedMeters,
                               const DepthGateConfig& config);

}  // namespace sfc_slam::tracking::detail
