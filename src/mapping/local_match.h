#pragma once

/**
 * @file local_match.h
 * @brief 局部建图用的「窗口内定向匹配」。
 *
 * ## 为什么不直接用 `FeatureMatcher::match`
 * `FeatureMatcher` 是整帧对整帧的通用匹配：全量 ratio test + 双向校验。
 * 局部建图的场景窄得多——两端帧位姿已知，候选点能用深度投到伙伴帧上，
 * 搜索范围能收到几十像素；而且必须跳过「已经关联了地图点」的特征，
 * 否则那些本来就知道位置的配对会挤掉真正需要三角化的新配对。
 *
 * 场景一窄，通用匹配器的代价就全落在无用功上，阈值也没法收紧。
 * 所以这里单独实现，只做「窗口 + 排除已建点 + ratio test」三件事。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "map/key_frame.h"

namespace sfc_slam::mapping::detail {

/// 一次窗口搜索的输入。
struct MatchSearch {
  /// 伙伴帧特征，非拥有指针。
  const features::Features* partnerFeatures = nullptr;
  /// 与 `partnerFeatures->keyPoints` 等长，true 表示该特征已关联地图点。
  const std::vector<bool>* partnerMapped = nullptr;
  /// 预测像素（由候选点投到伙伴帧得到）。
  Eigen::Vector2d predicted = Eigen::Vector2d::Zero();
  /// 搜索半径的平方（避免循环内反复开方）。
  double radiusSquared = 0.0;
  /// Hamming 距离上限，0 表示不限制。
  int maxDistance = 0;
  /// 最近邻距离比阈值，落在 (0, 1]；取 1 等于关掉 ratio test。
  double nnRatio = 1.0;
};

/// 匹配结果。
struct MatchResult {
  /// 伙伴帧里的特征索引。
  std::size_t featureIndex = 0;
  /// Hamming 距离。
  int distance = 0;
};

/**
 * @brief 在预测像素附近的窗口内找最佳匹配并做 ratio test。
 *
 * 只考虑窗口内、且尚未关联地图点的伙伴特征。
 * 次近邻不存在时不做 ratio test（无定义），交由几何校验兜底——
 * 这样窗口内只有一个候选时不会被无谓地丢掉。
 *
 * @param primaryDescriptor 待匹配描述子（1xN CV_8U）。
 * @param search 搜索上下文。
 * @return 合格的匹配；窗口内无候选、距离超限或未通过 ratio test 时返回 nullopt。
 */
[[nodiscard]] std::optional<MatchResult> findMatchNear(const cv::Mat& primaryDescriptor,
                                                       const MatchSearch& search);

/**
 * @brief 米制深度图在某像素上的取值。
 *
 * 像素四舍五入到最近整数格（与特征提取时的整数像素一致），不做插值：
 * 深度图在物体边缘是跳变的，插值出来的中间值既不属于前景也不属于背景，
 * 用它建点比直接取最近格更糟。
 *
 * @param depth CV_32FC1 的米制深度图。
 * @param pixel 像素坐标。
 * @return 深度值（米）；图无效、越界、或该处是深度洞时返回 nullopt。
 */
[[nodiscard]] std::optional<double> depthAtPixel(const cv::Mat& depth,
                                                 const Eigen::Vector2d& pixel);

/**
 * @brief 该帧中已经关联了地图点的特征掩码。
 *
 * @param keyFrame 目标关键帧。
 * @return 与 `keyFrame.features().keyPoints` 等长的掩码。被标记为 bad 的
 *         地图点不算「已关联」——它们的位置不再可信，值得重新三角化。
 */
[[nodiscard]] std::vector<bool> mappedFeatureMask(const map::KeyFrame& keyFrame);

}  // namespace sfc_slam::mapping::detail
