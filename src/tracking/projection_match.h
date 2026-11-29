#pragma once

/**
 * @file projection_match.h
 * @brief 跟踪内部实现：把参考帧地图点投到当前帧，在投影邻域内做描述子匹配。
 *
 * 为什么从 tracker.cpp 里单独拆出来（R-012 的 400 行上限只是表层原因）：
 * 这一段是纯几何 + 像素邻域搜索，不涉及 PnP 也不涉及优化。拆开之后，
 * 「位姿方向写反了」这类错误可以在只读这一百多行的范围里定位，
 * 而不必穿过整个求解流程。
 *
 * 命名空间落在 `tracking::detail` 是刻意的：这是模块内部实现，
 * 不属于对外契约，P6.3 的关键帧判定也不应该直接依赖它。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "tracking/tracker.h"
#include "utils/se3.h"

namespace sfc_slam::tracking::detail {

/**
 * @brief 把世界点按给定位姿投影成像素。
 *
 * 方向务必是 `Rᵀ(X_w − t)`：项目位姿是 T_world_camera，直接写 `R X_w + t`
 * 在首帧（单位阵）上看起来完全正确，一动起来就全错——这类错误只会表现为
 * 「跟踪突然全崩」，很难回溯。
 *
 * @param camera 成像相机模型。
 * @param pose `T_world_camera`。
 * @param pointWorld 世界坐标点。
 * @return 像素坐标；点在相机后方或投影失败时返回空。
 */
[[nodiscard]] std::optional<Eigen::Vector2d> projectWorldPoint(const camera::Camera& camera,
                                                              const utils::Mat4& pose,
                                                              const Eigen::Vector3d& pointWorld);

/// 两个描述子行（CV_8U）之间的 Hamming 距离。
[[nodiscard]] int descriptorDistance(const cv::Mat& lhs, const cv::Mat& rhs);

/// 投影匹配的查询上下文（打包以满足 R-014 的参数数量上限）。
struct MatchContext {
  /// 当前帧特征（提供像素与描述子）。
  const features::Features* features = nullptr;
  /// 已被占用的特征标记，与 keyPoints 等长；命中后置 1，避免一个特征被两个点抢。
  std::vector<unsigned char>* used = nullptr;
  /// 搜索半径的平方（像素平方），避免每个候选都开方。
  double radiusSquared = 0.0;
  /// 允许的最大 Hamming 距离；0 表示不设上限。
  int maxDistance = 0;
};

/**
 * @brief 在投影点邻域内找描述子最接近且未被占用的特征。
 *
 * 为什么按「像素邻域过滤 + 描述子择优」而不是直接暴力匹配全图：邻域过滤把
 * 候选从上千个压到十几个，既快又能排除重复纹理（走廊、格子地板）里描述子
 * 相近但位置完全无关的误匹配。
 *
 * @param context 当前帧特征、占用标记与搜索范围。
 * @param referenceDescriptor 参考帧里该地图点对应的描述子行。
 * @param projected 该地图点在当前帧的投影位置。
 * @return 命中的特征索引；半径内无候选或距离超限时返回空。
 */
[[nodiscard]] std::optional<std::size_t> matchWithinRadius(const MatchContext& context,
                                                          const cv::Mat& referenceDescriptor,
                                                          const Eigen::Vector2d& projected);

/**
 * @brief 用给定位姿统计重投影误差低于阈值的对应数。
 *
 * 统一口径：无论内点是 PnP 给的还是 BA 之后的，都用这里重算一次，
 * 否则两个来源的计数不可比（详见 tracker.cpp 里 track() 的注释）。
 */
[[nodiscard]] std::size_t countInliers(const std::vector<TrackedCorrespondence>& correspondences,
                                       const camera::Camera& camera, const utils::Mat4& pose,
                                       double thresholdPixels);

}  // namespace sfc_slam::tracking::detail
