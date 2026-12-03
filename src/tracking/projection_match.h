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
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "tracking/keypoint_grid.h"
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
  /// 搜索半径的平方（像素平方），避免每个候选都开方。
  double radiusSquared = 0.0;
  /// 允许的最大 Hamming 距离；0 表示不设上限。
  int maxDistance = 0;
  /// Lowe 比值检验阈值（最近邻/次近邻上限）；0 表示不做比值检验。
  ///
  /// 为什么需要它：半径内只取「描述子最近」的那个特征时，重复纹理（桌沿、
  /// 键盘按键、纸面文字）里两个候选的距离常常只差几位，选谁几乎是抛硬币。
  /// 这类错配的重投影误差往往仍在 4 像素以内，PnP 的 RANSAC 筛不掉，它们会
  /// 直接以「内点」身份参与解算，把位姿往错的方向拉。比值检验的做法是：
  /// 最近邻不够明显地优于次近邻时就整条丢弃——宁可少一个约束，不要一个假约束。
  double ratioTest = 0.0;
  /// 只在这个金字塔层号及以上的特征里找候选（0 为原图，表示不设下限）。
  ///
  /// 粗匹配阶段用得上：高层（2–3 层）描述子对应更大的图像尺度，半径放宽以后
  /// 仍能在「同一块纹理」里挑，而不是把旁边另一个角点当最近邻。
  int minLevel = 0;
  /**
   * 当前帧关键点的网格索引（可选）。
   *
   * 传空时退回线性扫描（单测与早期调用点走这条）；非空时只扫投影点附近的几格。
   * 两条路径给出的最近邻/次近邻完全一致——比较写成 (距离, 下标) 字典序，见
   * `keypoint_grid.h` 的类注释。
   */
  const KeypointGrid* grid = nullptr;
};

/**
 * @brief 金字塔两阶段匹配的上下文：细匹配（原图尺度）与粗匹配（高层 + 大半径）。
 *
 * 为什么需要两阶段：跟踪失败的实测形态不是「匹配错了」，而是「匹配不到」——
 * 快速平移或靠近时，真值特征的像素位移会超出一个 20 像素半径（desk2 第 149–167
 * 帧那次塌方就是），此时单层半径内根本没有候选，`findRadiusMatch` 直接返回空，
 * 该地图点连被比值检验否决的机会都没有。粗匹配把半径放大、只在高层特征里找；
 * 高层描述子对尺度变化更宽容，先给出一条可能的对应，后面的比值检验与深度门
 * 照旧裁决。粗匹配只在细匹配落空时启用，行为边界清晰：它只增不减匹配数。
 */
struct PyramidMatchContext {
  /// 细匹配上下文（通常半径 = `searchRadiusPixels`，不筛层）。
  MatchContext fine;
  /// 粗匹配上下文（半径放大、只筛高层特征）。
  MatchContext coarse;
};

/**
 * @brief 半径内的描述子匹配结果：最近邻与次近邻（供比值检验使用）。
 *
 * 与「边搜边占」的区别：这里**不看**占用标记，因为占用是在全部候选都提完建议
 * 之后按描述子距离统一分配的。如果搜索阶段就按候选顺序抢占特征，先提建议的
 * 地图点（参考帧顺序）会赢过描述子更接近的那个，匹配质量随候选顺序漂移——同一个
 * 点换一帧顺序就换一个特征，这是跟踪抖动的来源之一。
 */
struct RadiusMatch {
  /// 最近邻在当前帧特征里的下标。
  std::size_t index = 0;
  /// 最近邻的 Hamming 距离。
  int bestDistance = 0;
  /// 次近邻的 Hamming 距离；半径内只有它自己时为 `INT_MAX`。
  int secondDistance = 0;
};

/**
 * @brief 在投影点邻域内找描述子最近与次近的两个特征。
 *
 * @param context 当前帧特征与搜索范围（`ratioTest` 在此不生效，由调用方裁决）。
 * @param referenceDescriptor 参考帧里该地图点对应的描述子行。
 * @param projected 该地图点在当前帧的投影位置。
 * @return 匹配结果；半径内没有任何候选或超距离上限时返回空。
 */
[[nodiscard]] std::optional<RadiusMatch> findRadiusMatch(const MatchContext& context,
                                                         const cv::Mat& referenceDescriptor,
                                                         const Eigen::Vector2d& projected);

/**
 * @brief 金字塔两阶段匹配：先用细匹配，细匹配找不到才回落到粗匹配。
 *
 * 顺序是「细优先」而不是「按描述子距离择优」，这一点有实测依据：在本项目
 * fr1_desk2 全量 633 帧上，改成按距离择优会把 ATE 从 0.063 拉到 0.078——
 * 高层特征的描述子对尺度更宽容，距离常比低层更小，但它是由该层放大回来的
 * 像素坐标，位置精度更差，凭「距离更小」挤掉一条位置更准的细匹配是净损失。
 * 所以粗匹配只承担一种职责：细匹配在半径内根本没有候选时补一条对应。
 *
 * @param context 细/粗两个上下文；粗匹配半径应大于细匹配。
 * @param referenceDescriptor 参考帧里该地图点对应的描述子行。
 * @param projected 该地图点在当前帧的投影位置。
 * @return 细匹配优先；细匹配为空时返回粗匹配；两路都为空时返回空。
 */
[[nodiscard]] std::optional<RadiusMatch> findPyramidMatch(const PyramidMatchContext& context,
                                                          const cv::Mat& referenceDescriptor,
                                                          const Eigen::Vector2d& projected);

/**
 * @brief Lowe 比值检验：最近邻是否明显优于次近邻。
 *
 * 判据是 `bestDistance <= ratio * secondDistance`。单独成一个函数而不是塞进
 * `findRadiusMatch`，是因为「怎么算距离」与「什么算足够明显」是两件事：
 * 前者是几何与描述子，后者是可调策略，混在一起就没法只针对判据写单测。
 *
 * @param match 半径内的最近邻/次近邻结果。
 * @param ratioTest 阈值；小于等于 0 表示关闭检验（恒返回 true）。
 * @return 通过返回 true；最近邻不够明显优于次近邻返回 false。
 */
[[nodiscard]] bool passesRatioTest(const RadiusMatch& match, double ratioTest);

/**
 * @brief 用给定位姿统计重投影误差低于阈值的对应数。
 *
 * 统一口径：无论内点是 PnP 给的还是 BA 之后的，都用这里重算一次，
 * 否则两个来源的计数不可比（详见 tracker.cpp 里 track() 的注释）。
 */
[[nodiscard]] std::size_t countInliers(const std::vector<TrackedCorrespondence>& correspondences,
                                       const camera::Camera& camera, const utils::Mat4& pose,
                                       double thresholdPixels);

/**
 * @brief 与 `countInliers` 完全同一口径，额外把逐条判定写进 `mask`。
 *
 * 为什么不另写一份判定：内点的定义只能有一处实现。`countInliers` 只是本函数的
 * 「不要 mask」特化，两者共用同一个循环，因此「计数」与「逐条标记」不可能对不上。
 *
 * @param mask 输出参数，被 resize 到 `correspondences.size()` 并逐条填 0/1；
 *             传 `nullptr` 时行为与 `countInliers` 逐位相同。
 * @return 内点数，与 `countInliers` 的返回值一致。
 */
[[nodiscard]] std::size_t countInliersWithMask(
    const std::vector<TrackedCorrespondence>& correspondences, const camera::Camera& camera,
    const utils::Mat4& pose, double thresholdPixels, std::vector<std::uint8_t>* mask);

}  // namespace sfc_slam::tracking::detail
