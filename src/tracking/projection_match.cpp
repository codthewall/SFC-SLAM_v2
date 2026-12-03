/**
 * @file projection_match.cpp
 * @brief 投影与邻域匹配的实现。
 */

#include "tracking/projection_match.h"

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>

#include <opencv2/core.hpp>

namespace sfc_slam::tracking::detail {

namespace {

/**
 * 网格查询的复用缓冲：把命中下标追加到这里，避免每条候选都分配一次。
 *
 * 用 `thread_local` 是因为 `Tracker::track` 明确声明为可并发调用（无内部可变
 * 状态），共享一个缓冲会在多线程下互相踩。缓冲只在一次查询内有效：每次查询
 * 先 `clear()`，长度没有跨查询含义。
 */
thread_local std::vector<std::uint32_t> scratchIndices;

}  // namespace

std::optional<Eigen::Vector2d> projectWorldPoint(const camera::Camera& camera,
                                                 const utils::Mat4& pose,
                                                 const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
  const std::optional<camera::Pixel> pixel = camera.project(pointCamera);
  if (!pixel.has_value()) {
    return std::nullopt;
  }
  return Eigen::Vector2d(pixel->x(), pixel->y());
}

int descriptorDistance(const cv::Mat& lhs, const cv::Mat& rhs) {
  return static_cast<int>(cv::norm(lhs, rhs, cv::NORM_HAMMING));
}

std::optional<RadiusMatch> findRadiusMatch(const MatchContext& context,
                                           const cv::Mat& referenceDescriptor,
                                           const Eigen::Vector2d& projected) {
  if (context.features == nullptr) {
    return std::nullopt;
  }
  if (context.features->descriptors.rows !=
      static_cast<int>(context.features->keyPoints.size())) {
    return std::nullopt;
  }

  const std::vector<features::KeyPoint>& keyPoints = context.features->keyPoints;
  int bestDistance = std::numeric_limits<int>::max();
  int secondDistance = std::numeric_limits<int>::max();
  std::size_t bestIndex = 0;
  // 单条候选的裁决。抽成 lambda 是为了让「网格查询」与「线性扫描」两条路径
  // 共用同一段比较逻辑——两条路径分别判一次，迟早会有一边被改漏。
  const auto consider = [&](std::size_t index) {
    const features::KeyPoint& keyPoint = keyPoints[index];
    // 层门先判：它比距离更便宜，也避免在粗匹配半径里把低层特征一并算进来。
    if (keyPoint.level < context.minLevel) {
      return;
    }
    const Eigen::Vector2d delta = keyPoint.pixel - projected;
    const double squared = delta.squaredNorm();
    if (!(squared <= context.radiusSquared)) {
      return;
    }
    const int distance = descriptorDistance(
        referenceDescriptor, context.features->descriptors.row(static_cast<int>(index)));
    // (距离, 下标) 字典序。等距时取下标更小的那个，与线性扫描（按下标升序）
    // 在等距候选上的既有选择完全一致，因此网格路径不会改变任何一帧的对应。
    if (distance < bestDistance || (distance == bestDistance && index < bestIndex)) {
      secondDistance = bestDistance;
      bestDistance = distance;
      bestIndex = index;
      return;
    }
    if (distance < secondDistance) {
      secondDistance = distance;
    }
  };

  if (context.grid != nullptr && !context.grid->empty()) {
    scratchIndices.clear();
    context.grid->collect(projected, std::sqrt(context.radiusSquared), scratchIndices);
    for (const std::uint32_t index : scratchIndices) {
      consider(index);
    }
  } else {
    for (std::size_t index = 0; index < keyPoints.size(); ++index) {
      consider(index);
    }
  }

  if (bestDistance == std::numeric_limits<int>::max()) {
    return std::nullopt;
  }
  if (context.maxDistance > 0 && bestDistance > context.maxDistance) {
    return std::nullopt;
  }
  RadiusMatch match;
  match.index = bestIndex;
  match.bestDistance = bestDistance;
  match.secondDistance = secondDistance;
  return match;
}

std::optional<RadiusMatch> findPyramidMatch(const PyramidMatchContext& context,
                                            const cv::Mat& referenceDescriptor,
                                            const Eigen::Vector2d& projected) {
  const std::optional<RadiusMatch> fine =
      findRadiusMatch(context.fine, referenceDescriptor, projected);
  if (fine.has_value()) {
    return fine;
  }
  // 细匹配找不到才动用粗匹配：粗匹配的位置误差更大（高层特征的像素坐标是
  // 由该层放大回来的），能只当「兜底」就不要拿它替换一条已经够用的细匹配。
  // 实测对照（fr1_desk2 全量）：改成「两路择优」会把 ATE 从 0.063 拉到 0.078，
  // 因为高层候选凭更小的描述子距离挤掉了位置更准的低层候选。
  return findRadiusMatch(context.coarse, referenceDescriptor, projected);
}

bool passesRatioTest(const RadiusMatch& match, double ratioTest) {
  if (!(ratioTest > 0.0)) {
    return true;
  }
  // 半径内只有一个候选：没有「次近邻」可比，此时无法判断歧义，按通过处理。
  // 若在这里一律丢弃，特征稀疏区会先丢掉全部对应，比留一个可能错的更糟。
  if (match.secondDistance == std::numeric_limits<int>::max()) {
    return true;
  }
  return static_cast<double>(match.bestDistance) <=
         ratioTest * static_cast<double>(match.secondDistance);
}

std::size_t countInliersWithMask(const std::vector<TrackedCorrespondence>& correspondences,
                                 const camera::Camera& camera, const utils::Mat4& pose,
                                 double thresholdPixels, std::vector<std::uint8_t>* mask) {
  const double squaredThreshold = thresholdPixels * thresholdPixels;
  if (mask != nullptr) {
    mask->assign(correspondences.size(), 0);
  }
  std::size_t inliers = 0;
  for (std::size_t index = 0; index < correspondences.size(); ++index) {
    const TrackedCorrespondence& correspondence = correspondences[index];
    const std::optional<Eigen::Vector2d> projected =
        projectWorldPoint(camera, pose, correspondence.pointWorld);
    if (!projected.has_value()) {
      continue;
    }
    if ((*projected - correspondence.pixel).squaredNorm() <= squaredThreshold) {
      ++inliers;
      if (mask != nullptr) {
        (*mask)[index] = 1;
      }
    }
  }
  return inliers;
}

std::size_t countInliers(const std::vector<TrackedCorrespondence>& correspondences,
                         const camera::Camera& camera, const utils::Mat4& pose,
                         double thresholdPixels) {
  // 单一实现：不带 mask 的调用就是本函数的 nullptr 特化，两者不可能给出不同计数。
  return countInliersWithMask(correspondences, camera, pose, thresholdPixels, nullptr);
}

}  // namespace sfc_slam::tracking::detail
