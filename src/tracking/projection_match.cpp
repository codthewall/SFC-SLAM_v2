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

std::optional<std::size_t> matchWithinRadius(const MatchContext& context,
                                             const cv::Mat& referenceDescriptor,
                                             const Eigen::Vector2d& projected) {
  if (context.features == nullptr || context.used == nullptr) {
    return std::nullopt;
  }
  if (context.features->descriptors.rows !=
      static_cast<int>(context.features->keyPoints.size())) {
    return std::nullopt;
  }
  // 占用标记与特征数不一致说明调用方漏了初始化；越界访问不会崩在明显的地方，
  // 只会静默改坏别的内存。
  if (context.used->size() != context.features->keyPoints.size()) {
    return std::nullopt;
  }

  int bestDistance = std::numeric_limits<int>::max();
  std::size_t bestIndex = 0;
  for (std::size_t index = 0; index < context.features->keyPoints.size(); ++index) {
    const Eigen::Vector2d delta = context.features->keyPoints[index].pixel - projected;
    const double squared = delta.squaredNorm();
    if (!(squared <= context.radiusSquared)) {
      continue;
    }
    if ((*context.used)[index] != 0) {
      continue;
    }
    const int distance = descriptorDistance(
        referenceDescriptor, context.features->descriptors.row(static_cast<int>(index)));
    if (distance < bestDistance) {
      bestDistance = distance;
      bestIndex = index;
    }
  }

  if (bestDistance == std::numeric_limits<int>::max()) {
    return std::nullopt;
  }
  if (context.maxDistance > 0 && bestDistance > context.maxDistance) {
    return std::nullopt;
  }
  return bestIndex;
}

std::size_t countInliers(const std::vector<TrackedCorrespondence>& correspondences,
                         const camera::Camera& camera, const utils::Mat4& pose,
                         double thresholdPixels) {
  const double squaredThreshold = thresholdPixels * thresholdPixels;
  std::size_t inliers = 0;
  for (const TrackedCorrespondence& correspondence : correspondences) {
    const std::optional<Eigen::Vector2d> projected =
        projectWorldPoint(camera, pose, correspondence.pointWorld);
    if (!projected.has_value()) {
      continue;
    }
    if ((*projected - correspondence.pixel).squaredNorm() <= squaredThreshold) {
      ++inliers;
    }
  }
  return inliers;
}

}  // namespace sfc_slam::tracking::detail
