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

  int bestDistance = std::numeric_limits<int>::max();
  int secondDistance = std::numeric_limits<int>::max();
  std::size_t bestIndex = 0;
  for (std::size_t index = 0; index < context.features->keyPoints.size(); ++index) {
    const Eigen::Vector2d delta = context.features->keyPoints[index].pixel - projected;
    const double squared = delta.squaredNorm();
    if (!(squared <= context.radiusSquared)) {
      continue;
    }
    const int distance = descriptorDistance(
        referenceDescriptor, context.features->descriptors.row(static_cast<int>(index)));
    if (distance < bestDistance) {
      secondDistance = bestDistance;
      bestDistance = distance;
      bestIndex = index;
    } else if (distance < secondDistance) {
      secondDistance = distance;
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
