/**
 * @file line_matching.cpp
 * @brief 线段配对实现：投影 → 方向门 → 距离门 → 贪心一对一。
 *
 * 顺序是有讲究的：先方向后距离。方向判据不依赖端点位置的绝对精度（线段在
 * 深度不连续处端点会漂），而距离判据直接受端点噪声影响。先卡方向能把
 * 「同方向的另一条平行线」先筛掉，避免它靠一个凑巧的端点距离抢走配对。
 */

#include "tracking/line_matching.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sfc_slam::tracking {

namespace {

constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

/// 两个方向的夹角（弧度），用点积的绝对值——线段没有极性，反着取也行。
double directionAngleRad(const Eigen::Vector2d& lhs, const Eigen::Vector2d& rhs) {
  const double lhsNorm = lhs.norm();
  const double rhsNorm = rhs.norm();
  if (!(lhsNorm > 0.0) || !(rhsNorm > 0.0)) {
    return 0.5 * 3.14159265358979323846;
  }
  double cosine = std::abs(lhs.dot(rhs) / (lhsNorm * rhsNorm));
  cosine = std::min(1.0, std::max(0.0, cosine));
  return std::acos(cosine);
}

/// 两个线段端点的平均距离，端点顺序取较优的配对（LSD 起终顺序不稳定）。
double endpointDistance(const Eigen::Vector2d& lhsStart, const Eigen::Vector2d& lhsEnd,
                        const Eigen::Vector2d& rhsStart, const Eigen::Vector2d& rhsEnd) {
  const double direct = 0.5 * ((lhsStart - rhsStart).norm() + (lhsEnd - rhsEnd).norm());
  const double swapped = 0.5 * ((lhsStart - rhsEnd).norm() + (lhsEnd - rhsStart).norm());
  return std::min(direct, swapped);
}

}  // namespace

double LineMatchResult::projectionRatio() const {
  const std::size_t total = projected + skippedProjection;
  if (total == 0) {
    return 0.0;
  }
  return static_cast<double>(projected) / static_cast<double>(total);
}

double LineMatchResult::matchRatio() const {
  if (projected == 0) {
    return 0.0;
  }
  return static_cast<double>(matches.size()) / static_cast<double>(projected);
}

LineMatchResult matchLines(const camera::Camera& camera, const utils::Mat4& pose,
                           const std::vector<features::WorldLine>& referenceLines,
                           const std::vector<features::LineSegment>& currentSegments,
                           const LineMatchConfig& config) {
  LineMatchResult result;
  if (referenceLines.empty() || currentSegments.empty()) {
    result.skippedProjection = referenceLines.size();
    return result;
  }

  const double maxDirectionRad = config.maxDirectionErrorDeg / kRadiansToDegrees;
  std::vector<bool> usedSegment(currentSegments.size(), false);

  for (std::size_t referenceIndex = 0; referenceIndex < referenceLines.size(); ++referenceIndex) {
    const std::optional<features::ProjectedLine> projected =
        features::projectWorldLine(camera, pose, referenceLines[referenceIndex]);
    if (!projected.has_value()) {
      ++result.skippedProjection;
      continue;
    }
    ++result.projected;

    const Eigen::Vector2d projectedDirection = projected->direction();

    // 先在所有候选里挑方向最接近的，再判距离。两段式而不是「一次打分」：
    // 打分需要人为配权重，而权重在不同序列上不通用。
    double bestDirectionError = std::numeric_limits<double>::max();
    std::size_t bestIndex = currentSegments.size();
    double bestDistance = std::numeric_limits<double>::max();

    for (std::size_t currentIndex = 0; currentIndex < currentSegments.size(); ++currentIndex) {
      if (usedSegment[currentIndex]) {
        continue;
      }
      const features::LineSegment& segment = currentSegments[currentIndex];
      const Eigen::Vector2d observedDirection = segment.endPixel - segment.startPixel;
      const double directionError = directionAngleRad(projectedDirection, observedDirection);
      if (!(directionError <= maxDirectionRad)) {
        continue;
      }
      const double distance = endpointDistance(projected->startPixel, projected->endPixel,
                                               segment.startPixel, segment.endPixel);
      if (distance < bestDistance ||
          (distance == bestDistance && directionError < bestDirectionError)) {
        bestDistance = distance;
        bestDirectionError = directionError;
        bestIndex = currentIndex;
      }
    }

    if (bestIndex == currentSegments.size()) {
      // 没有一条候选通过方向门。这是「方向不符」，不是「距离太远」——
      // 分开计数的意义在于：前者说明投影方向本身错了（位姿或线几何有问题），
      // 后者说明位姿已经偏了但方向还对得上。
      ++result.rejectedDirection;
      continue;
    }
    if (!(bestDistance <= config.maxEndpointDistancePixels)) {
      ++result.rejectedDistance;
      continue;
    }

    LineMatch match;
    match.referenceIndex = referenceIndex;
    match.currentIndex = bestIndex;
    match.directionErrorRad = bestDirectionError;
    match.endpointDistancePixels = bestDistance;
    result.matches.push_back(match);
    usedSegment[bestIndex] = true;
  }

  return result;
}

std::vector<LineDirectionCorrespondence> buildLineCorrespondences(
    const std::vector<features::WorldLine>& referenceLines,
    const std::vector<features::LineSegment>& currentSegments,
    const std::vector<LineMatch>& matches) {
  std::vector<LineDirectionCorrespondence> correspondences;
  correspondences.reserve(matches.size());
  for (const LineMatch& match : matches) {
    if (match.referenceIndex >= referenceLines.size() ||
        match.currentIndex >= currentSegments.size()) {
      continue;
    }
    const features::WorldLine& line = referenceLines[match.referenceIndex];
    const features::LineSegment& segment = currentSegments[match.currentIndex];
    if (!((segment.endPixel - segment.startPixel).norm() > 0.0)) {
      continue;
    }

    LineDirectionCorrespondence correspondence;
    correspondence.startWorld = line.startWorld;
    correspondence.endWorld = line.endWorld;
    correspondence.startPixel = segment.startPixel;
    correspondence.endPixel = segment.endPixel;
    // 权重随线段长度增加：长线段的端点抖动相对更小，方向更可信。
    // 上限 4 是为了不让一条超长线独占整个正规方程。
    const double pixelLength = (segment.endPixel - segment.startPixel).norm();
    correspondence.weight = std::min(4.0, std::max(0.5, pixelLength / 60.0));
    correspondences.push_back(correspondence);
  }
  return correspondences;
}

}  // namespace sfc_slam::tracking
