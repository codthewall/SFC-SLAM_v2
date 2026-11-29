/**
 * @file local_match.cpp
 * @brief 窗口内定向匹配的实现。
 */

#include "mapping/local_match.h"

#include <cmath>
#include <opencv2/core.hpp>

#include "map/map_point.h"

namespace sfc_slam::mapping::detail {

namespace {

/// 深度图必须是 CV_32FC1 的米制图；其它类型说明上游单位没换算，直接当无效处理。
constexpr int kExpectedDepthType = CV_32FC1;

/// 遍历窗口内未关联特征，维护最优与次优距离。
struct BestTwo {
  std::size_t index = 0;
  int best = 0;
  int secondBest = -1;
  bool hasBest = false;
};

void offerCandidate(BestTwo& bestTwo, std::size_t index, int distance) {
  if (!bestTwo.hasBest || distance < bestTwo.best) {
    // 旧最优降级为次优；原本没有最优时次优保持「不存在」。
    bestTwo.secondBest = bestTwo.hasBest ? bestTwo.best : -1;
    bestTwo.index = index;
    bestTwo.best = distance;
    bestTwo.hasBest = true;
    return;
  }
  if (bestTwo.secondBest < 0 || distance < bestTwo.secondBest) {
    bestTwo.secondBest = distance;
  }
}

}  // namespace

std::optional<MatchResult> findMatchNear(const cv::Mat& primaryDescriptor,
                                        const MatchSearch& search) {
  if (search.partnerFeatures == nullptr || search.partnerMapped == nullptr) {
    return std::nullopt;
  }
  const auto& keyPoints = search.partnerFeatures->keyPoints;
  const cv::Mat& descriptors = search.partnerFeatures->descriptors;
  // 掩码与特征数不一致说明调用方用了过期快照，此时任何匹配都不可信。
  if (descriptors.rows != static_cast<int>(keyPoints.size()) ||
      search.partnerMapped->size() != keyPoints.size()) {
    return std::nullopt;
  }

  BestTwo bestTwo;
  for (std::size_t index = 0; index < keyPoints.size(); ++index) {
    if ((*search.partnerMapped)[index]) {
      continue;
    }
    if ((keyPoints[index].pixel - search.predicted).squaredNorm() > search.radiusSquared) {
      continue;
    }
    const int distance = static_cast<int>(cv::norm(primaryDescriptor,
                                                  descriptors.row(static_cast<int>(index)),
                                                  cv::NORM_HAMMING));
    offerCandidate(bestTwo, index, distance);
  }
  if (!bestTwo.hasBest) {
    return std::nullopt;
  }
  if (search.maxDistance > 0 && bestTwo.best > search.maxDistance) {
    return std::nullopt;
  }
  // 无次近邻时 ratio test 无定义。这里放行而不是丢弃：窗口内只有一个候选
  // 往往意味着该位置确实只有一个特征，几何校验才是更可靠的守门人。
  if (bestTwo.secondBest >= 0 &&
      static_cast<double>(bestTwo.best) > search.nnRatio * static_cast<double>(bestTwo.secondBest)) {
    return std::nullopt;
  }

  MatchResult result;
  result.featureIndex = bestTwo.index;
  result.distance = bestTwo.best;
  return result;
}

std::optional<double> depthAtPixel(const cv::Mat& depth, const Eigen::Vector2d& pixel) {
  if (depth.empty() || depth.type() != kExpectedDepthType) {
    return std::nullopt;
  }
  if (!std::isfinite(pixel.x()) || !std::isfinite(pixel.y())) {
    return std::nullopt;
  }
  const auto column = static_cast<int>(std::lround(pixel.x()));
  const auto row = static_cast<int>(std::lround(pixel.y()));
  if (row < 0 || column < 0 || row >= depth.rows || column >= depth.cols) {
    return std::nullopt;
  }
  const float value = depth.at<float>(row, column);
  if (!std::isfinite(value) || !(value > 0.0f)) {
    return std::nullopt;
  }
  return static_cast<double>(value);
}

std::vector<bool> mappedFeatureMask(const map::KeyFrame& keyFrame) {
  const auto& keyPoints = keyFrame.features().keyPoints;
  std::vector<bool> mapped(keyPoints.size(), false);
  for (const map::MapPoint* mapPoint : keyFrame.observedMapPoints()) {
    if (mapPoint == nullptr || mapPoint->isBad()) {
      continue;
    }
    const auto index = keyFrame.featureIndexOf(mapPoint);
    if (index.has_value() && *index < mapped.size()) {
      mapped[*index] = true;
    }
  }
  return mapped;
}

}  // namespace sfc_slam::mapping::detail
