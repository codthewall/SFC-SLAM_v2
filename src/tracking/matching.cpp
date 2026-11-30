/**
 * @file matching.cpp
 * @brief 投影匹配的实现：两阶段分配 + 深度门 + 中位视差统计。
 */

#include "tracking/matching.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "tracking/depth_gate.h"
#include "tracking/local_map.h"
#include "tracking/projection_match.h"

namespace sfc_slam::tracking::detail {

namespace {

/// 阶段一产出的一条候选匹配，等到阶段二再统一按距离裁决占用。
struct Proposal {
  std::size_t candidateIndex = 0;
  std::size_t featureIndex = 0;
  int distance = 0;
};

/// 拼一份匹配上下文（细匹配用；粗匹配在此基础上放大半径、加层门）。
[[nodiscard]] MatchContext makeMatchContext(const TrackerConfig& config,
                                            const features::Features& features) {
  MatchContext context;
  context.features = &features;
  context.radiusSquared = config.searchRadiusPixels * config.searchRadiusPixels;
  context.maxDistance = config.maxHammingDistance;
  return context;
}

/// 拼粗匹配上下文。关掉金字塔匹配时它不被使用，但仍按「与细匹配相同」构造，
/// 避免把「关掉开关」变成另一条未测过的路径。
[[nodiscard]] PyramidMatchContext makePyramidContext(const TrackerConfig& config,
                                                     const MatchContext& fine) {
  PyramidMatchContext pyramid;
  pyramid.fine = fine;
  pyramid.coarse = fine;
  if (config.pyramidMatchEnabled) {
    const double coarseRadius = config.searchRadiusPixels * config.coarseSearchRadiusScale;
    pyramid.coarse.radiusSquared = coarseRadius * coarseRadius;
    pyramid.coarse.minLevel = config.coarseMinLevel;
  }
  return pyramid;
}

/**
 * @brief 阶段一：每个候选点各自提一个「最近邻 + 次近邻」，过不了比值检验的直接丢。
 *
 * 为什么分两阶段而不是边找边占：按候选顺序抢占时，先遍历到的地图点（参考帧
 * 顺序）会赢过描述子明显更接近的那个，同一个点在不同帧里可能配到不同特征，
 * 位姿就跟着抖。分成两阶段之后，占用由「描述子距离」统一裁决，与遍历顺序无关。
 */
void collectProposals(const TrackerConfig& config,
                      const std::vector<CandidateMapPoint>& candidates,
                      const PyramidMatchContext& pyramid, const map::KeyFrame& reference,
                      const camera::Camera& camera, const utils::Mat4& initialPose,
                      MatchingResult& result, std::vector<Proposal>& proposals) {
  for (std::size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex) {
    const CandidateMapPoint& candidate = candidates[candidateIndex];
    const map::KeyFrame& descriptorFrame = *candidate.descriptorFrame;
    const cv::Mat& descriptors = descriptorFrame.features().descriptors;
    if (static_cast<int>(candidate.featureIndex) >= descriptors.rows) {
      ++result.skippedProjection;
      continue;
    }

    const std::optional<Eigen::Vector2d> projected =
        projectWorldPoint(camera, initialPose, candidate.point->position());
    if (!projected.has_value() || !camera.isInsideImage(*projected)) {
      ++result.skippedProjection;
      continue;
    }
    // 分母只数「参考帧自己的点」：邻居帧的点本帧未必看得见，混进来会让比例失真。
    if (candidate.descriptorFrame == &reference) {
      ++result.referenceVisibleCount;
    }

    const std::optional<RadiusMatch> match = findPyramidMatch(
        pyramid, descriptors.row(static_cast<int>(candidate.featureIndex)), *projected);
    if (!match.has_value()) {
      ++result.skippedMatch;
      continue;
    }
    // 比值检验：最近邻不够明显地优于次近邻，说明这一块纹理里有多个长得一样的
    // 候选，选谁都可能是错的。丢掉它比让一个假约束进 PnP 更划算。
    if (!passesRatioTest(*match, config.matchRatioTest)) {
      ++result.rejectedByRatio;
      continue;
    }
    proposals.push_back(Proposal{candidateIndex, match->index, match->bestDistance});
  }
}

/// 阶段二：按描述子距离升序分配特征，距离近的先占，后来的让位；随后过深度门。
void assignProposals(const TrackerConfig& config, std::vector<Proposal> proposals,
                     const std::vector<CandidateMapPoint>& candidates, const TrackInput& input,
                     const utils::Mat4& initialPose, MatchingResult& result) {
  std::stable_sort(proposals.begin(), proposals.end(), [](const Proposal& lhs, const Proposal& rhs) {
    return lhs.distance < rhs.distance;
  });
  std::vector<unsigned char> used(input.features.keyPoints.size(), 0);
  // 深度门要用「相机系下的预测深度」，也就是把世界点乘上 T_camera_world，
  // 取结果的 z 分量。初值位姿只算一次逆，别在循环里反复 invert。
  const DepthGateConfig depthGate{config.depthGateAbsoluteMeters, config.depthGateRelative,
                                  config.depthGateRadiusPixels};
  const bool hasDepthImage = input.depthMeters != nullptr && !input.depthMeters->empty();
  const bool useDepthGate = config.depthGateEnabled && hasDepthImage;
  const utils::Mat4 worldToCamera = utils::se3Inverse(initialPose);
  for (const Proposal& proposal : proposals) {
    if (used[proposal.featureIndex] != 0) {
      ++result.droppedConflict;
      continue;
    }
    used[proposal.featureIndex] = 1;
    const Eigen::Vector2d pixel = input.features.keyPoints[proposal.featureIndex].pixel;
    const Eigen::Vector3d& pointWorld = candidates[proposal.candidateIndex].point->position();
    // 实测深度只取一次：既给「硬门」用，也随对应一起交给 motion-only BA 做深度残差。
    std::optional<double> measured;
    if (hasDepthImage) {
      measured = robustDepthAt(*input.depthMeters, pixel, depthGate.radiusPixels);
    }
    if (useDepthGate && measured.has_value()) {
      // 第三道筛子：重投影只能约束两个自由度，错配可以既像又投得准；实测深度
      // 是第三个自由度，两者不符说明这条对应在三维上不可能成立。
      const Eigen::Vector3d inCamera =
          utils::rotationOf(worldToCamera) * pointWorld + utils::translationOf(worldToCamera);
      if (!depthAgrees(*measured, inCamera.z(), depthGate)) {
        ++result.rejectedByDepth;
        continue;
      }
    }
    TrackedCorrespondence correspondence;
    correspondence.pointWorld = pointWorld;
    correspondence.featureIndex = proposal.featureIndex;
    correspondence.pixel = pixel;
    correspondence.measuredDepthMeters = measured.value_or(0.0);
    result.correspondences.push_back(correspondence);
  }
}

}  // namespace

MatchingResult collectCorrespondences(const TrackerConfig& config, const TrackInput& input,
                                      const map::KeyFrame& reference, const camera::Camera& camera,
                                      const utils::Mat4& initialPose) {
  MatchingResult result;
  const std::vector<CandidateMapPoint> candidates = collectCandidateMapPoints(
      LocalMapRequest{&reference, input.map, input.localMapKeyFrames});
  result.candidateCount = candidates.size();
  result.correspondences.reserve(candidates.size());

  const MatchContext context = makeMatchContext(config, input.features);
  const PyramidMatchContext pyramid = makePyramidContext(config, context);

  std::vector<Proposal> proposals;
  proposals.reserve(candidates.size());
  collectProposals(config, candidates, pyramid, reference, camera, initialPose, result, proposals);
  assignProposals(config, std::move(proposals), candidates, input, initialPose, result);
  return result;
}

double medianParallaxDegrees(const std::vector<TrackedCorrespondence>& correspondences,
                             const utils::Mat4& referencePose, const utils::Mat4& pose) {
  if (correspondences.size() < 2) {
    return 0.0;
  }
  constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;
  const Eigen::Vector3d referenceCenter = utils::translationOf(referencePose);
  const Eigen::Vector3d currentCenter = utils::translationOf(pose);

  std::vector<double> angles;
  angles.reserve(correspondences.size());
  for (const TrackedCorrespondence& correspondence : correspondences) {
    const Eigen::Vector3d fromReference = correspondence.pointWorld - referenceCenter;
    const Eigen::Vector3d fromCurrent = correspondence.pointWorld - currentCenter;
    const double scale = fromReference.norm() * fromCurrent.norm();
    if (!(scale > 1e-12)) {
      continue;
    }
    const double cosine = std::clamp(fromReference.dot(fromCurrent) / scale, -1.0, 1.0);
    angles.push_back(std::acos(cosine) * kRadiansToDegrees);
  }
  if (angles.empty()) {
    return 0.0;
  }
  const auto middle = angles.begin() + static_cast<std::ptrdiff_t>(angles.size() / 2);
  std::nth_element(angles.begin(), middle, angles.end());
  return *middle;
}

}  // namespace sfc_slam::tracking::detail
