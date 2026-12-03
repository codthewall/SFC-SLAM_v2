/**
 * @file matching.cpp
 * @brief 投影匹配的实现：两阶段分配 + 深度门 + 中位视差统计。
 */

#include "tracking/matching.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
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
  /// 候选地图点编号，只用于「上一帧也配到这个点」的 tie-break。
  std::uint64_t pointId = 0;
};

/// 拼一份匹配上下文（细匹配用；粗匹配在此基础上放大半径、加层门）。
[[nodiscard]] MatchContext makeMatchContext(const TrackerConfig& config,
                                            const features::Features& features,
                                            const KeypointGrid* grid) {
  MatchContext context;
  context.features = &features;
  context.radiusSquared = config.searchRadiusPixels * config.searchRadiusPixels;
  context.maxDistance = config.maxHammingDistance;
  context.grid = grid;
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
    // 观测数门槛：只有一条观测的点位置在建点时刻就冻结了，深度噪声一条都平不掉，
    // 却和多次观测的点一样进 PnP。默认 1 = 不过滤（R-034），由序列配置决定是否收紧。
    if (static_cast<int>(candidate.point->observationCount()) <
        config.minPointObservationsForTracking) {
      ++result.skippedFewObservations;
      continue;
    }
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
    proposals.push_back(
        Proposal{candidateIndex, match->index, match->bestDistance, candidate.point->id()});
  }
}

/// 该地图点是否在「上一帧配到的点」集合里（集合必须升序）。
[[nodiscard]] bool isHistorical(const std::vector<std::uint64_t>& history, std::uint64_t pointId) {
  return std::binary_search(history.begin(), history.end(), pointId);
}

/**
 * @brief 按距离升序排好后，把「距离相近」的一段重排成「历史点优先」。
 *
 * 分段规则：以当前段首条的距离为基准，后面凡是距离差不超过 `margin` 的都归入
 * 同一段。段内用 `stable_partition` 把历史点提到前面——段内其余顺序不变，仍按
 * 距离升序。这样做的效果是：**只在有歧义时**（两条候选几乎同样像）让位给历史，
 * 距离差距超过带宽时一切照旧。
 *
 * @param proposals 已按距离升序排好的候选（就地重排）。
 * @param margin 距离带宽（Hamming）；0 或历史为空时函数直接返回，不做任何重排。
 * @param history 上一帧配到的地图点编号，升序。
 */
void applyHistoryTieBreak(std::vector<Proposal>& proposals, std::uint32_t margin,
                          const std::vector<std::uint64_t>* history) {
  if (margin == 0 || history == nullptr || history->empty()) {
    return;
  }
  const std::vector<std::uint64_t>& known = *history;
  std::size_t begin = 0;
  while (begin < proposals.size()) {
    const int groupDistance = proposals[begin].distance;
    std::size_t end = begin + 1;
    while (end < proposals.size() &&
           proposals[end].distance - groupDistance <= static_cast<int>(margin)) {
      ++end;
    }
    if (end - begin > 1) {
      std::stable_partition(proposals.begin() + static_cast<std::ptrdiff_t>(begin),
                            proposals.begin() + static_cast<std::ptrdiff_t>(end),
                            [&known](const Proposal& proposal) {
                              return isHistorical(known, proposal.pointId);
                            });
    }
    begin = end;
  }
}

/// 阶段二：按描述子距离升序分配特征，距离近的先占，后来的让位；随后过深度门。
void assignProposals(const TrackerConfig& config, std::vector<Proposal> proposals,
                     const std::vector<CandidateMapPoint>& candidates, const TrackInput& input,
                     const utils::Mat4& initialPose, MatchingResult& result) {
  std::stable_sort(proposals.begin(), proposals.end(), [](const Proposal& lhs, const Proposal& rhs) {
    return lhs.distance < rhs.distance;
  });
  // 歧义的裁决顺序：先让「上一帧也配到」的点占位，再按距离。关掉（默认）时这一步
  // 什么都不做，分配顺序与没有 tie-break 时逐位相同。
  applyHistoryTieBreak(proposals, config.matchTieBreakMargin, input.previousMatchedPointIds);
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
    const Eigen::Vector3d& pointWorld = candidates[proposal.candidateIndex].point->position();
    const Eigen::Vector3d inCamera =
        utils::rotationOf(worldToCamera) * pointWorld + utils::translationOf(worldToCamera);
    // 最大深度门放在占用特征之前：远点先让位，同一个特征还可以留给更近的点。
    if (config.maxMatchingDepthMeters > 0.0 && inCamera.z() > config.maxMatchingDepthMeters) {
      ++result.skippedFarPoints;
      continue;
    }
    used[proposal.featureIndex] = 1;
    const Eigen::Vector2d pixel = input.features.keyPoints[proposal.featureIndex].pixel;
    // 实测深度只取一次：既给「硬门」用，也随对应一起交给 motion-only BA 做深度残差。
    std::optional<double> measured;
    if (hasDepthImage) {
      measured = robustDepthAt(*input.depthMeters, pixel, depthGate.radiusPixels);
    }
    if (useDepthGate && measured.has_value()) {
      // 第三道筛子：重投影只能约束两个自由度，错配可以既像又投得准；实测深度
      // 是第三个自由度，两者不符说明这条对应在三维上不可能成立。
      if (!depthAgrees(*measured, inCamera.z(), depthGate)) {
        ++result.rejectedByDepth;
        continue;
      }
    }
    TrackedCorrespondence correspondence;
    correspondence.pointId = candidates[proposal.candidateIndex].point->id();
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
  // 局部地图收集单独计时：它和「投影 + 邻域匹配」是两种完全不同的开销（前者是
  // 哈希去重与内存遍历，后者是逐候选的几何与描述子比较），不分开就不知道该优化谁。
  const auto clockMapStart = std::chrono::steady_clock::now();
  const std::vector<CandidateMapPoint> candidates = collectCandidateMapPoints(
      LocalMapRequest{&reference, input.map, input.localMapKeyFrames});
  result.timingMapMillis = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - clockMapStart)
                               .count();
  result.candidateCount = candidates.size();
  result.correspondences.reserve(candidates.size());

  // 网格一帧建一次：1000 个关键点分进 32×24 格，查询从「扫 1000 个」降到「扫几格」。
  const KeypointGrid grid(input.features.keyPoints, config.searchRadiusPixels);
  const MatchContext context = makeMatchContext(config, input.features, &grid);
  const PyramidMatchContext pyramid = makePyramidContext(config, context);

  std::vector<Proposal> proposals;
  proposals.reserve(candidates.size());
  collectProposals(config, candidates, pyramid, reference, camera, initialPose, result, proposals);
  assignProposals(config, std::move(proposals), candidates, input, initialPose, result);
  return result;
}

std::vector<std::uint64_t> matchedPointIds(
    const std::vector<TrackedCorrespondence>& correspondences) {
  std::vector<std::uint64_t> ids;
  ids.reserve(correspondences.size());
  for (const TrackedCorrespondence& correspondence : correspondences) {
    ids.push_back(correspondence.pointId);
  }
  // 升序去重：同一个地图点可能被两个特征各自配上（不同候选帧观测），历史集合
  // 只需要「这个点出现过」，重复项没有意义，而升序是查表的硬要求。
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  return ids;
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
