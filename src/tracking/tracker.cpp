/**
 * @file tracker.cpp
 * @brief 帧间跟踪的编排：投影匹配 → PnP RANSAC → motion-only BA。
 *
 * 本文件只保留流程与判据；投影匹配在 projection_match.*、PnP 在 pnp_solver.*。
 * 这么切的理由是失败原因分层：对应不够（匹配问题）、求不出解（PnP 问题）、
 * 解的质量不够（内点问题）三类错误在日志里必须能区分开，混在一个函数里
 * 写到最后就只剩一句「跟踪失败」。
 */

#include "tracking/tracker.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera/camera.h"
#include "tracking/depth_gate.h"
#include "optimization/g2o_optimizer.h"
#include "tracking/local_map.h"
#include "tracking/pnp_solver.h"
#include "tracking/projection_match.h"

namespace sfc_slam::tracking {

namespace {

/// 构造一条带原因的错误。
[[nodiscard]] TrackingError makeError(TrackingErrorCode code, std::string message) {
  TrackingError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/// 输入校验：这些是「调用方搞错了」，与场景质量无关，因此直接报错而不计入跳过。
///
/// 位姿初值单独作参数：`track()` 的重载允许调用方换初值重试，要校验的是这次
/// 真正会用的那个初值，而不是 `input` 里那个（重试时它已经被绕过）。
[[nodiscard]] std::optional<TrackingError> validateInput(const TrackInput& input,
                                                         const utils::Mat4& initialPose) {
  if (input.camera == nullptr) {
    return makeError(TrackingErrorCode::kInvalidInput, "跟踪失败：相机模型为空");
  }
  if (input.reference == nullptr) {
    return makeError(TrackingErrorCode::kNoReferenceFrame, "跟踪失败：参考关键帧为空");
  }
  if (input.features.empty()) {
    return makeError(TrackingErrorCode::kInvalidInput, "跟踪失败：当前帧没有任何特征点");
  }
  if (input.features.descriptors.rows != static_cast<int>(input.features.keyPoints.size())) {
    return makeError(TrackingErrorCode::kInvalidInput,
                     "跟踪失败：描述子行数与关键点数量不一致");
  }
  if (!utils::isRigidTransform(initialPose)) {
    return makeError(TrackingErrorCode::kInvalidInput, "跟踪失败：位姿初值不是刚体变换");
  }
  // 参考帧若记录了相机模型，必须与当前帧是同一台：混用两套内参时投影全部偏掉，
  // 而症状只是「内点很少」，极难回溯。
  if (input.reference->camera() != nullptr && input.reference->camera() != input.camera) {
    return makeError(TrackingErrorCode::kInvalidInput,
                     "跟踪失败：参考帧与当前帧的相机模型不是同一个实例");
  }
  return std::nullopt;
}

/// motion-only BA 阶段的一次输入（打包以满足 R-014）。
struct RefinementInput {
  /// 全部 3D-2D 对应。
  const std::vector<TrackedCorrespondence>* correspondences = nullptr;
  /// PnP 内点下标，用来挑出喂给 BA 的观测。
  const std::vector<int>* inlierIndices = nullptr;
  /// PnP 求出的位姿。
  utils::Mat4 initialPose = utils::identityTransform();
  /// 用 initialPose 重算出的内点数（与优化后同一口径，才可比）。
  std::size_t baselineInlierCount = 0;
  /// 内点判定的重投影阈值（像素）。
  double thresholdPixels = 0.0;
};

/// 位姿精化阶段的产物。
struct RefinementOutput {
  utils::Mat4 pose = utils::identityTransform();
  std::size_t inlierCount = 0;
  bool refined = false;
};

/**
 * @brief 用 PnP 内点做 motion-only BA，并用更严格的重投影统计决定是否采纳。
 *
 * BA 失败或让内点变少时保留 PnP 解：优化器在病态配置下（阻尼初值过大、
 * 观测近乎共面）可能把位姿推远，若无条件接受，跟踪会在本可成功的帧上无故丢失。
 */
[[nodiscard]] RefinementOutput refineTrackedPose(const optimization::Optimizer& optimizer,
                                                 const camera::Camera& camera,
                                                 const RefinementInput& input) {
  RefinementOutput output;
  output.pose = input.initialPose;
  output.inlierCount = input.baselineInlierCount;
  if (input.correspondences == nullptr || input.inlierIndices == nullptr) {
    return output;
  }

  std::vector<optimization::PoseObservation> observations;
  observations.reserve(input.inlierIndices->size());
  for (const int index : *input.inlierIndices) {
    if (index < 0 || static_cast<std::size_t>(index) >= input.correspondences->size()) {
      continue;
    }
    const TrackedCorrespondence& correspondence =
        (*input.correspondences)[static_cast<std::size_t>(index)];
    optimization::PoseObservation observation;
    observation.pointWorld = correspondence.pointWorld;
    observation.pixel = correspondence.pixel;
    observation.measuredDepthMeters = correspondence.measuredDepthMeters;
    observations.push_back(observation);
  }
  if (observations.empty()) {
    return output;
  }

  const optimization::PoseOutcome refined =
      optimizer.refinePose(camera, input.initialPose, observations);
  if (std::holds_alternative<optimization::OptimizationError>(refined)) {
    // BA 失败不改变跟踪结论：PnP 的解已经通过内点检验，保留它并记一条日志。
    spdlog::warn("Tracker: motion-only BA 失败，沿用 PnP 位姿：{}",
                 std::get<optimization::OptimizationError>(refined).describe());
    return output;
  }

  const utils::Mat4& refinedPose = std::get<utils::Mat4>(refined);
  const std::size_t refinedInliers =
      detail::countInliers(*input.correspondences, camera, refinedPose, input.thresholdPixels);
  if (refinedInliers >= output.inlierCount) {
    output.pose = refinedPose;
    output.inlierCount = refinedInliers;
    output.refined = true;
  }
  return output;
}

/// 把 BA 精化的结果写回跟踪结果（位姿、内点数、精化标记）。
void applyRefinement(const optimization::Optimizer& optimizer, const camera::Camera& camera,
                     const RefinementInput& input, TrackResult& result) {
  const RefinementOutput refined = refineTrackedPose(optimizer, camera, input);
  result.pose = refined.pose;
  result.inlierCount = refined.inlierCount;
  result.refined = refined.refined;
}

/**
 * @brief 当前帧相对参考关键帧的中位视差（度）。
 *
 * 逐点算「参考相机中心 → 点」与「当前相机中心 → 点」两条视线的夹角，取中位数。
 * 纯旋转时几乎为 0，相机真的横移了才会张开；用中位数而不是均值，是为了让少数
 * 远处点（夹角接近 0）不把整体拉平，也让少数错配点（夹角异常大）不把整体拉爆。
 *
 * 派生自视差角的定义（三角化的基线张角），不依赖任何位姿假设，因此可以直接用于
 * 关键帧插入判定。
 */
[[nodiscard]] double medianParallaxDegrees(const std::vector<TrackedCorrespondence>& correspondences,
                                           const utils::Mat4& referencePose,
                                           const utils::Mat4& pose) {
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

/// 用 Tracker 配置拼一份 PnP 请求（把配置字段搬到求解器入参）。
[[nodiscard]] detail::PnpRequest makePnpRequest(
    const TrackerConfig& config, const std::vector<TrackedCorrespondence>& correspondences,
    const camera::Camera& camera) {
  detail::PnpRequest request;
  request.correspondences = &correspondences;
  request.camera = &camera;
  request.reprojectionError = config.pnpReprojectionError;
  request.iterations = config.pnpIterations;
  request.confidence = config.pnpConfidence;
  return request;
}

/// 内点不足的错误，带上「第几阶段」以免和投影阶段混为一谈。
[[nodiscard]] TrackingError makeInlierError(const char* stage, std::size_t inlierCount,
                                            int minimum) {
  return makeError(TrackingErrorCode::kTooFewInliers,
                   std::string("跟踪失败：") + stage + "内点 " + std::to_string(inlierCount) +
                       " 个，低于下限 " + std::to_string(minimum));
}

}  // namespace

std::string TrackingError::describe() const { return message; }

Tracker::Tracker(TrackerConfig config)
    : Tracker(config, std::make_shared<optimization::G2oOptimizer>()) {}

Tracker::Tracker(TrackerConfig config, std::shared_ptr<const optimization::Optimizer> optimizer)
    : mConfig(config), mOptimizer(std::move(optimizer)) {
  if (!(mConfig.pnpReprojectionError > 0.0)) {
    throw std::invalid_argument("Tracker: pnpReprojectionError 必须为正");
  }
  if (mConfig.pnpIterations < 1) {
    throw std::invalid_argument("Tracker: pnpIterations 必须大于等于 1");
  }
  if (!(mConfig.pnpConfidence > 0.0) || !(mConfig.pnpConfidence < 1.0)) {
    throw std::invalid_argument("Tracker: pnpConfidence 必须落在 (0, 1)");
  }
  if (mConfig.minInliers < 1) {
    throw std::invalid_argument("Tracker: minInliers 必须大于等于 1");
  }
  if (!(mConfig.searchRadiusPixels > 0.0)) {
    throw std::invalid_argument("Tracker: searchRadiusPixels 必须为正");
  }
  if (mConfig.maxHammingDistance < 0) {
    throw std::invalid_argument("Tracker: maxHammingDistance 不能为负");
  }
  if (!(mConfig.matchRatioTest >= 0.0) || mConfig.matchRatioTest > 1.0) {
    throw std::invalid_argument("Tracker: matchRatioTest 必须落在 [0, 1]（0 表示关闭比值检验）");
  }
  if (!(mConfig.coarseSearchRadiusScale > 0.0)) {
    throw std::invalid_argument("Tracker: coarseSearchRadiusScale 必须为正");
  }
  if (mConfig.coarseMinLevel < 0) {
    throw std::invalid_argument("Tracker: coarseMinLevel 不能为负");
  }
}

Tracker::MatchingResult Tracker::collectCorrespondences(const TrackInput& input,
                                                        const map::KeyFrame& reference,
                                                        const camera::Camera& camera,
                                                        const utils::Mat4& initialPose) const {
  MatchingResult result;
  const std::vector<detail::CandidateMapPoint> candidates = detail::collectCandidateMapPoints(
      detail::LocalMapRequest{&reference, input.map, input.localMapKeyFrames});
  result.candidateCount = candidates.size();
  result.correspondences.reserve(candidates.size());

  detail::MatchContext context;
  context.features = &input.features;
  context.radiusSquared = mConfig.searchRadiusPixels * mConfig.searchRadiusPixels;
  context.maxDistance = mConfig.maxHammingDistance;

  // 粗匹配上下文：半径放大、只筛高层特征。关掉金字塔匹配时它不被使用，
  // 但仍按「与细匹配相同」构造，避免把「关掉开关」变成另一条未测过的路径。
  detail::PyramidMatchContext pyramid;
  pyramid.fine = context;
  pyramid.coarse = context;
  if (mConfig.pyramidMatchEnabled) {
    const double coarseRadius = mConfig.searchRadiusPixels * mConfig.coarseSearchRadiusScale;
    pyramid.coarse.radiusSquared = coarseRadius * coarseRadius;
    pyramid.coarse.minLevel = mConfig.coarseMinLevel;
  }

  // 阶段一：每个候选点各自提一个「最近邻 + 次近邻」，过不了比值检验的直接丢。
  //
  // 为什么分两阶段而不是边找边占：按候选顺序抢占时，先遍历到的地图点（参考帧
  // 顺序）会赢过描述子明显更接近的那个，同一个点在不同帧里可能配到不同特征，
  // 位姿就跟着抖。分量两阶段之后，占用由「描述子距离」统一裁决，与遍历顺序无关。
  struct Proposal {
    std::size_t candidateIndex = 0;
    std::size_t featureIndex = 0;
    int distance = 0;
  };
  std::vector<Proposal> proposals;
  proposals.reserve(candidates.size());
  for (std::size_t candidateIndex = 0; candidateIndex < candidates.size(); ++candidateIndex) {
    const detail::CandidateMapPoint& candidate = candidates[candidateIndex];
    const map::KeyFrame& descriptorFrame = *candidate.descriptorFrame;
    const cv::Mat& descriptors = descriptorFrame.features().descriptors;
    if (static_cast<int>(candidate.featureIndex) >= descriptors.rows) {
      ++result.skippedProjection;
      continue;
    }

    const std::optional<Eigen::Vector2d> projected =
        detail::projectWorldPoint(camera, initialPose, candidate.point->position());
    if (!projected.has_value() || !camera.isInsideImage(*projected)) {
      ++result.skippedProjection;
      continue;
    }
    // 分母只数「参考帧自己的点」：邻居帧的点本帧未必看得见，混进来会让比例失真。
    if (candidate.descriptorFrame == &reference) {
      ++result.referenceVisibleCount;
    }

    const std::optional<detail::RadiusMatch> match = detail::findPyramidMatch(
        pyramid, descriptors.row(static_cast<int>(candidate.featureIndex)), *projected);
    if (!match.has_value()) {
      ++result.skippedMatch;
      continue;
    }
    // 比值检验：最近邻不够明显地优于次近邻，说明这一块纹理里有多个长得一样的
    // 候选，选谁都可能是错的。丢掉它比让一个假约束进 PnP 更划算。
    if (!detail::passesRatioTest(*match, mConfig.matchRatioTest)) {
      ++result.rejectedByRatio;
      continue;
    }
    proposals.push_back(Proposal{candidateIndex, match->index, match->bestDistance});
  }

  // 阶段二：按描述子距离升序分配特征。距离近的先占，后来的发现特征已被占用就让位。
  std::stable_sort(proposals.begin(), proposals.end(), [](const Proposal& lhs, const Proposal& rhs) {
    return lhs.distance < rhs.distance;
  });
  std::vector<unsigned char> used(input.features.keyPoints.size(), 0);
  // 深度门要用「相机系下的预测深度」，也就是把世界点乘上 T_camera_world，
  // 取结果的 z 分量。初值位姿只算一次逆，别在循环里反复 invert。
  const detail::DepthGateConfig depthGate{mConfig.depthGateAbsoluteMeters,
                                         mConfig.depthGateRelative,
                                         mConfig.depthGateRadiusPixels};
  const bool hasDepthImage = input.depthMeters != nullptr && !input.depthMeters->empty();
  const bool useDepthGate = mConfig.depthGateEnabled && hasDepthImage;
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
      measured = detail::robustDepthAt(*input.depthMeters, pixel, depthGate.radiusPixels);
    }
    if (useDepthGate && measured.has_value()) {
      // 第三道筛子：重投影只能约束两个自由度，错配可以既像又投得准；实测深度
      // 是第三个自由度，两者不符说明这条对应在三维上不可能成立。
      const Eigen::Vector3d inCamera =
          utils::rotationOf(worldToCamera) * pointWorld + utils::translationOf(worldToCamera);
      if (!detail::depthAgrees(*measured, inCamera.z(), depthGate)) {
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

  return result;
}

TrackOutcome Tracker::track(const TrackInput& input) const {
  return track(input, input.initialPose);
}

TrackOutcome Tracker::track(const TrackInput& input, const utils::Mat4& initialPose) const {
  if (const std::optional<TrackingError> invalid = validateInput(input, initialPose)) {
    return *invalid;
  }
  const camera::Camera& camera = *input.camera;

  const MatchingResult matching =
      collectCorrespondences(input, *input.reference, camera, initialPose);
  if (matching.correspondences.size() < detail::kMinimumPnpPoints) {
    return makeError(TrackingErrorCode::kTooFewProjected,
                     "跟踪失败：可用 3D-2D 对应仅 " +
                         std::to_string(matching.correspondences.size()) + " 个，低于 PnP 下限 " +
                         std::to_string(detail::kMinimumPnpPoints));
  }

  std::vector<int> pnpInliers;
  const std::optional<utils::Mat4> pnpPose = detail::solvePnpPose(
      makePnpRequest(mConfig, matching.correspondences, camera), pnpInliers);
  if (!pnpPose.has_value()) {
    return makeError(TrackingErrorCode::kPnpFailure,
                     "跟踪失败：solvePnPRansac 未能求出解（对应 " +
                         std::to_string(matching.correspondences.size()) + " 个）");
  }

  TrackResult result;
  result.pose = *pnpPose;
  result.correspondenceCount = matching.correspondences.size();
  result.candidateCount = matching.candidateCount;
  result.referenceVisibleCount = matching.referenceVisibleCount;
  result.skippedProjection = matching.skippedProjection;
  result.skippedMatch = matching.skippedMatch;
  result.rejectedByRatio = matching.rejectedByRatio;
  result.droppedConflict = matching.droppedConflict;
  result.rejectedByDepth = matching.rejectedByDepth;

  // 内点用「最终位姿 + 重投影阈值」统一重算，而不是直接用 RANSAC 给出的计数：
  // RANSAC 的内点集是在若干候选模型里挑出的最优模型上统计的，与最终位姿
  // （尤其 BA 之后）不是同一口径。两个口径混着比，会把「BA 让内点变多」
  // 判成「变少」，于是精化结果被无谓地丢弃。
  const std::size_t pnpInlierCount =
      detail::countInliers(matching.correspondences, camera, *pnpPose, mConfig.pnpReprojectionError);
  result.inlierCount = pnpInlierCount;

  // 早退：内点已经不够，再跑 BA 只是把噪声拟合得更平滑，不会救回这一帧。
  if (result.inlierCount < static_cast<std::size_t>(mConfig.minInliers)) {
    return makeInlierError("PnP ", result.inlierCount, mConfig.minInliers);
  }

  if (mConfig.refineWithBa && mOptimizer != nullptr) {
    RefinementInput refinement;
    refinement.correspondences = &matching.correspondences;
    refinement.inlierIndices = &pnpInliers;
    refinement.initialPose = *pnpPose;
    refinement.baselineInlierCount = pnpInlierCount;
    refinement.thresholdPixels = mConfig.pnpReprojectionError;
    applyRefinement(*mOptimizer, camera, refinement, result);
  }

  if (result.inlierCount < static_cast<std::size_t>(mConfig.minInliers)) {
    return makeInlierError("最终", result.inlierCount, mConfig.minInliers);
  }

  // 视差用**最终位姿**算：BA 前后能差出零点几度，而 2° 闸门就卡在这个量级上。
  // 以参考关键帧位姿为基线，与本帧位姿张成的夹角即三角化可用的基线张角。
  result.medianParallaxDeg =
      medianParallaxDegrees(matching.correspondences, input.reference->pose(), result.pose);
  return result;
}

}  // namespace sfc_slam::tracking
