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

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera/camera.h"
#include "optimization/g2o_optimizer.h"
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
[[nodiscard]] std::optional<TrackingError> validateInput(const TrackInput& input) {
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
  if (!utils::isRigidTransform(input.initialPose)) {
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
    observations.push_back(
        optimization::PoseObservation{correspondence.pointWorld, correspondence.pixel});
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

/// 用 Tracker 配置拼一份 PnP 请求（把配置字段搬到求解器入参）。
[[nodiscard]] detail::PnpRequest makePnpRequest(
    const TrackerConfig& config, const std::vector<TrackedCorrespondence>& correspondences,
    const camera::Camera& camera, const utils::Mat4& initialPose) {
  detail::PnpRequest request;
  request.correspondences = &correspondences;
  request.camera = &camera;
  request.initialPose = initialPose;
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
}

Tracker::MatchingResult Tracker::collectCorrespondences(const TrackInput& input,
                                                        const map::KeyFrame& reference,
                                                        const camera::Camera& camera) const {
  MatchingResult result;
  const std::vector<const map::MapPoint*> mapPoints = reference.observedMapPoints();
  result.correspondences.reserve(mapPoints.size());

  const cv::Mat& referenceDescriptors = reference.features().descriptors;
  std::vector<unsigned char> used(input.features.keyPoints.size(), 0);
  detail::MatchContext context;
  context.features = &input.features;
  context.used = &used;
  context.radiusSquared = mConfig.searchRadiusPixels * mConfig.searchRadiusPixels;
  context.maxDistance = mConfig.maxHammingDistance;

  for (const map::MapPoint* mapPoint : mapPoints) {
    if (mapPoint == nullptr || mapPoint->isBad()) {
      continue;
    }
    // 参考帧里「哪个特征看到了这个点」——它同时也是该点描述子的来源。
    const std::optional<std::size_t> referenceIndex = reference.featureIndexOf(mapPoint);
    if (!referenceIndex.has_value() ||
        static_cast<int>(*referenceIndex) >= referenceDescriptors.rows) {
      ++result.skippedProjection;
      continue;
    }

    const std::optional<Eigen::Vector2d> projected =
        detail::projectWorldPoint(camera, input.initialPose, mapPoint->position());
    if (!projected.has_value() || !camera.isInsideImage(*projected)) {
      ++result.skippedProjection;
      continue;
    }

    const std::optional<std::size_t> matched = detail::matchWithinRadius(
        context, referenceDescriptors.row(static_cast<int>(*referenceIndex)), *projected);
    if (!matched.has_value()) {
      ++result.skippedMatch;
      continue;
    }

    used[*matched] = 1;
    TrackedCorrespondence correspondence;
    correspondence.pointWorld = mapPoint->position();
    correspondence.featureIndex = *matched;
    correspondence.pixel = input.features.keyPoints[*matched].pixel;
    result.correspondences.push_back(correspondence);
  }

  return result;
}

TrackOutcome Tracker::track(const TrackInput& input) const {
  if (const std::optional<TrackingError> invalid = validateInput(input)) {
    return *invalid;
  }
  const camera::Camera& camera = *input.camera;

  const MatchingResult matching = collectCorrespondences(input, *input.reference, camera);
  if (matching.correspondences.size() < detail::kMinimumPnpPoints) {
    return makeError(TrackingErrorCode::kTooFewProjected,
                     "跟踪失败：可用 3D-2D 对应仅 " +
                         std::to_string(matching.correspondences.size()) + " 个，低于 PnP 下限 " +
                         std::to_string(detail::kMinimumPnpPoints));
  }

  std::vector<int> pnpInliers;
  const std::optional<utils::Mat4> pnpPose = detail::solvePnpPose(
      makePnpRequest(mConfig, matching.correspondences, camera, input.initialPose), pnpInliers);
  if (!pnpPose.has_value()) {
    return makeError(TrackingErrorCode::kPnpFailure,
                     "跟踪失败：solvePnPRansac 未能求出解（对应 " +
                         std::to_string(matching.correspondences.size()) + " 个）");
  }

  TrackResult result;
  result.pose = *pnpPose;
  result.correspondenceCount = matching.correspondences.size();
  result.skippedProjection = matching.skippedProjection;
  result.skippedMatch = matching.skippedMatch;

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
  return result;
}

}  // namespace sfc_slam::tracking
