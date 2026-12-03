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
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera/camera.h"
#include "optimization/g2o_optimizer.h"
#include "tracking/line_matching.h"
#include "tracking/line_pose_refinement.h"
#include "tracking/matching.h"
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
  /// 可选的软先验（常速预测位姿）；空表示不约束。
  std::optional<optimization::PosePrior> prior;
};

/// 位姿精化阶段的产物。
struct RefinementOutput {
  utils::Mat4 pose = utils::identityTransform();
  std::size_t inlierCount = 0;
  bool refined = false;
  /**
   * @brief 精化被采纳时的逐条内点标记（与 `correspondences` 同序同长）。
   *
   * 只在 `refined` 为真时有效：未采纳时内点集仍是调用方手上那一份，再复制一遍
   * 只会多一次分配。空向量即「没有新标记，沿用旧的」。
   */
  std::vector<std::uint8_t> inlierMask;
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
      optimizer.refinePose(camera, input.initialPose, observations, input.prior);
  if (std::holds_alternative<optimization::OptimizationError>(refined)) {
    // BA 失败不改变跟踪结论：PnP 的解已经通过内点检验，保留它并记一条日志。
    spdlog::warn("Tracker: motion-only BA 失败，沿用 PnP 位姿：{}",
                 std::get<optimization::OptimizationError>(refined).describe());
    return output;
  }

  const utils::Mat4& refinedPose = std::get<utils::Mat4>(refined);
  std::vector<std::uint8_t> refinedMask;
  const std::size_t refinedInliers =
      detail::countInliersWithMask(*input.correspondences, camera, refinedPose,
                                   input.thresholdPixels, &refinedMask);
  if (refinedInliers >= output.inlierCount) {
    output.pose = refinedPose;
    output.inlierCount = refinedInliers;
    output.refined = true;
    output.inlierMask = std::move(refinedMask);
  }
  return output;
}

/// 把 BA 精化的结果写回跟踪结果（位姿、内点数、逐条内点标记、精化标记）。
void applyRefinement(const optimization::Optimizer& optimizer, const camera::Camera& camera,
                     const RefinementInput& input, TrackResult& result) {
  RefinementOutput refined = refineTrackedPose(optimizer, camera, input);
  result.pose = refined.pose;
  result.inlierCount = refined.inlierCount;
  result.refined = refined.refined;
  // 未采纳时 refined.inlierMask 为空，此时保留 PnP 阶段那一份——它描述的就是
  // 「当前这个位姿下谁是内点」，与刚写回的 inlierCount 仍然同口径。
  if (refined.refined) {
    result.inlierMask = std::move(refined.inlierMask);
  }
}

/**
 * @brief 线通道的配置检查：这条通道要么完整可用，要么整条跳过。
 *
 * 拆出来是为了让 `track()` 的主流程保持可读：线通道有六项前置条件（开关、
 * 参考线段、当前线段、相机、最小条数），全挤在流程里会把「点法求解」这条
 * 主线淹掉。
 */
[[nodiscard]] bool lineChannelUsable(const TrackInput& input, const TrackerConfig& config) {
  if (!config.lineRefinementEnabled) {
    return false;
  }
  if (input.referenceLines == nullptr || input.referenceLines->empty()) {
    return false;
  }
  if (input.currentSegments == nullptr || input.currentSegments->empty()) {
    return false;
  }
  return input.reference != nullptr && input.camera != nullptr;
}

/**
 * @brief 跑一次线方向精化，并把结果按「内点数不下降」的既定口径决定是否采纳。
 *
 * 与 motion-only BA 共用同一条采纳规则（`src/tracking/tracker.cpp` 的
 * `refineTrackedPose`）：精化只有在「用最终位姿重算的重投影内点数没有下降」
 * 时才写回。理由相同——线方向约束的是旋转，而旋转的小幅修正可能让某些点的
 * 重投影刚好越过阈值；不设这条闸门，线通道会以「看起来更平滑」的代价悄悄
 * 拉低点的内点数。
 *
 * 采纳后内点数按 `correspondences` 重算，与 PnP/BA 的口径完全一致。
 */
void applyLineRefinement(const TrackInput& input, const TrackerConfig& config,
                         const std::vector<TrackedCorrespondence>& correspondences,
                         TrackResult& result) {
  const LineMatchResult matching =
      matchLines(*input.camera, result.pose, *input.referenceLines, *input.currentSegments);
  result.lineMatches = matching.matches.size();
  result.lineSkippedProjection = matching.skippedProjection;
  result.lineRejectedDirection = matching.rejectedDirection;
  result.lineRejectedDistance = matching.rejectedDistance;
  if (matching.matches.size() < config.lineRefinementMinLines) {
    // 少数几条线撑不起 6 自由度：正规方程沿「线方向张成的子空间」之外几乎奇异，
    // 解出来的位姿可能在任何方向上漂。这里直接放弃，而不是让 LM 去拟合噪声。
    return;
  }

  LineRefinementConfig lineConfig;
  lineConfig.maxIterations = config.lineRefinementIterations;
  lineConfig.huberDeltaPixels = config.lineHuberDeltaPixels;
  lineConfig.minLines = config.lineRefinementMinLines;
  const std::vector<LineDirectionCorrespondence> built =
      buildLineCorrespondences(*input.referenceLines, *input.currentSegments, matching.matches);
  // 整体权重缩放：线约束的信噪比低于点约束（端点深度偏 3.8% ⇒ 2 m 处偏 7.6 cm）。
  std::vector<LineDirectionCorrespondence> lineCorrespondences = built;
  for (LineDirectionCorrespondence& correspondence : lineCorrespondences) {
    correspondence.weight *= config.lineWeightScale;
  }
  const std::optional<LineRefinementResult> refined =
      refinePoseWithLines(*input.camera, result.pose, lineCorrespondences, lineConfig);
  if (!refined.has_value()) {
    return;
  }

  std::vector<std::uint8_t> refinedMask;
  const std::size_t refinedInliers =
      detail::countInliersWithMask(correspondences, *input.camera, refined->pose,
                                   config.pnpReprojectionError, &refinedMask);
  result.lineInitialCost = refined->initialCost;
  result.lineFinalCost = refined->finalCost;
  result.lineRefinedInliers = refinedInliers;
  if (refinedInliers < result.inlierCount) {
    return;
  }
  result.pose = refined->pose;
  result.inlierCount = refinedInliers;
  result.lineRefined = true;
  result.inlierMask = std::move(refinedMask);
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
  if (!(mConfig.motionPriorTranslationSigmaMeters > 0.0)) {
    throw std::invalid_argument("Tracker: motionPriorTranslationSigmaMeters 必须为正");
  }
  if (!(mConfig.motionPriorRotationSigmaDeg > 0.0)) {
    throw std::invalid_argument("Tracker: motionPriorRotationSigmaDeg 必须为正");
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
  if (mConfig.lineRefinementMinLines < 1) {
    throw std::invalid_argument("Tracker: lineRefinementMinLines 必须大于等于 1");
  }
  if (!(mConfig.lineHuberDeltaPixels > 0.0)) {
    throw std::invalid_argument("Tracker: lineHuberDeltaPixels 必须为正");
  }
  if (!(mConfig.lineWeightScale > 0.0)) {
    throw std::invalid_argument("Tracker: lineWeightScale 必须为正（0 用开关关闭线通道）");
  }
  if (mConfig.lineRefinementIterations < 1) {
    throw std::invalid_argument("Tracker: lineRefinementIterations 必须大于等于 1");
  }
}

TrackOutcome Tracker::track(const TrackInput& input) const {
  return track(input, input.initialPose);
}

TrackOutcome Tracker::track(const TrackInput& input, const utils::Mat4& initialPose) const {
  if (const std::optional<TrackingError> invalid = validateInput(input, initialPose)) {
    return *invalid;
  }
  const camera::Camera& camera = *input.camera;

  // 子段计时的三个断点。放在这里而不是包在 `ScopedStageTimer` 里：tracking 模块
  // 不能依赖 system 模块（分层），而且这三个数是本帧结果的一部分，要跟着
  // `TrackResult` 一起上交，而不是累加进某个全局累加器。
  const auto clockMatchStart = std::chrono::steady_clock::now();
  const detail::MatchingResult matching =
      detail::collectCorrespondences(mConfig, input, *input.reference, camera, initialPose);
  const auto clockMatchEnd = std::chrono::steady_clock::now();
  if (matching.correspondences.size() < detail::kMinimumPnpPoints) {
    return makeError(TrackingErrorCode::kTooFewProjected,
                     "跟踪失败：可用 3D-2D 对应仅 " +
                         std::to_string(matching.correspondences.size()) + " 个，低于 PnP 下限 " +
                         std::to_string(detail::kMinimumPnpPoints));
  }

  std::vector<int> pnpInliers;
  const auto clockSolveStart = std::chrono::steady_clock::now();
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
  result.skippedFewObservations = matching.skippedFewObservations;
  result.skippedFarPoints = matching.skippedFarPoints;
  // tie-break 历史的快照：交给会话层保存，下一帧原样带回来（跟踪器无状态）。
  result.matchedPointIds = detail::matchedPointIds(matching.correspondences);
  // 逐条对应（含实测深度）交给上层做深度回灌；这里 move 掉，避免每帧多拷一份。

  // 内点用「最终位姿 + 重投影阈值」统一重算，而不是直接用 RANSAC 给出的计数：
  // RANSAC 的内点集是在若干候选模型里挑出的最优模型上统计的，与最终位姿
  // （尤其 BA 之后）不是同一口径。两个口径混着比，会把「BA 让内点变多」
  // 判成「变少」，于是精化结果被无谓地丢弃。
  const std::size_t pnpInlierCount = detail::countInliersWithMask(
      matching.correspondences, camera, *pnpPose, mConfig.pnpReprojectionError,
      &result.inlierMask);
  result.inlierCount = pnpInlierCount;
  const auto clockSolveEnd = std::chrono::steady_clock::now();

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
    // 只有初值确实来自恒速预测时才拴先验：兜底初值（上一帧 / 参考帧位姿）在
    // 相机真的移动时是错的，拴上去会把位姿拖住（见 TrackInput::initialPoseIsPrediction）。
    if (mConfig.motionPriorEnabled && input.initialPoseIsPrediction) {
      optimization::PosePrior prior;
      prior.pose = input.initialPose;
      prior.translationSigmaMeters = mConfig.motionPriorTranslationSigmaMeters;
      prior.rotationSigmaDeg = mConfig.motionPriorRotationSigmaDeg;
      refinement.prior = prior;
    }
    applyRefinement(*mOptimizer, camera, refinement, result);
  }

  if (result.inlierCount < static_cast<std::size_t>(mConfig.minInliers)) {
    return makeInlierError("最终", result.inlierCount, mConfig.minInliers);
  }

  // 线通道排在这之后：它只能修正旋转，而旋转的前提是「这一帧已经被点法认下来」。
  // 放在 PnP/BA 之前会让线去救一个连对应都凑不齐的帧，那是拿几何约束去猜。
  if (lineChannelUsable(input, mConfig)) {
    applyLineRefinement(input, mConfig, matching.correspondences, result);
  }

  // refine 段收口：BA 与线精化都算「精化」，两者都没跑时这段接近 0。
  const auto clockRefineEnd = std::chrono::steady_clock::now();
  const auto millisBetween = [](std::chrono::steady_clock::time_point from,
                                std::chrono::steady_clock::time_point to) {
    return std::chrono::duration<double, std::milli>(to - from).count();
  };
  // map 段整体落在 match 段的区间内，所以要从 match 里扣掉，否则两段之和会超过
  // `trackMillis`，读表的人会以为哪里漏了时间。
  result.timings.mapMillis = matching.timingMapMillis;
  result.timings.matchMillis =
      millisBetween(clockMatchStart, clockMatchEnd) - result.timings.mapMillis;
  result.timings.solveMillis = millisBetween(clockSolveStart, clockSolveEnd);
  result.timings.refineMillis = millisBetween(clockSolveEnd, clockRefineEnd);

  // 视差用**最终位姿**算：BA 前后能差出零点几度，而 2° 闸门就卡在这个量级上。
  // 以参考关键帧位姿为基线，与本帧位姿张成的夹角即三角化可用的基线张角。
  result.medianParallaxDeg =
      detail::medianParallaxDegrees(matching.correspondences, input.reference->pose(), result.pose);
  // 逐条对应（含实测深度）交给上层做深度回灌。放在最后 move：前面几段（内点重算、
  // 位姿精化、线精化、视差）都还要读它。
  result.correspondences = std::move(matching.correspondences);
  return result;
}

}  // namespace sfc_slam::tracking
