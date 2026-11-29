/**
 * @file local_mapper.cpp
 * @brief 局部建图（三角化部分）的实现。
 *
 * ## RGB-D 的取巧之处，以及为什么仍然做三角化
 * 新关键帧自带深度，所以候选特征的三维位置可以直接量出来。这让匹配从
 * 「全图找最近邻」缩成「在预测像素附近找」：先按深度把点投到共视帧，
 * 再在小窗口里比描述子。窗口一收，误匹配立刻少一个量级。
 *
 * 但点的最终位置**不用**实测深度，而用两视角三角化的解：实测深度在
 * 深度边缘、反光、远处薄结构上会整段跳变，直接拿来建点会把地图点撒成
 * 一层面粉；三角化用两条独立射线的交点，错得比单帧深度更「讲道理」。
 * 实测深度在这里的角色是**校验**——解出来的深度和它差太远就说明这次
 * 匹配是错的，弃掉。
 */

#include "mapping/local_mapper.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "camera/camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_match.h"
#include "mapping/triangulation.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {

namespace {

constexpr int kExpectedDepthType = CV_32FC1;

/// 米制深度图在某像素上的值；无深度、越界或非有限时返回 nullopt。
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

/// 世界点投到某位姿下的像素；不在相机前方或出图时返回 nullopt。
std::optional<Eigen::Vector2d> projectToPixel(const camera::Camera& camera,
                                              const utils::Mat4& pose,
                                              const Eigen::Vector3d& pointWorld) {
  const Eigen::Vector3d pointCamera =
      utils::rotationOf(pose).transpose() * (pointWorld - utils::translationOf(pose));
  return camera.project(pointCamera);
}

/// 三角化成功后的中间结果（尚未写入地图）。
struct FeatureTriangulation {
  Eigen::Vector3d positionWorld = Eigen::Vector3d::Zero();
  std::uint64_t partnerKeyFrameId = 0;
  std::size_t partnerFeatureIndex = 0;
  double parallaxDegrees = 0.0;
};

/// 三角化失败的分类，用于统计。
enum class FailureKind { kNoSeed, kNoMatch, kGeometry, kUnprojection };

/// 一次尝试的结果：要么给出三角化点，要么给出失败类别。
struct AttemptResult {
  std::optional<FeatureTriangulation> triangulated;
  FailureKind failure = FailureKind::kNoMatch;
};

/// 一个特征与一个伙伴帧的所有只读上下文。
struct PartnerContext {
  const LocalMapperConfig* config = nullptr;
  const map::KeyFrame* primary = nullptr;
  const map::KeyFrame* partner = nullptr;
  const std::vector<bool>* partnerMapped = nullptr;
};

/// 三角化失败原因归类：反投影/无穷远归一类，几何校验归另一类。
FailureKind classifyRejection(TriangulationRejection rejection) {
  switch (rejection) {
    case TriangulationRejection::kUnprojectionFailed:
    case TriangulationRejection::kPointAtInfinity:
      return FailureKind::kUnprojection;
    case TriangulationRejection::kTooSmallParallax:
    case TriangulationRejection::kDepthOutOfRange:
    case TriangulationRejection::kReprojectionErrorTooLarge:
    case TriangulationRejection::kMeasuredDepthMismatch:
      return FailureKind::kGeometry;
  }
  return FailureKind::kGeometry;
}

/// 用主帧该特征的实测深度构造世界坐标种子点。
std::optional<Eigen::Vector3d> seedWorldPoint(const map::KeyFrame& primary,
                                              std::size_t featureIndex, double depth) {
  const auto& keyPoint = primary.features().keyPoints[featureIndex];
  const Eigen::Vector3d pointCamera = keyPoint.bearing * depth;
  return utils::rotationOf(primary.pose()) * pointCamera + utils::translationOf(primary.pose());
}

/// 组装一个视角的观测（含深度，若该像素有有效深度）。
ViewObservation makeView(const map::KeyFrame& keyFrame, const camera::Camera& camera,
                         const Eigen::Vector2d& pixel) {
  ViewObservation view;
  view.pose = keyFrame.pose();
  view.camera = &camera;
  view.pixel = pixel;
  view.measuredDepthMeters = depthAtPixel(keyFrame.depthMeters(), pixel);
  return view;
}

/// 与单个伙伴帧做一次三角化尝试。
AttemptResult attemptWithPartner(const PartnerContext& context, std::size_t featureIndex) {
  AttemptResult attempt;
  const map::KeyFrame& primary = *context.primary;
  const map::KeyFrame& partner = *context.partner;
  const camera::Camera* primaryCamera = primary.camera();
  const camera::Camera* partnerCamera = partner.camera();
  if (primaryCamera == nullptr || partnerCamera == nullptr) {
    attempt.failure = FailureKind::kUnprojection;
    return attempt;
  }
  const auto& features = primary.features();
  if (featureIndex >= features.keyPoints.size() ||
      features.descriptors.rows != static_cast<int>(features.keyPoints.size())) {
    attempt.failure = FailureKind::kUnprojection;
    return attempt;
  }

  const auto& keyPoint = features.keyPoints[featureIndex];
  const auto primaryDepth = depthAtPixel(primary.depthMeters(), keyPoint.pixel);
  if (!primaryDepth.has_value()) {
    attempt.failure = FailureKind::kNoSeed;
    return attempt;
  }
  const auto seed = seedWorldPoint(primary, featureIndex, *primaryDepth);
  if (!seed.has_value()) {
    attempt.failure = FailureKind::kNoSeed;
    return attempt;
  }
  const auto predicted = projectToPixel(*partnerCamera, partner.pose(), *seed);
  if (!predicted.has_value()) {
    attempt.failure = FailureKind::kNoMatch;
    return attempt;
  }

  detail::MatchSearch search;
  search.partnerFeatures = &partner.features();
  search.partnerMapped = context.partnerMapped;
  search.predicted = *predicted;
  search.radiusSquared = context.config->searchRadiusPixels * context.config->searchRadiusPixels;
  search.maxDistance = context.config->maxHammingDistance;
  search.nnRatio = context.config->nnRatio;
  const auto match =
      detail::findMatchNear(features.descriptors.row(static_cast<int>(featureIndex)), search);
  if (!match.has_value()) {
    attempt.failure = FailureKind::kNoMatch;
    return attempt;
  }

  const ViewObservation primaryView = makeView(primary, *primaryCamera, keyPoint.pixel);
  const Eigen::Vector2d partnerPixel = partner.features().keyPoints[match->featureIndex].pixel;
  const ViewObservation partnerView = makeView(partner, *partnerCamera, partnerPixel);

  const TriangulationOutcome outcome =
      triangulatePoint(primaryView, partnerView, context.config->triangulation);
  if (const auto* reason = std::get_if<TriangulationRejection>(&outcome)) {
    attempt.failure = classifyRejection(*reason);
    return attempt;
  }

  const auto& result = std::get<TriangulationResult>(outcome);
  FeatureTriangulation triangulated;
  triangulated.positionWorld = result.positionWorld;
  triangulated.partnerKeyFrameId = partner.id();
  triangulated.partnerFeatureIndex = match->featureIndex;
  triangulated.parallaxDegrees = result.parallaxDegrees;
  attempt.triangulated = triangulated;
  return attempt;
}

/// 取共视邻域快照：三角化途中地图会新增点，边遍历边查会让结果依赖遍历顺序。
void collectPartners(const map::Map& map, const map::KeyFrame& keyFrame,
                     const LocalMapperConfig& config, std::vector<map::KeyFrame*>& partners,
                     std::vector<std::vector<bool>>& partnerMapped) {
  for (const map::KeyFrame* neighbor :
       map.bestCovisibilityKeyFrames(&keyFrame, config.maxCovisibleKeyFrames)) {
    map::KeyFrame* writable = map.keyFrame(neighbor->id());
    if (writable == nullptr || writable->camera() == nullptr) {
      continue;
    }
    partners.push_back(writable);
    partnerMapped.push_back(detail::mappedFeatureMask(*writable));
  }
}

/// 把一个成功的三角化写进地图，并记入统计。
void commitPoint(map::Map& map, map::KeyFrame& keyFrame, std::size_t featureIndex,
                 const FeatureTriangulation& triangulated, map::KeyFrame& partner,
                 TriangulationSummary& summary) {
  map::MapPoint* mapPoint = map.addMapPoint(triangulated.positionWorld);
  if (mapPoint == nullptr) {
    return;
  }
  map.addObservation(&keyFrame, mapPoint, featureIndex);
  map.addObservation(&partner, mapPoint, triangulated.partnerFeatureIndex);
  TriangulatedPoint created;
  created.mapPoint = mapPoint;
  created.featureIndex = featureIndex;
  created.partnerKeyFrameId = triangulated.partnerKeyFrameId;
  created.partnerFeatureIndex = triangulated.partnerFeatureIndex;
  created.parallaxDegrees = triangulated.parallaxDegrees;
  summary.created.push_back(created);
}

/// 按失败类别计数。
void recordFailure(TriangulationSummary& summary, FailureKind failure) {
  switch (failure) {
    case FailureKind::kNoSeed:
      ++summary.skippedWithoutDepth;
      return;
    case FailureKind::kNoMatch:
      ++summary.skippedWithoutMatch;
      return;
    case FailureKind::kGeometry:
      ++summary.rejectedByGeometry;
      return;
    case FailureKind::kUnprojection:
      ++summary.rejectedByUnprojection;
      return;
  }
}

}  // namespace

std::string validateLocalMapperConfig(const LocalMapperConfig& config) {
  if (config.maxCovisibleKeyFrames == 0) {
    return "maxCovisibleKeyFrames 必须大于 0";
  }
  if (!std::isfinite(config.searchRadiusPixels) || !(config.searchRadiusPixels > 0.0)) {
    return "searchRadiusPixels 必须是正数";
  }
  if (config.maxHammingDistance < 0) {
    return "maxHammingDistance 必须是非负数";
  }
  if (!std::isfinite(config.nnRatio) || !(config.nnRatio > 0.0) || !(config.nnRatio <= 1.0)) {
    return "nnRatio 必须落在 (0, 1]";
  }
  return validateTriangulationConfig(config.triangulation);
}

LocalMapper::LocalMapper(LocalMapperConfig config) : mConfig(config) {
  const std::string reason = validateLocalMapperConfig(mConfig);
  if (!reason.empty()) {
    throw std::invalid_argument("LocalMapper: " + reason);
  }
}

TriangulationSummary LocalMapper::triangulateNewPoints(map::Map& map,
                                                       map::KeyFrame& keyFrame) const {
  TriangulationSummary summary;
  if (keyFrame.camera() == nullptr || keyFrame.features().empty()) {
    return summary;
  }

  std::vector<map::KeyFrame*> partners;
  std::vector<std::vector<bool>> partnerMapped;
  collectPartners(map, keyFrame, mConfig, partners, partnerMapped);
  if (partners.empty()) {
    return summary;
  }

  const std::vector<bool> primaryMapped = detail::mappedFeatureMask(keyFrame);
  summary.skippedAlreadyMapped =
      static_cast<std::size_t>(std::count(primaryMapped.begin(), primaryMapped.end(), true));
  const std::size_t total = primaryMapped.size();
  summary.candidateFeatures = total - summary.skippedAlreadyMapped;

  for (std::size_t featureIndex = 0; featureIndex < total; ++featureIndex) {
    if (primaryMapped[featureIndex]) {
      continue;
    }

    // 任一伙伴帧成功就停：第一个成功说明该点已被两条独立射线确认，
    // 再试其它伙伴只会得到同一个点，还可能因为重复观测把共视权重虚增。
    FailureKind firstFailure = FailureKind::kNoMatch;
    bool committed = false;
    for (std::size_t partnerIndex = 0; partnerIndex < partners.size(); ++partnerIndex) {
      PartnerContext context;
      context.config = &mConfig;
      context.primary = &keyFrame;
      context.partner = partners[partnerIndex];
      context.partnerMapped = &partnerMapped[partnerIndex];

      const AttemptResult attempt = attemptWithPartner(context, featureIndex);
      if (!attempt.triangulated.has_value()) {
        // 记第一个伙伴帧的失败原因：它是共视最强的那个，病因比最后一个更有诊断价值。
        if (partnerIndex == 0) {
          firstFailure = attempt.failure;
        }
        continue;
      }
      commitPoint(map, keyFrame, featureIndex, *attempt.triangulated, *partners[partnerIndex],
                  summary);
      committed = true;
      break;
    }
    if (!committed) {
      recordFailure(summary, firstFailure);
    }
  }

  if (!summary.created.empty()) {
    spdlog::debug("LocalMapper: 关键帧 {} 三角化出 {} 个新点（候选 {}，跳过已建点 {}）",
                  keyFrame.id(), summary.created.size(), summary.candidateFeatures,
                  summary.skippedAlreadyMapped);
  }
  return summary;
}

}  // namespace sfc_slam::mapping
