/**
 * @file local_mapper.cpp
 * @brief 局部建图（三角化部分）的实现。
 *
 * ## RGB-D：先信实测深度，再谈三角化
 * 新关键帧自带深度，候选特征的三维位置可以直接量出来。首版把实测深度只当
 * 匹配预测和几何校验用、位置一律交给两视角三角化求交，理由是「深度在边缘、
 * 反光、远处薄结构上会整段跳变」。实测下来这个取舍不成立：desk2 的 946 个
 * 候选里 674~727 个直接死在「共视帧里找不到描述子伙伴」，几何门槛根本没走到，
 * 地图因此不再增长（每插一个关键帧只多出个位数的点），跟踪在换参考帧后单调崩塌。
 *
 * 现在的分工：
 * - 有实测深度 → 深度反投影直接建点，写一条观测（位置由深度钉住，不需要第二条射线）；
 * - 没有深度（深度图的洞、纯单目） → 回落到共视邻域三角化，双观测写库。
 * 深度边缘的跳变点交给后续剔除与融合处理，而不是在建点阶段就把整片候选饿死。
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
#include "features/depth_sampling.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "mapping/local_match.h"
#include "mapping/triangulation.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {

namespace {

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

/// 把建图侧的取样参数翻成公用取样函数的选项（只有这一处翻译，三处调用同口径）。
features::DepthSampleOptions depthOptionsOf(const LocalMapperConfig& config) {
  features::DepthSampleOptions options;
  options.radiusPixels = config.depthSampleRadiusPixels;
  options.discontinuityMeters = config.depthSampleDiscontinuityMeters;
  return options;
}

/// 组装一个视角的观测（含深度，若该像素有有效深度）。
ViewObservation makeView(const map::KeyFrame& keyFrame, const camera::Camera& camera,
                         const Eigen::Vector2d& pixel,
                         const features::DepthSampleOptions& options) {
  ViewObservation view;
  view.pose = keyFrame.pose();
  view.camera = &camera;
  view.pixel = pixel;
  view.measuredDepthMeters = features::sampleDepthMeters(keyFrame.depthMeters(), pixel, options);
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
  const auto primaryDepth =
      features::sampleDepthMeters(primary.depthMeters(), keyPoint.pixel, depthOptionsOf(*context.config));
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

  const ViewObservation primaryView = makeView(primary, *primaryCamera, keyPoint.pixel, depthOptionsOf(*context.config));
  const Eigen::Vector2d partnerPixel = partner.features().keyPoints[match->featureIndex].pixel;
  const ViewObservation partnerView = makeView(partner, *partnerCamera, partnerPixel, depthOptionsOf(*context.config));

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
  mapPoint->setSource(map::MapPointSource::kTriangulation);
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

/**
 * @brief 深度直建的点，到共视邻域里补挂第二条观测。
 *
 * ## 为什么必须补
 * 只有一条观测的点会被所有 BA 拒之门外（`LocalBaConfig::minObservationsPerPoint`
 * 与 `global_ba` 的 `minObservations` 都是 2 起）：它没有任何可优化的残差，
 * 位置完全由建点那一帧的实测深度和当时的位姿决定，之后再也不会被修正。
 * fr2 全量实测（T1 诊断，2026-12-01）：这类点占地图点的 55.9%，却贡献了
 * 全部前端残差能量的 96.1%（RMS 8.3 px，是 obs>=4 那批的 5.4 倍）。
 * 也就是说地图里绝大多数「约束」是从不进优化的静态坐标。
 *
 * ## 为什么补挂一条就够
 * 观测数到 2 就跨过了 BA 的门槛，该点从此进入局部 BA 与全局 BA 的装配。
 * 再往上加收益很小（obs=3 与 obs=2 的残差水平一模一样，都是 8.3 px），
 * 而每多挂一条就多一次错挂的机会（融合半径 4→8 的实测就是反例：
 * 平均观测 2.52→3.33，ATE 反而 32.5→41.7 mm）。
 *
 * ## partnerMapped 必须随写随更
 * `partnerMapped[index]` 是调用方在循环开始前拍的快照，记录「这个伙伴帧的哪些
 * 特征已经关联了地图点」。补挂成功后必须立刻把它置 true：否则同一个伙伴特征
 * 会被后面若干个深度点重复认领，几个不同的地图点挤在一条描述子上，
 * 重投影残差被迫在这几个点之间折中——实测就是这么把 ATE 从 32.5 拖到 47.7 mm
 * 的（2026-12-02 第一版实现，单观测点只降了 2.9 个百分点）。
 *
 * ## 口径
 * 预测位置用这条点的世界坐标，搜索半径沿用 `searchRadiusPixels`（与三角化
 * 伙伴搜索同一口径），匹配门槛沿用 Hamming/nnRatio。挂上之后不改点位置——
 * 位置由深度钉死，第二条观测只提供约束，不参与定位置。
 *
 * @param partnerMapped 每个伙伴帧的已关联特征掩码，**会被就地更新**。
 * @return 成功挂上的观测数（0 表示邻域里没找到可靠匹配）。
 */
std::size_t attachPartnerObservations(map::Map& map, const map::KeyFrame& keyFrame,
                                     const Eigen::Vector3d& positionWorld, std::size_t featureIndex,
                                     map::MapPoint* mapPoint,
                                     const std::vector<map::KeyFrame*>& partners,
                                     std::vector<std::vector<bool>>& partnerMapped,
                                     const LocalMapperConfig& config) {
  if (mapPoint == nullptr) {
    return 0;
  }
  const features::Features& features = keyFrame.features();
  if (featureIndex >= features.keyPoints.size() ||
      features.descriptors.rows != static_cast<int>(features.keyPoints.size())) {
    return 0;
  }
  const cv::Mat primaryDescriptor = features.descriptors.row(static_cast<int>(featureIndex));
  std::size_t attached = 0;
  for (std::size_t index = 0; index < partners.size(); ++index) {
    map::KeyFrame* partner = partners[index];
    if (partner == nullptr || partner->camera() == nullptr || partner == &keyFrame) {
      continue;
    }
    if (index >= partnerMapped.size()) {
      continue;
    }
    const std::optional<Eigen::Vector2d> predicted =
        projectToPixel(*partner->camera(), partner->pose(), positionWorld);
    if (!predicted.has_value()) {
      continue;
    }
    detail::MatchSearch search;
    search.partnerFeatures = &partner->features();
    search.partnerMapped = &partnerMapped[index];
    search.predicted = *predicted;
    search.radiusSquared = config.searchRadiusPixels * config.searchRadiusPixels;
    search.maxDistance = config.maxHammingDistance;
    search.nnRatio = config.nnRatio;
    const auto match = detail::findMatchNear(primaryDescriptor, search);
    if (!match.has_value()) {
      continue;
    }
    // 深度一致性守门：伙伴帧在该特征处的实测深度反投影出的三维点，
    // 必须落在这条地图点附近，否则就是「描述子撞上了邻近的另一个物理点」。
    // local_fuse.cpp 用同样的门槛（maxDepthMismatchMeters = 0.05 m）拦错挂，
    // 理由写在它的注释里：深度不符的观测会把地图点位置拉歪。
    if (config.attachDepthMismatchMeters > 0.0) {
      const std::vector<features::KeyPoint>& partnerKeyPoints = partner->features().keyPoints;
      if (match->featureIndex >= partnerKeyPoints.size()) {
        continue;
      }
      const std::optional<double> partnerDepth = features::sampleDepthMeters(
          partner->depthMeters(), partnerKeyPoints[match->featureIndex].pixel,
          depthOptionsOf(config));
      if (!partnerDepth.has_value()) {
        continue;
      }
      const Eigen::Vector3d pointCamera = partnerKeyPoints[match->featureIndex].bearing * *partnerDepth;
      const Eigen::Vector3d fromDepth =
          utils::rotationOf(partner->pose()) * pointCamera + utils::translationOf(partner->pose());
      if (!((fromDepth - positionWorld).norm() <= config.attachDepthMismatchMeters)) {
        continue;
      }
    }
    if (map.addObservation(partner, mapPoint, match->featureIndex)) {
      ++attached;
      // 立刻占住这个特征，后面的点不能再来认领（见上面的说明）。
      if (match->featureIndex < partnerMapped[index].size()) {
        partnerMapped[index][match->featureIndex] = true;
      }
    }
    // 只挂一条：再多也不会让这个点变得更好优化，只会增加错挂风险。
    break;
  }
  return attached;
}

/// 用实测深度建点：位置由深度钉死，但必须再补一条观测才进得了 BA
/// （见 attachPartnerObservations 的说明）。
void commitDepthPoint(map::Map& map, map::KeyFrame& keyFrame, std::size_t featureIndex,
                      const Eigen::Vector3d& positionWorld, TriangulationSummary& summary) {
  map::MapPoint* mapPoint = map.addMapPoint(positionWorld);
  if (mapPoint == nullptr) {
    return;
  }
  mapPoint->setSource(map::MapPointSource::kMeasuredDepth);
  map.addObservation(&keyFrame, mapPoint, featureIndex);
  TriangulatedPoint created;
  created.mapPoint = mapPoint;
  created.featureIndex = featureIndex;
  // partnerKeyFrameId / parallaxDegrees 保持 0：这条点没有配对帧，没有视差可言。
  summary.created.push_back(created);
  ++summary.createdFromDepth;
}

/// 深度直建的一次尝试结果。
enum class DepthAttempt {
  kCommitted,  ///< 已建点并写入地图。
  kRejected,   ///< 深度存在但不可用（超量程、反投影失败），该特征放弃。
  kNoDepth     ///< 该像素没有深度（深度图的洞）。
};

/// 尝试用实测深度给一个特征建点。
DepthAttempt tryDepthPoint(const LocalMapperConfig& config, map::Map& map, map::KeyFrame& keyFrame,
                           std::size_t featureIndex, TriangulationSummary& summary,
                           const std::vector<map::KeyFrame*>& partners,
                           std::vector<std::vector<bool>>& partnerMapped) {
  const auto& keyPoint = keyFrame.features().keyPoints[featureIndex];
  const std::optional<double> depth =
      features::sampleDepthMeters(keyFrame.depthMeters(), keyPoint.pixel, depthOptionsOf(config));
  if (!depth.has_value()) {
    return DepthAttempt::kNoDepth;
  }
  if (*depth < config.triangulation.minDepthMeters ||
      *depth > config.triangulation.maxDepthMeters) {
    ++summary.rejectedByGeometry;
    return DepthAttempt::kRejected;
  }
  const auto seed = seedWorldPoint(keyFrame, featureIndex, *depth);
  if (!seed.has_value()) {
    ++summary.rejectedByUnprojection;
    return DepthAttempt::kRejected;
  }
  commitDepthPoint(map, keyFrame, featureIndex, *seed, summary);
  // 补挂第二条观测，把这个点送进 BA 的装配范围（见 attachPartnerObservations）。
  if (config.attachDepthPointObservations) {
    map::MapPoint* created = summary.created.back().mapPoint;
    ++summary.depthPointsWithPartner;
    summary.depthPartnerObservations += attachPartnerObservations(
        map, keyFrame, *seed, featureIndex, created, partners, partnerMapped, config);
  }
  return DepthAttempt::kCommitted;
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
  if (config.depthSampleRadiusPixels < 0) {
    return "depthSampleRadiusPixels 必须是非负数";
  }
  if (!std::isfinite(config.depthSampleDiscontinuityMeters) ||
      config.depthSampleDiscontinuityMeters < 0.0) {
    return "depthSampleDiscontinuityMeters 必须是非负数";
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
  // 深度直建不需要共视邻域，所以只有「既无深度、又无邻域」时才真的无从下手。
  const bool depthAvailable = mConfig.useMeasuredDepth && !keyFrame.depthMeters().empty();
  if (partners.empty() && !depthAvailable) {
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

    // 有实测深度就直建点：位置已经被深度钉住，不必再要第二条射线。
    if (mConfig.useMeasuredDepth) {
      const DepthAttempt attempt =
          tryDepthPoint(mConfig, map, keyFrame, featureIndex, summary, partners, partnerMapped);
      if (attempt != DepthAttempt::kNoDepth) {
        continue;
      }
      // 深度洞：三角化的种子同样取自实测深度，这里没有第二条路可走。
      ++summary.skippedWithoutDepth;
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
