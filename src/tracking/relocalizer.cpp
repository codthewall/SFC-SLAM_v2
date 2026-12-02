/**
 * @file relocalizer.cpp
 * @brief 全局重定位的实现：双向描述子最近邻 → 候选排序 → PnP RANSAC → 三重闸门。
 */

#include "tracking/relocalizer.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "camera/camera.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "tracking/pnp_solver.h"
#include "tracking/projection_match.h"
#include "tracking/tracker.h"

namespace sfc_slam::tracking {

namespace {

/// 构造一条带原因的错误。
[[nodiscard]] RelocalizeError makeError(RelocalizeErrorCode code, std::string message) {
  RelocalizeError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/**
 * @brief 一个关键帧的「描述子 ↔ 地图点」对照表。
 *
 * 行号与 `points` 下标严格对齐：第 i 行描述子就是 `points[i]` 在该关键帧里的
 * 观测描述子。之所以先拍平成一张连续矩阵，是为了让 OpenCV 的 BFMatcher 一次
 * 批量算完整个关键帧——逐对调 cv::norm 时函数调用开销会主导整个重定位耗时。
 */
struct DescriptorTable {
  std::vector<const map::MapPoint*> points;
  cv::Mat descriptors;
};

/// 某个关键帧的匹配结果（第一遍的产物，尚未求解）。
struct MatchTally {
  const map::KeyFrame* keyFrame = nullptr;
  std::vector<TrackedCorrespondence> correspondences;
};

/// 某个关键帧的求解结果（第二遍的产物）。
struct SolverResult {
  const map::KeyFrame* keyFrame = nullptr;
  utils::Mat4 pose = utils::identityTransform();
  std::size_t correspondenceCount = 0;
  std::size_t inlierCount = 0;
};

/// 把关键帧观测到的地图点与其描述子拍平成一张表。
[[nodiscard]] DescriptorTable collectDescriptorTable(const map::KeyFrame& keyFrame) {
  DescriptorTable table;
  const features::Features& frameFeatures = keyFrame.features();
  const std::vector<const map::MapPoint*> observed = keyFrame.observedMapPoints();
  table.points.reserve(observed.size());

  std::vector<int> rows;
  rows.reserve(observed.size());
  for (const map::MapPoint* mapPoint : observed) {
    if (mapPoint == nullptr || mapPoint->isBad()) {
      continue;
    }
    const std::optional<std::size_t> featureIndex = keyFrame.featureIndexOf(mapPoint);
    if (!featureIndex.has_value() || *featureIndex >= frameFeatures.size()) {
      continue;
    }
    table.points.push_back(mapPoint);
    rows.push_back(static_cast<int>(*featureIndex));
  }

  if (rows.empty()) {
    return table;
  }
  table.descriptors = cv::Mat(static_cast<int>(rows.size()), frameFeatures.descriptors.cols,
                              frameFeatures.descriptors.type());
  for (std::size_t index = 0; index < rows.size(); ++index) {
    frameFeatures.descriptors.row(rows[index])
        .copyTo(table.descriptors.row(static_cast<int>(index)));
  }
  return table;
}

/**
 * @brief Lowe 比值检验。
 *
 * `ratio <= 0` 表示关闭；次近邻距离为 0 说明两个描述子完全一样（重复纹理），
 * 此时最近邻与次近邻不可区分，直接判歧义而非用比值放行。
 */
/// Lowe 比值检验。距离用 double：`cv::DMatch::distance` 本身就是 float，
/// 先截成 int 会在这个尺度（0–256）上抹掉区分度，也让调用点多一次窄化告警。
[[nodiscard]] bool passesRatioTest(double bestDistance, double secondDistance, double ratio) {
  if (ratio <= 0.0) {
    return true;
  }
  if (secondDistance <= 0.0) {
    return false;
  }
  return bestDistance <= ratio * secondDistance;
}

/**
 * @brief 当前帧描述子与该关键帧地图点的双向最近邻匹配。
 *
 * 两个方向都算一遍：正向（当前帧 → 关键帧）给出比值检验需要的最远/次近距离，
 * 反向（关键帧 → 当前帧）给出每个地图点自己的最佳查询特征。只有两个方向互相
 * 认对方为最佳（互为最近邻）的对才保留——单向最优在重复纹理里会把同一片
 * 纹理上的多个特征全指向同一个地图点，PnP 拿到的是一堆重复约束。
 */
[[nodiscard]] std::vector<TrackedCorrespondence> matchAgainst(
    const features::Features& query, const DescriptorTable& table,
    const RelocalizerConfig& config) {
  std::vector<TrackedCorrespondence> correspondences;
  // k=2 需要至少两个训练行；一行时拿不到次近邻，比值检验无从谈起。
  if (table.descriptors.rows < 2 || query.descriptors.empty()) {
    return correspondences;
  }

  cv::BFMatcher matcher(cv::NORM_HAMMING, /*crossCheck=*/false);
  std::vector<std::vector<cv::DMatch>> forward;
  std::vector<std::vector<cv::DMatch>> backward;
  matcher.knnMatch(query.descriptors, table.descriptors, forward, 2);
  matcher.knnMatch(table.descriptors, query.descriptors, backward, 1);

  // 反向最佳：训练行下标 → 认它作最近邻的查询下标。
  std::vector<int> reverseBest(static_cast<std::size_t>(table.descriptors.rows), -1);
  for (const std::vector<cv::DMatch>& best : backward) {
    if (!best.empty()) {
      reverseBest[static_cast<std::size_t>(best.front().queryIdx)] = best.front().trainIdx;
    }
  }

  correspondences.reserve(forward.size() / 4 + 1);
  for (std::size_t queryIndex = 0; queryIndex < forward.size(); ++queryIndex) {
    const std::vector<cv::DMatch>& candidates = forward[queryIndex];
    if (candidates.size() < 2) {
      continue;
    }
    const cv::DMatch& best = candidates[0];
    if (best.distance > config.maxHammingDistance) {
      continue;
    }
    if (!passesRatioTest(best.distance, candidates[1].distance, config.matchRatioTest)) {
      continue;
    }
    if (best.trainIdx < 0 ||
        reverseBest[static_cast<std::size_t>(best.trainIdx)] != static_cast<int>(queryIndex)) {
      continue;
    }
    TrackedCorrespondence correspondence;
    correspondence.pointId = table.points[static_cast<std::size_t>(best.trainIdx)]->id();
    correspondence.pointWorld = table.points[static_cast<std::size_t>(best.trainIdx)]->position();
    correspondence.featureIndex = queryIndex;
    correspondence.pixel = query.keyPoints[queryIndex].pixel;
    // 重定位不做深度门：全局匹配阶段还没有位姿，反投影出来的相机系深度不可信。
    correspondence.measuredDepthMeters = 0.0;
    correspondences.push_back(correspondence);
  }
  return correspondences;
}

/// 对一个候选关键帧真跑一次 PnP，并用最终位姿统一重算内点。
[[nodiscard]] std::optional<SolverResult> solveFor(const MatchTally& tally,
                                                   const camera::Camera& camera,
                                                   const RelocalizerConfig& config) {
  detail::PnpRequest request;
  request.correspondences = &tally.correspondences;
  request.camera = &camera;
  request.reprojectionError = config.pnpReprojectionError;
  request.iterations = config.pnpIterations;
  request.confidence = config.pnpConfidence;

  std::vector<int> pnpInliers;
  const std::optional<utils::Mat4> pose = detail::solvePnpPose(request, pnpInliers);
  if (!pose.has_value()) {
    return std::nullopt;
  }

  SolverResult result;
  result.keyFrame = tally.keyFrame;
  result.pose = *pose;
  result.correspondenceCount = tally.correspondences.size();
  result.inlierCount = detail::countInliers(tally.correspondences, camera, *pose,
                                            config.pnpReprojectionError);
  return result;
}

/// 第一遍：全图关键帧逐个匹配，按匹配数降序留下最像的几个。
[[nodiscard]] std::vector<MatchTally> rankByDescriptor(const features::Features& features,
                                                       const map::Map& map,
                                                       const RelocalizerConfig& config) {
  std::vector<MatchTally> tallies;
  for (const map::KeyFrame* keyFrame : map.keyFrames()) {
    if (keyFrame == nullptr || keyFrame->isBad()) {
      continue;
    }
    const DescriptorTable table = collectDescriptorTable(*keyFrame);
    if (table.points.empty()) {
      continue;
    }
    std::vector<TrackedCorrespondence> correspondences = matchAgainst(features, table, config);
    if (correspondences.size() < config.minCorrespondences) {
      continue;
    }
    MatchTally tally;
    tally.keyFrame = keyFrame;
    tally.correspondences = std::move(correspondences);
    tallies.push_back(std::move(tally));
  }

  std::stable_sort(tallies.begin(), tallies.end(),
                   [](const MatchTally& lhs, const MatchTally& rhs) {
                     return lhs.correspondences.size() > rhs.correspondences.size();
                   });
  if (tallies.size() > config.maxCandidateKeyFrames) {
    tallies.resize(config.maxCandidateKeyFrames);
  }
  return tallies;
}

/// 判定最优结果是否可用：内点数、内点比例、以及与次优的歧义倍数。
[[nodiscard]] std::optional<RelocalizeError> checkQuality(const SolverResult& best,
                                                          std::size_t runnerUpInliers,
                                                          const RelocalizerConfig& config) {
  if (best.inlierCount < config.minInliers) {
    return makeError(RelocalizeErrorCode::kRejected,
                     "重定位失败：最优关键帧 " + std::to_string(best.keyFrame->id()) + " 内点仅 " +
                         std::to_string(best.inlierCount) + " 个，低于下限 " +
                         std::to_string(config.minInliers));
  }
  const double inlierRatio = static_cast<double>(best.inlierCount) /
                             static_cast<double>(best.correspondenceCount);
  if (inlierRatio < config.minInlierRatio) {
    return makeError(RelocalizeErrorCode::kRejected,
                     "重定位失败：最优关键帧内点比例 " + std::to_string(inlierRatio) +
                         " 低于下限 " + std::to_string(config.minInlierRatio));
  }
  // 次优为 0 表示只有一个候选解出来，不存在歧义。
  const double runnerUp = static_cast<double>(runnerUpInliers);
  if (runnerUp > 0.0 &&
      static_cast<double>(best.inlierCount) < config.ambiguityMargin * runnerUp) {
    return makeError(RelocalizeErrorCode::kAmbiguous,
                     "重定位失败：最优内点 " + std::to_string(best.inlierCount) + " 与次优 " +
                         std::to_string(runnerUpInliers) + " 差距不足 " +
                         std::to_string(config.ambiguityMargin) +
                         " 倍，纹理重复导致归属歧义，无法判定");
  }
  return std::nullopt;
}

}  // namespace

std::string RelocalizeError::describe() const { return message; }

Relocalizer::Relocalizer(RelocalizerConfig config) : mConfig(config) {
  if (!(mConfig.matchRatioTest >= 0.0) || mConfig.matchRatioTest > 1.0) {
    throw std::invalid_argument("Relocalizer: matchRatioTest 必须落在 [0, 1]（0 表示关闭）");
  }
  if (mConfig.maxHammingDistance < 0) {
    throw std::invalid_argument("Relocalizer: maxHammingDistance 不能为负");
  }
  if (!(mConfig.pnpReprojectionError > 0.0)) {
    throw std::invalid_argument("Relocalizer: pnpReprojectionError 必须为正");
  }
  if (mConfig.pnpIterations < 1) {
    throw std::invalid_argument("Relocalizer: pnpIterations 必须大于等于 1");
  }
  if (!(mConfig.pnpConfidence > 0.0) || !(mConfig.pnpConfidence < 1.0)) {
    throw std::invalid_argument("Relocalizer: pnpConfidence 必须落在 (0, 1)");
  }
  if (mConfig.minCorrespondences < detail::kMinimumPnpPoints) {
    throw std::invalid_argument("Relocalizer: minCorrespondences 必须大于等于 PnP 下限 " +
                                std::to_string(detail::kMinimumPnpPoints));
  }
  if (mConfig.minInliers < 1) {
    throw std::invalid_argument("Relocalizer: minInliers 必须大于等于 1");
  }
  if (!(mConfig.minInlierRatio >= 0.0) || mConfig.minInlierRatio > 1.0) {
    throw std::invalid_argument("Relocalizer: minInlierRatio 必须落在 [0, 1]");
  }
  if (!(mConfig.ambiguityMargin >= 1.0)) {
    throw std::invalid_argument("Relocalizer: ambiguityMargin 必须大于等于 1");
  }
  if (mConfig.maxCandidateKeyFrames < 1) {
    throw std::invalid_argument("Relocalizer: maxCandidateKeyFrames 必须大于等于 1");
  }
}

RelocalizeOutcome Relocalizer::relocalize(const features::Features& features, const map::Map& map,
                                          const camera::Camera& camera) const {
  if (features.empty()) {
    return makeError(RelocalizeErrorCode::kInvalidInput, "重定位失败：当前帧没有任何特征点");
  }
  if (features.descriptors.rows != static_cast<int>(features.keyPoints.size())) {
    return makeError(RelocalizeErrorCode::kInvalidInput,
                     "重定位失败：描述子行数与关键点数量不一致");
  }

  const std::vector<MatchTally> tallies = rankByDescriptor(features, map, mConfig);
  if (tallies.empty()) {
    if (map.keyFrameCount() == 0) {
      return makeError(RelocalizeErrorCode::kEmptyMap, "重定位失败：地图里还没有关键帧");
    }
    return makeError(RelocalizeErrorCode::kNoCandidate,
                     "重定位失败：地图里 " + std::to_string(map.keyFrameCount()) +
                         " 个关键帧都没有拿到 " + std::to_string(mConfig.minCorrespondences) +
                         " 个以上匹配");
  }

  std::vector<SolverResult> solved;
  solved.reserve(tallies.size());
  for (const MatchTally& tally : tallies) {
    std::optional<SolverResult> result = solveFor(tally, camera, mConfig);
    if (result.has_value()) {
      solved.push_back(std::move(*result));
    }
  }
  if (solved.empty()) {
    return makeError(RelocalizeErrorCode::kRejected,
                     "重定位失败：" + std::to_string(tallies.size()) +
                         " 个候选关键帧的 PnP 全部无解");
  }

  // 按内点数排序用「索引」而不是直接排序 SolverResult：后者带 Eigen::Mat4
  // （16 字节对齐），MSVC 的 stable_sort 走临时缓冲会对它触发
  // aligned_storage 的扩展对齐检查而编译失败。排索引同样稳定，且不搬动大对象。
  std::vector<std::size_t> order(solved.size());
  for (std::size_t index = 0; index < order.size(); ++index) {
    order[index] = index;
  }
  std::stable_sort(order.begin(), order.end(), [&solved](std::size_t lhs, std::size_t rhs) {
    return solved[lhs].inlierCount > solved[rhs].inlierCount;
  });
  const SolverResult& best = solved[order.front()];
  const std::size_t runnerUp = solved.size() > 1 ? solved[order[1]].inlierCount : 0;
  if (const std::optional<RelocalizeError> rejected = checkQuality(best, runnerUp, mConfig)) {
    return *rejected;
  }

  RelocalizeResult result;
  result.pose = best.pose;
  result.keyFrameId = best.keyFrame->id();
  result.correspondenceCount = best.correspondenceCount;
  result.inlierCount = best.inlierCount;
  result.inlierRatio =
      static_cast<double>(best.inlierCount) / static_cast<double>(best.correspondenceCount);
  result.runnerUpInliers = runnerUp;
  spdlog::info("Relocalizer: 认回关键帧 {}，对应 {}、内点 {}（比例 {:.2f}），次优内点 {}", 
               result.keyFrameId, result.correspondenceCount, result.inlierCount,
               result.inlierRatio, runnerUp);
  return result;
}

RelocalizeOutcome relocalize(const features::Features& features, const map::Map& map,
                             const camera::Camera& camera, const RelocalizerConfig& config) {
  return Relocalizer{config}.relocalize(features, map, camera);
}

}  // namespace sfc_slam::tracking
