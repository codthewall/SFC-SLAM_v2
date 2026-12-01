/**
 * @file gravity_prior.cpp
 * @brief 重力方向估计：逐帧提取主导平面 → 旋到世界系 → 一致性检验后取平均。
 */

#include "mapping/gravity_prior.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <spdlog/spdlog.h>

#include "mapping/plane_cache.h"
#include "mapping/plane_extractor.h"

namespace sfc_slam::mapping {
namespace {

/// 一个有效的平面量测：帧下标 + 相机系法向 + 世界系法向。
struct Sample {
  std::size_t frameIndex = 0;
  Eigen::Vector3d normalCamera = Eigen::Vector3d::UnitY();
  Eigen::Vector3d normalWorld = Eigen::Vector3d::UnitY();
  /// 是否允许给它装重力边：上下文帧只投票，不装边（它们的位姿是固定的）。
  bool observable = true;
};

/// 一组法向的归一化平均；退化（相互抵消）时返回零向量。
Eigen::Vector3d meanDirection(const std::vector<Sample>& samples,
                              const std::vector<std::size_t>& members) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const std::size_t index : members) {
    sum += samples[index].normalWorld;
  }
  if (!(sum.norm() > 1e-9)) {
    return Eigen::Vector3d::Zero();
  }
  return sum.normalized();
}

/**
 * @brief 从簇里挑出真正属于同一块面的帧。
 *
 * 不能直接拿簇均值当基准再把外围剔掉：簇里如果分成两群（干净地面 + 斜 8° 的
 * 显示器背面），均值会落在两群之间，于是**两群同时**被判成离群，一轮剔空、
 * 只能整簇回退。实测就是这里出了问题（6 干净 + 3 斜 8° 一帧都没剔掉）。
 * 改为先找「邻居最多的那一帧」当种子，再以种子方向为基准迭代收敛：这样总是
 * 收敛到成员最多的那一群，而不是被少数偏斜帧拉走的中间方向。
 */
std::vector<std::size_t> refineMembers(const std::vector<Sample>& samples,
                                       std::vector<std::size_t> members, double degrees,
                                       std::size_t iterations, std::size_t minFrames) {
  if (!(degrees > 0.0) || iterations == 0 || members.size() < 2U) {
    return members;
  }
  const double cosLimit = std::cos(degrees * (3.14159265358979323846 / 180.0));
  std::size_t seed = members.front();
  std::size_t bestNeighbours = 0;
  for (const std::size_t candidate : members) {
    std::size_t neighbours = 0;
    for (const std::size_t other : members) {
      if (samples[candidate].normalWorld.dot(samples[other].normalWorld) >= cosLimit) {
        ++neighbours;
      }
    }
    if (neighbours > bestNeighbours) {
      bestNeighbours = neighbours;
      seed = candidate;
    }
  }

  Eigen::Vector3d center = samples[seed].normalWorld;
  std::vector<std::size_t> kept;
  for (std::size_t round = 0; round < iterations; ++round) {
    std::vector<std::size_t> selected;
    selected.reserve(members.size());
    for (const std::size_t index : members) {
      if (samples[index].normalWorld.dot(center) >= cosLimit) {
        selected.push_back(index);
      }
    }
    if (selected.size() < minFrames) {
      // 种子周围凑不够帧：说明这块「面」本来就散，整簇回退而不是硬凑方向。
      return members;
    }
    const Eigen::Vector3d mean = meanDirection(samples, selected);
    if (mean.norm() < 1e-9) {
      return members;
    }
    const bool stable = selected == kept;
    kept.swap(selected);
    center = mean;
    if (stable) {
      break;
    }
  }
  return kept.empty() ? members : kept;
}

/**
 * @brief 无先验知识时的选帧：按 20° 聚类，取成员最多的一簇。
 *
 * 同一场景里能看到桌面、地板、墙面，它们的法向在世界系里并不一致，直接求平均会
 * 得到谁也不像的斜向量。桌面与地板都朝上、天然落在同一簇，墙面自成另一簇。
 * 两个簇势均力敌时无法判断哪一面才是竖直参考，只能放弃——局部窗口里这一条会
 * 频繁命中（十来个帧里正好五五开），这也是局部 BA 很少装上先验的原因。
 */
std::optional<std::vector<std::size_t>> selectByCluster(const std::vector<Sample>& samples,
                                                       std::size_t minFrames) {
  constexpr double kClusterDot = 0.94;
  std::vector<std::vector<std::size_t>> clusters;
  for (std::size_t index = 0; index < samples.size(); ++index) {
    bool placed = false;
    for (std::vector<std::size_t>& cluster : clusters) {
      if (samples[index].normalWorld.dot(samples[cluster.front()].normalWorld) > kClusterDot) {
        cluster.push_back(index);
        placed = true;
        break;
      }
    }
    if (!placed) {
      clusters.push_back({index});
    }
  }
  const std::vector<std::size_t>* largest = &clusters.front();
  for (const std::vector<std::size_t>& cluster : clusters) {
    if (cluster.size() > largest->size()) {
      largest = &cluster;
    }
  }
  std::size_t runnerUp = 0;
  for (const std::vector<std::size_t>& cluster : clusters) {
    if (&cluster != largest && cluster.size() > runnerUp) {
      runnerUp = cluster.size();
    }
  }
  if (runnerUp * 2U >= largest->size()) {
    spdlog::debug("GravityPrior: 前两大簇 {} vs {} 势均力敌，无法判定重力方向", largest->size(),
                  runnerUp);
    return std::nullopt;
  }
  if (largest->size() < minFrames) {
    spdlog::debug("GravityPrior: 最大一致簇只有 {} 帧（下限 {}），不建先验", largest->size(),
                  minFrames);
    return std::nullopt;
  }
  return *largest;
}

}  // namespace

std::optional<GravityEstimate> buildGravityPrior(const std::vector<map::KeyFrame*>& frames,
                                                 const std::vector<map::KeyFrame*>& context,
                                                 const GravityPriorBuildConfig& config,
                                                 PlaneCache* cache) {
  if (!(config.minAgreement > 0.0 && config.minAgreement <= 1.0)) {
    throw std::invalid_argument("重力先验的 minAgreement 必须落在 (0, 1]");
  }
  if (!(config.sigmaDegrees > 0.0)) {
    throw std::invalid_argument("重力先验的 σ 必须为正（度）");
  }
  if (config.refineDegrees < 0.0) {
    throw std::invalid_argument("重力先验的精修门必须非负（度，0 表示不精修）");
  }
  if (frames.size() < config.minFrames || config.frameStride == 0U) {
    return std::nullopt;
  }

  // 投票序列 = 本次 BA 的关键帧（可装边）+ 上下文帧（只投票）。下标只在可装边的
  // 帧上才有意义，因为 `GravityPriorObservation::frameIndex` 指向 BA 的 frames。
  struct Candidate {
    const map::KeyFrame* frame = nullptr;
    std::size_t frameIndex = 0;
    bool observable = true;
  };
  std::vector<Candidate> candidates;
  candidates.reserve(frames.size() + context.size());
  for (std::size_t index = 0; index < frames.size(); ++index) {
    candidates.push_back({frames[index], index, true});
  }
  for (const map::KeyFrame* frame : context) {
    candidates.push_back({frame, 0, false});
  }

  const PlaneExtractorConfig planeConfig;
  std::vector<Sample> samples;
  samples.reserve(config.maxFrames);
  for (std::size_t index = 0; index < candidates.size() && samples.size() < config.maxFrames;
       index += config.frameStride) {
    const Candidate& candidate = candidates[index];
    const map::KeyFrame* frame = candidate.frame;
    if (frame == nullptr || frame->isBad() || frame->depthMeters().empty()) {
      continue;
    }
    const std::optional<PlaneObservation> plane =
        cache != nullptr ? cache->lookup(*frame)
                         : extractDominantPlane(frame->depthMeters(), *frame->camera(), planeConfig);
    if (!plane.has_value()) {
      continue;
    }
    Sample sample;
    sample.frameIndex = candidate.frameIndex;
    sample.observable = candidate.observable;
    sample.normalCamera = plane->normalCamera;
    sample.normalWorld = frame->pose().block<3, 3>(0, 0) * plane->normalCamera;
    // 符号统一：与第一个有效样本同侧。
    if (!samples.empty() && sample.normalWorld.dot(samples.front().normalWorld) < 0.0) {
      sample.normalCamera = -sample.normalCamera;
      sample.normalWorld = -sample.normalWorld;
    }
    samples.push_back(sample);
  }

  if (samples.size() < config.minFrames) {
    spdlog::debug("GravityPrior: 只有 {} 帧拿到可用平面（下限 {}），不建先验", samples.size(),
                  config.minFrames);
    return std::nullopt;
  }

  // 同一场景里能看到桌面、地板、墙面，它们的法向在世界系里并不一致，所以按方向
  // 聚类取最大簇（见 selectByCluster）。
  const std::optional<std::vector<std::size_t>> byCluster =
      selectByCluster(samples, config.minFrames);
  if (!byCluster.has_value()) {
    return std::nullopt;
  }
  const std::vector<std::size_t>& pool = *byCluster;

  // 20° 的聚类门只保证「大致是同一块面」，混进簇里的偏斜法向会把平均方向拉歪。
  // 收紧 σ 之前先把它们剔掉，否则残差全由这几帧主导（见 GravityPriorBuildConfig
  // 里 refineDegrees 的注释）。
  const std::size_t clusterSize = pool.size();
  std::vector<std::size_t> members = refineMembers(samples, pool, config.refineDegrees,
                                                  config.refineIterations, config.minFrames);

  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const std::size_t index : members) {
    sum += samples[index].normalWorld;
  }
  const double agreement = sum.norm() / static_cast<double>(members.size());
  if (agreement < config.minAgreement) {
    spdlog::debug("GravityPrior: 簇内法向仍不一致（{:.3f} < {:.3f}），不建先验", agreement,
                  config.minAgreement);
    return std::nullopt;
  }

  std::vector<Sample> selected;
  selected.reserve(members.size());
  for (const std::size_t index : members) {
    selected.push_back(samples[index]);
  }
  samples.swap(selected);
  GravityEstimate estimate;
  estimate.agreement = agreement;
  estimate.usedFrames = samples.size();
  estimate.droppedFrames = clusterSize - samples.size();
  estimate.prior.worldDirection = sum.normalized();
  estimate.prior.sigmaDegrees = config.sigmaDegrees;
  estimate.prior.observations.reserve(samples.size());
  for (const Sample& sample : samples) {
    if (!sample.observable) {
      continue;  // 上下文帧只影响方向，不装边：它的位姿在本次求解里是固定的。
    }
    optimization::GravityPriorObservation observation;
    observation.frameIndex = sample.frameIndex;
    observation.normalCamera = sample.normalCamera;
    estimate.prior.observations.push_back(observation);
  }

  spdlog::info("GravityPrior: 世界系重力方向 ({:.3f}, {:.3f}, {:.3f})，一致性 {:.3f}，用了 {} 帧"
               "（精修剔除 {} 帧，门 {:.1f}°）",
               estimate.prior.worldDirection.x(), estimate.prior.worldDirection.y(),
               estimate.prior.worldDirection.z(), agreement, samples.size(),
               estimate.droppedFrames, config.refineDegrees);
  return estimate;
}

std::optional<GravityEstimate> buildGravityPrior(const std::vector<map::KeyFrame*>& frames,
                                                 const GravityPriorBuildConfig& config) {
  static const std::vector<map::KeyFrame*> kNoContext;
  return buildGravityPrior(frames, kNoContext, config);
}

}  // namespace sfc_slam::mapping
