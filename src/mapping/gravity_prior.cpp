/**
 * @file gravity_prior.cpp
 * @brief 重力方向估计：逐帧提取主导平面 → 旋到世界系 → 一致性检验后取平均。
 */

#include "mapping/gravity_prior.h"

#include <cmath>
#include <utility>

#include <spdlog/spdlog.h>

#include "mapping/plane_extractor.h"

namespace sfc_slam::mapping {
namespace {

/// 一个有效的平面量测：帧下标 + 相机系法向 + 世界系法向。
struct Sample {
  std::size_t frameIndex = 0;
  Eigen::Vector3d normalCamera = Eigen::Vector3d::UnitY();
  Eigen::Vector3d normalWorld = Eigen::Vector3d::UnitY();
};

}  // namespace

std::optional<GravityEstimate> buildGravityPrior(const std::vector<map::KeyFrame*>& frames,
                                                 const GravityPriorBuildConfig& config) {
  if (!(config.minAgreement > 0.0 && config.minAgreement <= 1.0)) {
    throw std::invalid_argument("重力先验的 minAgreement 必须落在 (0, 1]");
  }
  if (!(config.sigmaDegrees > 0.0)) {
    throw std::invalid_argument("重力先验的 σ 必须为正（度）");
  }
  if (frames.size() < config.minFrames || config.frameStride == 0U) {
    return std::nullopt;
  }

  const PlaneExtractorConfig planeConfig;
  std::vector<Sample> samples;
  samples.reserve(config.maxFrames);
  for (std::size_t index = 0; index < frames.size() && samples.size() < config.maxFrames;
       index += config.frameStride) {
    const map::KeyFrame* frame = frames[index];
    if (frame == nullptr || frame->isBad() || frame->depthMeters().empty()) {
      continue;
    }
    const std::optional<PlaneObservation> plane =
        extractDominantPlane(frame->depthMeters(), *frame->camera(), planeConfig);
    if (!plane.has_value()) {
      continue;
    }
    Sample sample;
    sample.frameIndex = index;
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

  // 同一场景里能看到桌面、地板、墙面，它们的法向在世界系里并不一致。直接求平均
  // 会得到谁也不像的斜向量，所以先按方向聚类（点积 > 0.94 ≈ 20°），取成员最多的一簇。
  // 桌面与地板都朝上，天然落在同一簇；墙面自成另一簇，成员少时被自然淘汰。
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
  // 两个簇势均力敌时无法判断哪一面才是竖直参考（桌面对墙、地板对天花板），放弃。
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

  if (largest->size() < config.minFrames) {
    spdlog::debug("GravityPrior: 最大一致簇只有 {} 帧（下限 {}），不建先验", largest->size(),
                  config.minFrames);
    return std::nullopt;
  }

  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const std::size_t index : *largest) {
    sum += samples[index].normalWorld;
  }
  const double agreement = sum.norm() / static_cast<double>(largest->size());
  if (agreement < config.minAgreement) {
    spdlog::debug("GravityPrior: 簇内法向仍不一致（{:.3f} < {:.3f}），不建先验", agreement,
                  config.minAgreement);
    return std::nullopt;
  }

  std::vector<Sample> selected;
  selected.reserve(largest->size());
  for (const std::size_t index : *largest) {
    selected.push_back(samples[index]);
  }
  samples.swap(selected);
  GravityEstimate estimate;
  estimate.agreement = agreement;
  estimate.usedFrames = samples.size();
  estimate.prior.worldDirection = sum.normalized();
  estimate.prior.sigmaDegrees = config.sigmaDegrees;
  estimate.prior.observations.reserve(samples.size());
  for (const Sample& sample : samples) {
    optimization::GravityPriorObservation observation;
    observation.frameIndex = sample.frameIndex;
    observation.normalCamera = sample.normalCamera;
    estimate.prior.observations.push_back(observation);
  }

  spdlog::info("GravityPrior: 世界系重力方向 ({:.3f}, {:.3f}, {:.3f})，一致性 {:.3f}，用了 {} 帧",
               estimate.prior.worldDirection.x(), estimate.prior.worldDirection.y(),
               estimate.prior.worldDirection.z(), agreement, samples.size());
  return estimate;
}

}  // namespace sfc_slam::mapping
