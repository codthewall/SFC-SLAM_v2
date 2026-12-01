/**
 * @file depth_scale.cpp
 * @brief 深度尺度估计：按世界系法向聚族，位移投影与量测距离做两参数最小二乘。
 */

#include "mapping/depth_scale.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

#include <spdlog/spdlog.h>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace sfc_slam::mapping {
namespace {

/**
 * @brief 按世界系法向把样本聚成「平面族」。
 *
 * 逐帧的主导平面会在桌面、地面、墙面之间来回跳（fr2 实测 300 条样本里 277 对相邻帧法向
 * 突变），所以按时间分段、按空间近邻都靠不住；而同一块物理平面的法向是恒定的，按法向聚类
 * 才能把它们收拢到一起。
 */
struct NormalCluster {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  std::vector<std::size_t> members;
};

std::vector<NormalCluster> clusterByNormal(const std::vector<DepthScaleSample>& samples,
                                           double cosLimit) {
  std::vector<NormalCluster> clusters;
  for (std::size_t index = 0; index < samples.size(); ++index) {
    const Eigen::Vector3d raw = samples[index].normalWorld;
    if (raw.norm() < 1e-9) {
      continue;
    }
    const Eigen::Vector3d normal = raw.normalized();
    std::size_t target = clusters.size();
    for (std::size_t cluster = 0; cluster < clusters.size(); ++cluster) {
      if (std::abs(clusters[cluster].normal.dot(normal)) >= cosLimit) {
        target = cluster;
        break;
      }
    }
    if (target == clusters.size()) {
      NormalCluster created;
      created.normal = normal;
      clusters.push_back(created);
    }
    clusters[target].members.push_back(index);
    // 族法向取成员均值，符号与已有方向对齐（避免 180° 翻转把一族劈成两半）。
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const std::size_t member : clusters[target].members) {
      const Eigen::Vector3d memberNormal = samples[member].normalWorld.normalized();
      const double sign = memberNormal.dot(clusters[target].normal) < 0.0 ? -1.0 : 1.0;
      sum += sign * memberNormal;
    }
    if (sum.norm() > 1e-9) {
      clusters[target].normal = sum.normalized();
    }
  }
  return clusters;
}

}  // namespace

std::vector<DepthScaleFit> estimateDepthScale(const std::vector<DepthScaleSample>& samples,
                                              const DepthScaleConfig& config) {
  std::vector<DepthScaleFit> fits;
  if (samples.size() < config.minInliers) {
    return fits;
  }

  // 第一遍：按法向聚类，只保留样本够多的族；每族算投影 `s = n·t` 与量测距离 `o` 的
  // 去均值统计量。模型 `o_i = c - k·s_i`，其中 k 对所有平面共享、c 每块平面一个。
  double numerator = 0.0;
  double denominator = 0.0;
  std::vector<NormalCluster> clusters = clusterByNormal(samples, config.normalCosLimit);
  std::vector<std::vector<double>> projections(clusters.size());
  for (std::size_t cluster = 0; cluster < clusters.size(); ++cluster) {
    const std::vector<std::size_t>& members = clusters[cluster].members;
    if (members.size() < config.minInliers) {
      continue;
    }
    const Eigen::Vector3d& normal = clusters[cluster].normal;
    double sumProjection = 0.0;
    double sumOffset = 0.0;
    for (const std::size_t member : members) {
      const double projection = normal.dot(samples[member].centerWorld);
      projections[cluster].push_back(projection);
      sumProjection += projection;
      sumOffset += samples[member].offsetMeters;
    }
    const double count = static_cast<double>(members.size());
    const double meanProjection = sumProjection / count;
    const double meanOffset = sumOffset / count;
    for (std::size_t position = 0; position < members.size(); ++position) {
      const double centred = projections[cluster][position] - meanProjection;
      numerator += centred * (samples[members[position]].offsetMeters - meanOffset);
      denominator += centred * centred;
    }
  }
  if (denominator < 1e-9) {
    return fits;
  }
  const double scale = -numerator / denominator;

  // 第二遍：按族算常数与残差。同一族里可能还有「平行但相距较远」的平面（例如桌面上方
  // 又有一层架子），用残差直方图把它们拆开。
  for (std::size_t cluster = 0; cluster < clusters.size(); ++cluster) {
    const std::vector<std::size_t>& members = clusters[cluster].members;
    if (members.size() < config.minInliers || projections[cluster].size() != members.size()) {
      continue;
    }
    const Eigen::Vector3d& normal = clusters[cluster].normal;
    std::vector<double> constants(members.size(), 0.0);
    for (std::size_t position = 0; position < members.size(); ++position) {
      constants[position] =
          samples[members[position]].offsetMeters + scale * projections[cluster][position];
    }
    std::vector<double> sorted = constants;
    std::sort(sorted.begin(), sorted.end());
    const double median = sorted[sorted.size() / 2];
    std::vector<std::size_t> inliers;
    inliers.reserve(members.size());
    double residualSum = 0.0;
    for (std::size_t position = 0; position < members.size(); ++position) {
      if (std::abs(constants[position] - median) > config.planeToleranceMeters) {
        continue;
      }
      inliers.push_back(position);
      const double residual = constants[position] - median;
      residualSum += residual * residual;
    }
    if (inliers.size() < config.minInliers) {
      continue;
    }
    double minProjection = 0.0;
    double maxProjection = 0.0;
    double meanProjection = 0.0;
    for (std::size_t position = 0; position < inliers.size(); ++position) {
      const double projection = projections[cluster][inliers[position]];
      if (position == 0) {
        minProjection = projection;
        maxProjection = projection;
      }
      minProjection = std::min(minProjection, projection);
      maxProjection = std::max(maxProjection, projection);
      meanProjection += projection;
    }
    meanProjection /= static_cast<double>(inliers.size());
    double totalSum = 0.0;
    for (std::size_t position = 0; position < inliers.size(); ++position) {
      const double delta = projections[cluster][inliers[position]] - meanProjection;
      totalSum += delta * delta;
    }

    DepthScaleFit fit;
    fit.normal = normal;
    fit.scale = scale;
    fit.samples = members.size();
    fit.used = inliers.size();
    fit.spanMeters = maxProjection - minProjection;
    fit.rmsMeters = std::sqrt(residualSum / static_cast<double>(inliers.size()));
    fit.explainedR2 = totalSum > 0.0 ? 1.0 - (residualSum / totalSum) : 0.0;
    if (totalSum > 0.0 && inliers.size() > 3) {
      fit.scaleError = fit.rmsMeters / std::sqrt(totalSum);
    }
    if (fit.spanMeters < config.minSpanMeters) {
      continue;
    }
    fits.push_back(fit);
  }

  std::sort(fits.begin(), fits.end(), [](const DepthScaleFit& left, const DepthScaleFit& right) {
    const double leftWeight = left.spanMeters * static_cast<double>(left.used);
    const double rightWeight = right.spanMeters * static_cast<double>(right.used);
    if (leftWeight != rightWeight) {
      return leftWeight > rightWeight;
    }
    return left.explainedR2 > right.explainedR2;
  });
  if (fits.size() > config.maxPlanes) {
    fits.resize(config.maxPlanes);
  }
  return fits;
}

}  // namespace sfc_slam::mapping
