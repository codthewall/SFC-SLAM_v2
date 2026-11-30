/**
 * @file plane_extractor.cpp
 * @brief 主导平面提取：先降采样成点集，再用确定性 RANSAC 找内点最多的平面。
 */

#include "mapping/plane_extractor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <spdlog/spdlog.h>

#include "camera/camera.h"

namespace sfc_slam::mapping {
namespace {

/// 固定种子的线性同余发生器：RANSAC 采样必须可复现（见头文件里「确定性」一节）。
class Lcg {
 public:
  explicit Lcg(std::uint32_t seed) : mState(seed == 0U ? 1U : seed) {}

  /// 返回 `[0, bound)` 内的整数；`bound` 为 0 时返回 0。
  [[nodiscard]] std::size_t next(std::size_t bound) {
    mState = mState * 1664525U + 1013904223U;
    if (bound == 0U) {
      return 0U;
    }
    return static_cast<std::size_t>(mState % static_cast<std::uint32_t>(bound));
  }

 private:
  std::uint32_t mState;
};

/// 把深度图按步长采成相机坐标系下的点云。
std::vector<Eigen::Vector3d> samplePoints(const cv::Mat& depthMeters, const camera::Camera& camera,
                                          const PlaneExtractorConfig& config) {
  std::vector<Eigen::Vector3d> points;
  if (depthMeters.empty() || depthMeters.type() != CV_32F) {
    return points;
  }
  const auto& intrinsics = camera.intrinsics();
  const int step = std::max(1, config.downsampleStep);
  points.reserve(static_cast<std::size_t>(depthMeters.rows / step + 1) *
                 static_cast<std::size_t>(depthMeters.cols / step + 1));
  for (int v = 0; v < depthMeters.rows; v += step) {
    const auto* row = depthMeters.ptr<float>(v);
    for (int u = 0; u < depthMeters.cols; u += step) {
      const float depth = row[u];
      if (!std::isfinite(depth) || depth <= static_cast<float>(config.minDepthMeters) ||
          depth >= static_cast<float>(config.maxDepthMeters)) {
        continue;
      }
      const double z = static_cast<double>(depth);
      points.emplace_back((static_cast<double>(u) - intrinsics.cx) / intrinsics.fx * z,
                          (static_cast<double>(v) - intrinsics.cy) / intrinsics.fy * z, z);
    }
  }
  return points;
}

/// 由三个点求单位法向；三点共线或退化时返回 `std::nullopt`。
std::optional<Eigen::Vector3d> normalOf(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                                        const Eigen::Vector3d& c) {
  const Eigen::Vector3d normal = (b - a).cross(c - a);
  const double norm = normal.norm();
  if (!(norm > 1e-9)) {
    return std::nullopt;
  }
  return normal / norm;
}

}  // namespace

std::optional<PlaneObservation> extractDominantPlane(const cv::Mat& depthMeters,
                                                     const camera::Camera& camera,
                                                     const PlaneExtractorConfig& config) {
  if (!(config.distanceToleranceMeters > 0.0) || config.ransacIterations <= 0 ||
      config.minInliers == 0U) {
    throw std::invalid_argument("平面提取参数非法：容差/迭代次数/内点下限都必须为正");
  }
  const std::vector<Eigen::Vector3d> points = samplePoints(depthMeters, camera, config);
  if (points.size() < std::max<std::size_t>(config.minInliers, 3U)) {
    return std::nullopt;
  }

  Lcg rng(0x5F3759DFU);
  PlaneObservation best;
  best.inlierCount = 0;
  std::vector<std::size_t> inliers;
  inliers.reserve(points.size());
  for (int iteration = 0; iteration < config.ransacIterations; ++iteration) {
    const std::size_t first = rng.next(points.size());
    const std::size_t second = rng.next(points.size());
    const std::size_t third = rng.next(points.size());
    if (first == second || second == third || first == third) {
      continue;
    }
    const std::optional<Eigen::Vector3d> normal =
        normalOf(points[first], points[second], points[third]);
    if (!normal.has_value()) {
      continue;
    }
    const double offset = normal->dot(points[first]);
    inliers.clear();
    for (std::size_t index = 0; index < points.size(); ++index) {
      if (std::abs(normal->dot(points[index]) - offset) <= config.distanceToleranceMeters) {
        inliers.push_back(index);
      }
    }
    if (inliers.size() <= best.inlierCount) {
      continue;
    }
    best.normalCamera = *normal;
    best.offsetMeters = offset;
    best.inlierCount = inliers.size();
  }

  if (best.inlierCount < config.minInliers) {
    return std::nullopt;
  }
  best.inlierRatio =
      static_cast<double>(best.inlierCount) / static_cast<double>(points.size());
  if (best.inlierRatio < config.minInlierRatio) {
    return std::nullopt;
  }

  // 用内点重算一次质心与法向，消掉「三个随机点决定法向」的采样误差。
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const std::size_t index : inliers) {
    centroid += points[index];
  }
  centroid /= static_cast<double>(inliers.size());
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const std::size_t index : inliers) {
    const Eigen::Vector3d delta = points[index] - centroid;
    scatter += delta * delta.transpose();
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter);
  if (solver.info() != Eigen::Success) {
    return std::nullopt;
  }
  Eigen::Vector3d refined = solver.eigenvectors().col(0).normalized();
  // 法向统一指向相机：相机在原点，平面上的点都在 +z，令 normal·centroid < 0。
  if (refined.dot(centroid) > 0.0) {
    refined = -refined;
  }
  best.normalCamera = refined;
  best.offsetMeters = refined.dot(centroid);
  spdlog::debug("PlaneExtractor: 主导平面 法向 ({:.3f}, {:.3f}, {:.3f})，内点 {}/{}（{:.1f}%）",
                refined.x(), refined.y(), refined.z(), best.inlierCount, points.size(),
                best.inlierRatio * 100.0);
  return best;
}

}  // namespace sfc_slam::mapping
