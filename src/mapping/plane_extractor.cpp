/**
 * @file plane_extractor.cpp
 * @brief 主导平面提取：先把深度图按「深度连续」切成连通块，再在块内跑确定性 RANSAC。
 *
 * 全图 RANSAC 的问题是它不知道哪里是同一块物理平面：结构光深度图上散点也能凑出内点率
 * 50% 的平面（fr2 实测法向逐帧随机），于是「主导平面」在桌面、地面、墙面之间乱跳。切成
 * 连通块之后，每个候选平面都必须来自一块深度连续的表面，散点不会被跨表面连起来。
 */

#include "mapping/plane_extractor.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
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

/// 采样点：相机坐标系下的三维点，外加它在采样网格上的位置（用于连通域）。
struct Sample {
  Eigen::Vector3d point = Eigen::Vector3d::Zero();
  int row = 0;
  int column = 0;
};

/// 采样网格：把深度图按步长采样成「行 × 列」的格子，无效格深度记为 NaN。
struct Grid {
  int rows = 0;
  int columns = 0;
  int step = 1;
  std::vector<float> depth;
  std::vector<Eigen::Vector3d> points;
};

Grid sampleGrid(const cv::Mat& depthMeters, const camera::Camera& camera,
                const PlaneExtractorConfig& config) {
  Grid grid;
  if (depthMeters.empty() || depthMeters.type() != CV_32F) {
    return grid;
  }
  const int step = std::max(1, config.downsampleStep);
  const auto& intrinsics = camera.intrinsics();
  grid.step = step;
  grid.rows = (depthMeters.rows + step - 1) / step;
  grid.columns = (depthMeters.cols + step - 1) / step;
  const auto invalid = std::numeric_limits<float>::quiet_NaN();
  grid.depth.assign(static_cast<std::size_t>(grid.rows) * static_cast<std::size_t>(grid.columns),
                    invalid);
  grid.points.resize(grid.depth.size());
  for (int row = 0; row < grid.rows; ++row) {
    const int v = row * step;
    const auto* source = depthMeters.ptr<float>(v);
    for (int column = 0; column < grid.columns; ++column) {
      const int u = column * step;
      const float depth = source[u];
      if (!std::isfinite(depth) || depth <= static_cast<float>(config.minDepthMeters) ||
          depth >= static_cast<float>(config.maxDepthMeters)) {
        continue;
      }
      const std::size_t index = static_cast<std::size_t>(row) *
                                    static_cast<std::size_t>(grid.columns) +
                                static_cast<std::size_t>(column);
      grid.depth[index] = depth;
      const double z = static_cast<double>(depth);
      grid.points[index] =
          Eigen::Vector3d((static_cast<double>(u) - intrinsics.cx) / intrinsics.fx * z,
                          (static_cast<double>(v) - intrinsics.cy) / intrinsics.fy * z, z);
    }
  }
  return grid;
}

/// 两个相邻格子的深度是否算「连续」：容差同时取绝对量与相对量（远处噪声更大）。
bool connected(float left, float right, const PlaneExtractorConfig& config) {
  if (!std::isfinite(left) || !std::isfinite(right)) {
    return false;
  }
  const double tolerance = std::max(config.segmentToleranceMeters,
                                    config.segmentRelativeTolerance * static_cast<double>(
                                                                        std::min(left, right)));
  return std::abs(static_cast<double>(left) - static_cast<double>(right)) <= tolerance;
}

/// 按「深度连续」做四邻域连通域标记（BFS，标签从 1 开始，0 表示无标签）。
std::vector<int> labelComponents(const Grid& grid, const PlaneExtractorConfig& config,
                                 std::vector<std::size_t>& sizes) {
  const std::size_t total = grid.depth.size();
  std::vector<int> labels(total, 0);
  sizes.clear();
  sizes.push_back(0U);
  std::vector<std::size_t> stack;
  int next = 1;
  for (std::size_t start = 0; start < total; ++start) {
    if (labels[start] != 0 || !std::isfinite(grid.depth[start])) {
      continue;
    }
    const int label = next++;
    std::size_t count = 0;
    stack.clear();
    stack.push_back(start);
    labels[start] = label;
    while (!stack.empty()) {
      const std::size_t index = stack.back();
      stack.pop_back();
      ++count;
      const int row = static_cast<int>(index / static_cast<std::size_t>(grid.columns));
      const int column = static_cast<int>(index % static_cast<std::size_t>(grid.columns));
      const float here = grid.depth[index];
      const int neighbours[4][2] = {{row - 1, column}, {row + 1, column},
                                    {row, column - 1}, {row, column + 1}};
      for (const auto& neighbour : neighbours) {
        if (neighbour[0] < 0 || neighbour[0] >= grid.rows || neighbour[1] < 0 ||
            neighbour[1] >= grid.columns) {
          continue;
        }
        const std::size_t other = static_cast<std::size_t>(neighbour[0]) *
                                      static_cast<std::size_t>(grid.columns) +
                                  static_cast<std::size_t>(neighbour[1]);
        if (labels[other] != 0 || !connected(here, grid.depth[other], config)) {
          continue;
        }
        labels[other] = label;
        stack.push_back(other);
      }
    }
    sizes.push_back(count);
  }
  return labels;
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

/// 在给定点集上下标范围内跑 RANSAC，返回内点最多的平面（未精修）。
struct RansacResult {
  Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
  double offset = 0.0;
  std::vector<std::size_t> inliers;
};

std::optional<RansacResult> runRansac(const std::vector<Eigen::Vector3d>& points,
                                      const std::vector<std::size_t>& indices, int iterations,
                                      double tolerance, Lcg& rng) {
  if (indices.size() < 3U || iterations <= 0) {
    return std::nullopt;
  }
  RansacResult best;
  best.inliers.clear();
  std::vector<std::size_t> inliers;
  inliers.reserve(indices.size());
  for (int iteration = 0; iteration < iterations; ++iteration) {
    const std::size_t first = indices[rng.next(indices.size())];
    const std::size_t second = indices[rng.next(indices.size())];
    const std::size_t third = indices[rng.next(indices.size())];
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
    for (const std::size_t index : indices) {
      if (std::abs(normal->dot(points[index]) - offset) <= tolerance) {
        inliers.push_back(index);
      }
    }
    if (inliers.size() <= best.inliers.size()) {
      continue;
    }
    best.normal = *normal;
    best.offset = offset;
    best.inliers = inliers;
  }
  if (best.inliers.empty()) {
    return std::nullopt;
  }
  return best;
}

/// 用内点重算质心与法向（最小奇异向量），并把法向统一指向相机。
bool refinePlane(const std::vector<Eigen::Vector3d>& points,
                 const std::vector<std::size_t>& inliers, Eigen::Vector3d& normal,
                 double& offset) {
  if (inliers.size() < 3U) {
    return false;
  }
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
    return false;
  }
  Eigen::Vector3d refined = solver.eigenvectors().col(0).normalized();
  // 法向统一指向相机：相机在原点，平面上的点都在 +z，令 normal·centroid < 0。
  if (refined.dot(centroid) > 0.0) {
    refined = -refined;
  }
  normal = refined;
  offset = refined.dot(centroid);
  return true;
}

/// 内点集合里点到平面的最大偏差，用来确认「这块真的平」。
double maxDeviation(const std::vector<Eigen::Vector3d>& points,
                    const std::vector<std::size_t>& inliers, const Eigen::Vector3d& normal,
                    double offset) {
  double worst = 0.0;
  for (const std::size_t index : inliers) {
    worst = std::max(worst, std::abs(normal.dot(points[index]) - offset));
  }
  return worst;
}

}  // namespace

std::optional<PlaneObservation> extractDominantPlane(const cv::Mat& depthMeters,
                                                     const camera::Camera& camera,
                                                     const PlaneExtractorConfig& config) {
  if (!(config.distanceToleranceMeters > 0.0) || config.ransacIterations <= 0 ||
      config.minInliers == 0U) {
    throw std::invalid_argument("平面提取参数非法：容差/迭代次数/内点下限都必须为正");
  }
  if (!(config.segmentToleranceMeters > 0.0) || !(config.segmentRelativeTolerance >= 0.0)) {
    throw std::invalid_argument("平面提取参数非法：连通域容差必须为正、相对容差必须非负");
  }
  const Grid grid = sampleGrid(depthMeters, camera, config);
  if (grid.rows == 0 || grid.columns == 0) {
    return std::nullopt;
  }

  // 全部有效采样点（回退路径与「有效点数」统计都用它）。
  std::vector<std::size_t> valid;
  valid.reserve(grid.depth.size());
  for (std::size_t index = 0; index < grid.depth.size(); ++index) {
    if (std::isfinite(grid.depth[index])) {
      valid.push_back(index);
    }
  }
  if (valid.size() < std::max<std::size_t>(config.minInliers, 3U)) {
    return std::nullopt;
  }

  Lcg rng(0x5F3759DFU);
  std::optional<PlaneObservation> best;
  std::size_t bestInliers = 0;

  if (config.segmentFirst) {
    std::vector<std::size_t> sizes;
    const std::vector<int> labels = labelComponents(grid, config, sizes);
    std::vector<std::vector<std::size_t>> members(sizes.size());
    for (const std::size_t index : valid) {
      const int label = labels[index];
      if (label <= 0) {
        continue;
      }
      members[static_cast<std::size_t>(label)].push_back(index);
    }
    for (std::size_t label = 1; label < members.size(); ++label) {
      const std::vector<std::size_t>& indices = members[label];
      if (indices.size() < config.minComponentCells) {
        continue;
      }
      const std::optional<RansacResult> candidate =
          runRansac(grid.points, indices, config.componentRansacIterations,
                    config.distanceToleranceMeters, rng);
      if (!candidate.has_value()) {
        continue;
      }
      Eigen::Vector3d normal = candidate->normal;
      double offset = candidate->offset;
      if (!refinePlane(grid.points, candidate->inliers, normal, offset)) {
        continue;
      }
      const auto planarInliers = static_cast<double>(candidate->inliers.size());
      const double ratio = planarInliers / static_cast<double>(indices.size());
      if (ratio < config.minComponentInlierRatio ||
          candidate->inliers.size() < config.minInliers) {
        continue;
      }
      if (maxDeviation(grid.points, candidate->inliers, normal, offset) >
          config.distanceToleranceMeters) {
        continue;
      }
      if (candidate->inliers.size() <= bestInliers) {
        continue;
      }
      bestInliers = candidate->inliers.size();
      PlaneObservation observation;
      observation.normalCamera = normal;
      observation.offsetMeters = offset;
      observation.inlierCount = candidate->inliers.size();
      // 比例按「全图有效点」算：它表示这块平面占画面的份额，与统计口径一致。
      observation.inlierRatio = static_cast<double>(candidate->inliers.size()) /
                                static_cast<double>(valid.size());
      best = observation;
      spdlog::debug(
          "PlaneExtractor: 连通块 {} 格（占有效点 {:.1f}%），平面内点 {}/{}（块内 {:.0f}%）",
          indices.size(), 100.0 * static_cast<double>(indices.size()) /
                               static_cast<double>(valid.size()),
          candidate->inliers.size(), valid.size(), ratio * 100.0);
    }
  }

  if (!best.has_value() && config.fallbackToGlobal) {
    // 回退：整幅图跑一次 RANSAC（连通域切得太碎时至少还能给出旧行为）。
    const std::optional<RansacResult> candidate =
        runRansac(grid.points, valid, config.ransacIterations, config.distanceToleranceMeters, rng);
    if (candidate.has_value() && candidate->inliers.size() >= config.minInliers) {
      Eigen::Vector3d normal = candidate->normal;
      double offset = candidate->offset;
      if (refinePlane(grid.points, candidate->inliers, normal, offset)) {
        const double ratio =
            static_cast<double>(candidate->inliers.size()) / static_cast<double>(valid.size());
        if (ratio >= config.minInlierRatio) {
          PlaneObservation observation;
          observation.normalCamera = normal;
          observation.offsetMeters = offset;
          observation.inlierCount = candidate->inliers.size();
          observation.inlierRatio = ratio;
          best = observation;
          spdlog::debug("PlaneExtractor: 回退到全图 RANSAC，内点 {}/{}（{:.1f}%）",
                        candidate->inliers.size(), valid.size(), ratio * 100.0);
        }
      }
    }
  }

  if (!best.has_value()) {
    return std::nullopt;
  }
  spdlog::debug("PlaneExtractor: 主导平面 法向 ({:.3f}, {:.3f}, {:.3f})，内点 {}（{:.1f}%）",
                best->normalCamera.x(), best->normalCamera.y(), best->normalCamera.z(),
                best->inlierCount, best->inlierRatio * 100.0);
  return best;
}

}  // namespace sfc_slam::mapping
