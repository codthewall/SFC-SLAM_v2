#include "system/dense_map_geometry.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace sfc_slam::system::dense {
namespace {

/// 体素坐标打包位宽：21 位/轴，2 cm 体素下覆盖 ±419 m，远超桌面场景。
constexpr int kVoxelBits = 21;
constexpr std::int64_t kVoxelBias = std::int64_t{1} << (kVoxelBits - 1);
constexpr std::int64_t kVoxelMask = (std::int64_t{1} << kVoxelBits) - 1;
/// 邻域不足一对反向体素时的法向兜底：光轴方向，保证法向与点等长。
const Eigen::Vector3f kFallbackNormal(0.0F, 0.0F, 1.0F);

/// 采样点 → 体素累积。同一体素多次观测在这里相加，除平均在 `emitVertices` 里做。
void fuseFrames(const std::vector<FrameContribution>& contributions, double voxelSizeMeters,
                std::unordered_map<std::uint64_t, VoxelAccum>& voxels) {
  const double inverseVoxel = 1.0 / voxelSizeMeters;
  for (const FrameContribution& contribution : contributions) {
    if (contribution.frame == nullptr) {
      continue;
    }
    const utils::Mat4& pose = contribution.pose;
    const auto& points = contribution.frame->cameraPoints;
    const auto& colors = contribution.frame->colors;
    for (std::size_t index = 0; index < points.size(); ++index) {
      const Eigen::Vector3d cameraPoint = points[index].cast<double>();
      const Eigen::Vector3d world =
          pose.block<3, 3>(0, 0) * cameraPoint + pose.block<3, 1>(0, 3);
      const Eigen::Vector3i coord(static_cast<int>(std::floor(world.x() * inverseVoxel)),
                                 static_cast<int>(std::floor(world.y() * inverseVoxel)),
                                 static_cast<int>(std::floor(world.z() * inverseVoxel)));
      VoxelAccum& accum = voxels[voxelKey(coord)];
      accum.coord = coord;
      accum.positionSum += world;
      accum.colorSum += colors[index].cast<double>();
      ++accum.count;
    }
  }
}

/// 按观测次数降序裁剪到上限：观测多的体素更可信，也更不可能是深度边缘噪声。
void cullToLimit(std::vector<std::pair<std::uint64_t, const VoxelAccum*>>& accepted,
                 std::size_t maxPoints) {
  if (accepted.size() <= maxPoints) {
    return;
  }
  std::partial_sort(accepted.begin(), accepted.begin() + static_cast<std::ptrdiff_t>(maxPoints),
                    accepted.end(), [](const auto& left, const auto& right) {
                      return left.second->count > right.second->count;
                    });
  accepted.resize(maxPoints);
}

/// 体素累积 → 顶点（位置取观测平均、颜色取观测平均）+ 体素索引表。
///
/// `cellCoords` 与 `snapshot.points` 同序同长：求法向与三角化都要按顶点索引回查它
/// 所在体素，顺序一旦错开就会连出横跨场景的三角形。
void emitVertices(const std::unordered_map<std::uint64_t, VoxelAccum>& voxels,
                  const DenseMapConfig& config, DenseMapSnapshot& snapshot,
                  std::unordered_map<std::uint64_t, std::uint32_t>& grid,
                  std::vector<Eigen::Vector3i>& cellCoords) {
  std::vector<std::pair<std::uint64_t, const VoxelAccum*>> accepted;
  accepted.reserve(voxels.size());
  const auto minimum = static_cast<std::uint32_t>(std::max(1, config.minObservations));
  for (const auto& entry : voxels) {
    if (entry.second.count >= minimum) {
      accepted.emplace_back(entry.first, &entry.second);
    }
  }
  cullToLimit(accepted, config.maxPoints);

  snapshot.points.reserve(accepted.size());
  snapshot.colors.reserve(accepted.size());
  cellCoords.reserve(accepted.size());
  for (const auto& entry : accepted) {
    const VoxelAccum& accum = *entry.second;
    const double inverse = 1.0 / static_cast<double>(accum.count);
    snapshot.points.push_back((accum.positionSum * inverse).cast<float>());
    snapshot.colors.push_back((accum.colorSum * inverse).cast<float>());
    cellCoords.push_back(accum.coord);
    grid.emplace(entry.first, static_cast<std::uint32_t>(snapshot.points.size() - 1));
  }
}

/// 用 6 邻域的有向差分估法向；邻居不足时退回光轴方向。
void computeNormals(DenseMapSnapshot& snapshot, const std::vector<Eigen::Vector3i>& cellCoords,
                    const std::unordered_map<std::uint64_t, std::uint32_t>& grid) {
  snapshot.normals.assign(snapshot.points.size(), kFallbackNormal);
  static constexpr int kAxes[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (std::size_t index = 0; index < cellCoords.size(); ++index) {
    const Eigen::Vector3i& coord = cellCoords[index];
    Eigen::Vector3f normal = Eigen::Vector3f::Zero();
    for (const auto& axis : kAxes) {
      const Eigen::Vector3i step(axis[0], axis[1], axis[2]);
      const bool positive = grid.count(voxelKey(coord + step)) > 0;
      const bool negative = grid.count(voxelKey(coord - step)) > 0;
      if (positive != negative) {
        if (positive) {
          normal += step.cast<float>();
        } else {
          normal -= step.cast<float>();
        }
      }
    }
    const float length = normal.norm();
    if (length > 1.0e-6F) {
      snapshot.normals[index] = normal / length;
    }
  }
}

/// 邻接体素两两配对成四边形再拆两个三角形：不做 marching cubes，够看且不要法向插值。
void emitTriangles(DenseMapSnapshot& snapshot, const std::vector<Eigen::Vector3i>& cellCoords,
                   const std::unordered_map<std::uint64_t, std::uint32_t>& grid) {
  static constexpr int kPairs[3][2][3] = {{{1, 0, 0}, {0, 1, 0}},
                                          {{0, 1, 0}, {0, 0, 1}},
                                          {{0, 0, 1}, {1, 0, 0}}};
  for (std::size_t index = 0; index < cellCoords.size(); ++index) {
    const Eigen::Vector3i& coord = cellCoords[index];
    for (const auto& pair : kPairs) {
      const Eigen::Vector3i first(pair[0][0], pair[0][1], pair[0][2]);
      const Eigen::Vector3i second(pair[1][0], pair[1][1], pair[1][2]);
      const auto a = grid.find(voxelKey(coord + first));
      const auto b = grid.find(voxelKey(coord + second));
      const auto c = grid.find(voxelKey(coord + first + second));
      if (a == grid.end() || b == grid.end() || c == grid.end()) {
        continue;
      }
      snapshot.triangleIndices.push_back(static_cast<std::uint32_t>(index));
      snapshot.triangleIndices.push_back(a->second);
      snapshot.triangleIndices.push_back(b->second);
      snapshot.triangleIndices.push_back(a->second);
      snapshot.triangleIndices.push_back(c->second);
      snapshot.triangleIndices.push_back(b->second);
    }
  }
  snapshot.hasMesh = !snapshot.triangleIndices.empty();
}

}  // namespace

std::uint64_t voxelKey(const Eigen::Vector3i& coord) {
  const auto pack = [](int value) {
    return static_cast<std::uint64_t>(static_cast<std::int64_t>(value) + kVoxelBias) &
           static_cast<std::uint64_t>(kVoxelMask);
  };
  return (pack(coord.x()) << (2 * kVoxelBits)) | (pack(coord.y()) << kVoxelBits) | pack(coord.z());
}

DenseMapSnapshot buildSnapshot(const std::vector<FrameContribution>& contributions,
                               const DenseMapConfig& config) {
  DenseMapSnapshot snapshot;
  std::unordered_map<std::uint64_t, VoxelAccum> voxels;
  fuseFrames(contributions, config.voxelSizeMeters, voxels);

  std::unordered_map<std::uint64_t, std::uint32_t> grid;
  std::vector<Eigen::Vector3i> cellCoords;
  emitVertices(voxels, config, snapshot, grid, cellCoords);
  if (config.buildMesh) {
    computeNormals(snapshot, cellCoords, grid);
    emitTriangles(snapshot, cellCoords, grid);
  }
  return snapshot;
}

}  // namespace sfc_slam::system::dense
