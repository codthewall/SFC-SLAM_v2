/**
 * @file tsdf_map.cpp
 * @brief 离线 TSDF 融合 + 帧间 ICP 精化：把稠密点云升级成「有表面的地图」，并顺手把轨迹往几何上贴。
 *
 * 两个独立能力，一个程序里跑：
 *  1. `--icp`：对相邻两帧做 point-to-plane ICP（投影数据关联），把相对位姿重估一遍，
 *     从头累积出精化轨迹。SLAM 的逐帧位姿是「对稀疏特征的重投影最优」，不是
 *     「对稠密深度最优」，这一步把后者接上去。
 *  2. TSDF 融合：沿像素射线在 `depth ± truncation` 内行走，更新体素的截断符号距离
 *     与权重，最后取 |sdf| 小的体素作为表面。
 */

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

using sfc_slam::io::Frame;
using sfc_slam::io::Settings;
using sfc_slam::io::TrajectorySample;
using sfc_slam::io::TumRgbdSource;
using sfc_slam::io::TumRgbdSourceConfig;
using sfc_slam::utils::Mat4;

constexpr double kAssociationToleranceSeconds = 0.02;

/// 体素键：每轴 21 位（±1000 m 范围，1 cm 分辨率足够 desk 场景）。
std::uint64_t voxelKey(int x, int y, int z) {
  constexpr std::uint64_t kOffset = 1U << 20;
  constexpr std::uint64_t kMask = (1U << 21) - 1U;
  return ((static_cast<std::uint64_t>(x) + kOffset) & kMask) |
         (((static_cast<std::uint64_t>(y) + kOffset) & kMask) << 21) |
         (((static_cast<std::uint64_t>(z) + kOffset) & kMask) << 42);
}

struct Voxel {
  float sdf = 0.0F;
  float weight = 0.0F;
  float r = 0.0F;
  float g = 0.0F;
  float b = 0.0F;
};

struct Options {
  std::string trajectory;
  std::string refinedOut;
  std::string plyOut = "results/tsdf_mesh.ply";
  std::string previewOut = "results/tsdf_preview.csv";
  double voxelMeters = 0.01;
  double truncationMeters = 0.04;
  int pixelStride = 2;
  bool icp = false;
  int icpIterations = 8;
  int icpStride = 10;
  int icpAnchorFrames = 0;
  int icpBlendWindow = 20;
  double icpMaxDistanceMeters = 0.10;
  std::size_t maxPoints = 400000;
};

/// 相机坐标系下的点 + 法向（ICP 用）。
struct Cloud {
  std::vector<Eigen::Vector3d> points;
  std::vector<Eigen::Vector3d> normals;
};

/// 从深度图生成带法向的点云：法向用邻域差分求，避免额外依赖。
Cloud cloudFromDepth(const cv::Mat& depthMeters, const sfc_slam::camera::CameraIntrinsics& k,
                     int stride, double maxDepth) {
  Cloud cloud;
  const int rows = depthMeters.rows;
  const int cols = depthMeters.cols;
  auto backproject = [&](int u, int v, Eigen::Vector3d& out) {
    if (u < 0 || v < 0 || u >= cols || v >= rows) {
      return false;
    }
    const float d = depthMeters.at<float>(v, u);
    if (!std::isfinite(d) || d <= 0.1F || d >= static_cast<float>(maxDepth)) {
      return false;
    }
    const double z = static_cast<double>(d);
    out = Eigen::Vector3d((static_cast<double>(u) - k.cx) / k.fx * z,
                          (static_cast<double>(v) - k.cy) / k.fy * z, z);
    return true;
  };
  for (int v = stride; v < rows - stride; v += stride) {
    for (int u = stride; u < cols - stride; u += stride) {
      Eigen::Vector3d center;
      if (!backproject(u, v, center)) {
        continue;
      }
      Eigen::Vector3d left;
      Eigen::Vector3d right;
      Eigen::Vector3d up;
      Eigen::Vector3d down;
      if (!backproject(u - stride, v, left) || !backproject(u + stride, v, right) ||
          !backproject(u, v - stride, up) || !backproject(u, v + stride, down)) {
        continue;
      }
      const Eigen::Vector3d normal = (right - left).cross(down - up);
      const double norm = normal.norm();
      if (!(norm > 1e-9)) {
        continue;
      }
      Eigen::Vector3d unit = normal / norm;
      if (unit.dot(center) > 0.0) {
        unit = -unit;
      }
      cloud.points.push_back(center);
      cloud.normals.push_back(unit);
    }
  }
  return cloud;
}

/// 点云按当前相对位姿变到参考帧坐标系。
Cloud transformCloud(const Cloud& cloud, const Mat4& transform) {
  Cloud out;
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  const Eigen::Vector3d translation = transform.block<3, 1>(0, 3);
  out.points.reserve(cloud.points.size());
  out.normals.reserve(cloud.normals.size());
  for (std::size_t index = 0; index < cloud.points.size(); ++index) {
    out.points.push_back(rotation * cloud.points[index] + translation);
    out.normals.push_back(rotation * cloud.normals[index]);
  }
  return out;
}

/// 目标点云的均匀网格索引：把最近邻从「全量扫描」降到「27 个邻格」。
class CloudIndex {
 public:
  CloudIndex(const Cloud& cloud, double cellMeters)
      : mCloud(cloud), mCell(cellMeters > 1e-6 ? cellMeters : 0.05) {
    for (std::size_t index = 0; index < mCloud.points.size(); ++index) {
      const Eigen::Vector3d& point = mCloud.points[index];
      mBuckets[key(cellIndex(point.x()), cellIndex(point.y()), cellIndex(point.z()))].push_back(
          static_cast<std::uint32_t>(index));
    }
  }

  /// 返回最近邻下标与距离；超过 `maxDistance` 视为无匹配。
  [[nodiscard]] std::optional<std::pair<std::size_t, double>> nearest(
      const Eigen::Vector3d& query, double maxDistance) const {
    const int cx = cellIndex(query.x());
    const int cy = cellIndex(query.y());
    const int cz = cellIndex(query.z());
    std::optional<std::pair<std::size_t, double>> best;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          const auto found = mBuckets.find(key(cx + dx, cy + dy, cz + dz));
          if (found == mBuckets.end()) {
            continue;
          }
          for (const std::uint32_t index : found->second) {
            const double distance = (mCloud.points[index] - query).norm();
            if (distance <= maxDistance && (!best.has_value() || distance < best->second)) {
              best = std::make_pair(static_cast<std::size_t>(index), distance);
            }
          }
        }
      }
    }
    return best;
  }

 private:
  [[nodiscard]] int cellIndex(double value) const {
    return static_cast<int>(std::floor(value / mCell));
  }
  [[nodiscard]] static std::uint64_t key(int x, int y, int z) {
    constexpr std::uint64_t kOffset = 1U << 20;
    constexpr std::uint64_t kMask = (1U << 21) - 1U;
    return ((static_cast<std::uint64_t>(x) + kOffset) & kMask) |
           (((static_cast<std::uint64_t>(y) + kOffset) & kMask) << 21) |
           (((static_cast<std::uint64_t>(z) + kOffset) & kMask) << 42);
  }

  const Cloud& mCloud;
  double mCell;
  std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> mBuckets;
};

/// point-to-plane ICP：把 `source` 贴到 `target` 上，返回 `T_target_source`。
std::optional<Mat4> icpPointToPlane(const Cloud& source, const Cloud& target, int iterations,
                                    double maxDistanceMeters) {
  if (source.points.empty() || target.points.empty()) {
    return std::nullopt;
  }
  const CloudIndex index(target, maxDistanceMeters);
  Mat4 transform = sfc_slam::utils::identityTransform();
  for (int iteration = 0; iteration < iterations; ++iteration) {
    Eigen::Matrix<double, 6, 6> hessian = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> gradient = Eigen::Matrix<double, 6, 1>::Zero();
    std::size_t pairs = 0;
    for (const Eigen::Vector3d& point : source.points) {
      const Eigen::Vector3d current =
          transform.block<3, 3>(0, 0) * point + transform.block<3, 1>(0, 3);
      const auto match = index.nearest(current, maxDistanceMeters);
      if (!match.has_value()) {
        continue;
      }
      const Eigen::Vector3d& normal = target.normals[match->first];
      const double residual = normal.dot(current - target.points[match->first]);
      Eigen::Matrix<double, 6, 1> jacobian;
      jacobian.head<3>() = current.cross(normal);
      jacobian.tail<3>() = normal;
      hessian += jacobian * jacobian.transpose();
      gradient += jacobian * residual;
      ++pairs;
    }
    if (pairs < 50U) {
      return std::nullopt;
    }
    const Eigen::Matrix<double, 6, 1> delta = hessian.ldlt().solve(-gradient);
    if (!delta.allFinite()) {
      return std::nullopt;
    }
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(delta.head<3>().norm(), delta.head<3>().normalized()).toRotationMatrix();
    Mat4 increment = sfc_slam::utils::identityTransform();
    increment.block<3, 3>(0, 0) = rotation;
    increment.block<3, 1>(0, 3) = delta.tail<3>();
    transform = increment * transform;
    if (delta.norm() < 1e-6) {
      break;
    }
  }
  return transform;
}

/// 沿射线积 TSDF。
void integrate(const Frame& frame, const Mat4& pose, const sfc_slam::camera::CameraIntrinsics& k,
               const Options& options, std::unordered_map<std::uint64_t, Voxel>& voxels) {
  const Mat4 inverse = sfc_slam::utils::se3Inverse(pose);
  const double voxel = options.voxelMeters;
  const double truncation = options.truncationMeters;
  for (int v = 0; v < frame.depthMeters.rows; v += options.pixelStride) {
    const float* depthRow = frame.depthMeters.ptr<float>(v);
    const cv::Vec3b* colorRow = frame.color.ptr<cv::Vec3b>(v);
    for (int u = 0; u < frame.depthMeters.cols; u += options.pixelStride) {
      const float depth = depthRow[u];
      if (!std::isfinite(depth) || depth <= 0.1F) {
        continue;
      }
      const double z = static_cast<double>(depth);
      const Eigen::Vector3d ray((static_cast<double>(u) - k.cx) / k.fx,
                                (static_cast<double>(v) - k.cy) / k.fy, 1.0);
      const double rayLength = ray.norm();
      const Eigen::Vector3d direction = (pose.block<3, 3>(0, 0) * ray) / rayLength;
      const Eigen::Vector3d origin = pose.block<3, 1>(0, 3);
      const double surfaceDistance = z * rayLength;
      // 必须沿世界射线以「世界体素步长」行走：按相机 z 的偏移行走时，一步跨过的世界距离随
      // 视线角度变化，会漏掉大量体素，表面出现一格一格的条纹与空洞（实测过）。
      for (double offset = -truncation; offset <= truncation; offset += voxel) {
        const Eigen::Vector3d worldPoint = origin + direction * (surfaceDistance + offset);
        const int ix = static_cast<int>(std::floor(worldPoint.x() / voxel));
        const int iy = static_cast<int>(std::floor(worldPoint.y() / voxel));
        const int iz = static_cast<int>(std::floor(worldPoint.z() / voxel));
        const std::uint64_t key = voxelKey(ix, iy, iz);
        Voxel& cell = voxels[key];
        const float sdf = static_cast<float>(offset / truncation);
        const float weight = 1.0F;
        const float updated = (cell.sdf * cell.weight + sdf * weight) / (cell.weight + weight);
        cell.sdf = std::clamp(updated, -1.0F, 1.0F);
        cell.r = (cell.r * cell.weight + static_cast<float>(colorRow[u][2])) / (cell.weight + weight);
        cell.g = (cell.g * cell.weight + static_cast<float>(colorRow[u][1])) / (cell.weight + weight);
        cell.b = (cell.b * cell.weight + static_cast<float>(colorRow[u][0])) / (cell.weight + weight);
        cell.weight += weight;
      }
    }
  }
}

void writePly(const std::string& path,
              const std::vector<std::array<float, 6>>& points) {
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size()
      << "\nproperty float x\nproperty float y\nproperty float z\n"
         "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for (const std::array<float, 6>& point : points) {
    out.write(reinterpret_cast<const char*>(&point[0]), 3 * sizeof(float));
    const unsigned char rgb[3] = {static_cast<unsigned char>(std::clamp(point[3], 0.0F, 255.0F)),
                                  static_cast<unsigned char>(std::clamp(point[4], 0.0F, 255.0F)),
                                  static_cast<unsigned char>(std::clamp(point[5], 0.0F, 255.0F))};
    out.write(reinterpret_cast<const char*>(rgb), 3);
  }
}

std::optional<Options> parseOptions(int argc, char** argv) {
  if (argc < 2) {
    return std::nullopt;
  }
  Options options;
  for (int index = 2; index < argc; ++index) {
    const std::string flag = argv[index];
    const auto next = [&](std::string& target) {
      if (index + 1 < argc) {
        target = argv[++index];
      }
    };
    if (flag == "--trajectory") {
      next(options.trajectory);
    } else if (flag == "--refined-out") {
      next(options.refinedOut);
    } else if (flag == "--out") {
      next(options.plyOut);
    } else if (flag == "--preview") {
      next(options.previewOut);
    } else if (flag == "--voxel") {
      std::string value;
      next(value);
      options.voxelMeters = std::stod(value);
    } else if (flag == "--icp") {
      options.icp = true;
    } else if (flag == "--icp-blend") {
      std::string value;
      next(value);
      options.icpBlendWindow = std::stoi(value);
    } else if (flag == "--icp-anchor") {
      std::string value;
      next(value);
      options.icpAnchorFrames = std::stoi(value);
    } else if (flag == "--icp-stride") {
      std::string value;
      next(value);
      options.icpStride = std::stoi(value);
    } else if (flag == "--icp-iterations") {
      std::string value;
      next(value);
      options.icpIterations = std::stoi(value);
    }
  }
  return options;
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> parsed = parseOptions(argc, argv);
  if (!parsed.has_value()) {
    std::cerr << "用法: sfc_tsdf_map <settings.yaml> --trajectory PATH [--icp] [--refined-out PATH] "
                 "[--out PLY] [--preview CSV] [--voxel M]\n";
    return 2;
  }
  const Options& options = *parsed;
  const sfc_slam::io::SettingsResult loaded = sfc_slam::io::loadSettings(argv[1]);
  if (const auto* errors = std::get_if<sfc_slam::io::SettingsErrors>(&loaded)) {
    std::cerr << sfc_slam::io::describeErrors(*errors) << "\n";
    return 1;
  }
  const Settings& settings = std::get<Settings>(loaded);

  const auto trajectory = sfc_slam::io::parseTrajectoryFile(options.trajectory);
  if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&trajectory)) {
    for (const auto& error : *errors) {
      spdlog::error("轨迹读取失败：{}", error.describe());
    }
    return 1;
  }
  const std::vector<TrajectorySample>& samples = std::get<std::vector<TrajectorySample>>(trajectory);
  spdlog::info("轨迹 {} 条，来自 {}", samples.size(), options.trajectory);

  TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;
  sourceConfig.maxAssociationDifference = kAssociationToleranceSeconds;
  sourceConfig.throttle = false;
  auto opened = TumRgbdSource::open(sourceConfig);
  if (std::holds_alternative<sfc_slam::io::FrameSourceErrors>(opened)) {
    for (const auto& error : std::get<sfc_slam::io::FrameSourceErrors>(opened)) {
      spdlog::error("数据集打开失败：{}", error.describe());
    }
    return 1;
  }
  std::unique_ptr<TumRgbdSource> source =
      std::move(std::get<std::unique_ptr<TumRgbdSource>>(opened));

  const auto& intrinsics = settings.camera.intrinsics;
  std::unordered_map<std::uint64_t, Voxel> voxels;
  std::vector<TrajectorySample> refined;
  std::optional<Cloud> previousCloud;
  Mat4 previousPose = sfc_slam::utils::identityTransform();
  std::optional<Mat4> accumulated;
  std::size_t fused = 0;
  std::size_t skipped = 0;
  std::size_t icpFrames = 0;

  while (const std::optional<Frame> frame = source->next()) {
    // 找最近的轨迹位姿
    const TrajectorySample* nearest = nullptr;
    double bestDifference = kAssociationToleranceSeconds;
    for (const TrajectorySample& sample : samples) {
      const double difference = std::abs(sample.timestamp - frame->timestamp);
      if (difference <= bestDifference) {
        bestDifference = difference;
        nearest = &sample;
      }
    }
    if (nearest == nullptr) {
      ++skipped;
      continue;
    }
    Mat4 pose = nearest->pose;

    if (options.icp) {
      const Cloud cloud = cloudFromDepth(frame->depthMeters, intrinsics, options.icpStride,
                                         settings.camera.depthMax);
      if (!accumulated.has_value()) {
        accumulated = pose;
      } else if (previousCloud.has_value()) {
        const Mat4 relative = sfc_slam::utils::se3Relative(previousPose, pose);
        const std::optional<Mat4> fixed = icpPointToPlane(
            cloud, *previousCloud, options.icpIterations, options.icpMaxDistanceMeters);
        if (fixed.has_value()) {
          // ICP 给出 T_prev_cur；把它接在上一位姿后面。
          accumulated = (*accumulated) * (*fixed);
          // ICP 只重估帧间相对位姿，误差会沿链累积（实测 633 帧纯链 ATE 0.29 m）；因此不整条
          // 替换，而按窗口把 ICP 结果与 SLAM 位姿正弦加权：窗口两端权重 0（与 SLAM 重合、无
          // 跳变），中间最大（局部几何一致性用足），漂移被两端钳住。
          if (options.icpBlendWindow > 1) {
            const double phase =
                static_cast<double>(refined.size() % static_cast<std::size_t>(options.icpBlendWindow)) /
                static_cast<double>(options.icpBlendWindow);
            const double weight = std::sin(3.14159265358979323846 * phase);
            const Eigen::Vector3d blendPosition =
                pose.block<3, 1>(0, 3) * (1.0 - weight) + accumulated->block<3, 1>(0, 3) * weight;
            Eigen::Matrix3d blendRotation = pose.block<3, 3>(0, 0);
            if (weight > 0.0) {
              const Eigen::Quaterniond from(pose.block<3, 3>(0, 0));
              const Eigen::Quaterniond to(accumulated->block<3, 3>(0, 0));
              blendRotation = from.slerp(weight, to).toRotationMatrix();
            }
            accumulated = sfc_slam::utils::makeTransform(blendRotation, blendPosition);
          }
          ++icpFrames;
        } else {
          accumulated = (*accumulated) * relative;
        }
      }
      pose = *accumulated;
      previousCloud = cloud;
      previousPose = pose;
      refined.push_back(TrajectorySample{frame->timestamp, pose});
    }

    integrate(*frame, pose, intrinsics, options, voxels);
    ++fused;
    if (fused % 100U == 0U) {
      spdlog::info("已融合 {} 帧，体素 {} 个{}", fused, voxels.size(),
                   options.icp ? "，ICP 成功 " + std::to_string(icpFrames) + " 次" : "");
    }
  }

  std::vector<std::array<float, 6>> surface;
  surface.reserve(voxels.size() / 4U);
  for (const auto& [key, voxel] : voxels) {
    if (voxel.weight < 1.0F || std::abs(voxel.sdf) > 0.5F) {
      continue;
    }
    constexpr std::uint64_t kOffset = 1U << 20;
    constexpr std::uint64_t kMask = (1U << 21) - 1U;
    const int ix = static_cast<int>((key & kMask)) - static_cast<int>(kOffset);
    const int iy = static_cast<int>(((key >> 21) & kMask)) - static_cast<int>(kOffset);
    const int iz = static_cast<int>(((key >> 42) & kMask)) - static_cast<int>(kOffset);
    surface.push_back({static_cast<float>((ix + 0.5) * options.voxelMeters),
                       static_cast<float>((iy + 0.5) * options.voxelMeters),
                       static_cast<float>((iz + 0.5) * options.voxelMeters), voxel.r, voxel.g,
                       voxel.b});
  }
  // 抽稀要「均匀撒点」，不能按 y 排序后取步长——那会留下一层层水平条纹（实测图上是明显的
  // 扫描线），改为按坐标散列排序后截断，几何分布保持均匀。
  std::sort(surface.begin(), surface.end(),
            [](const std::array<float, 6>& lhs, const std::array<float, 6>& rhs) {
              const auto key = [](const std::array<float, 6>& point) {
                const std::uint64_t x = static_cast<std::uint64_t>(std::llround(point[0] * 1000.0F));
                const std::uint64_t y = static_cast<std::uint64_t>(std::llround(point[1] * 1000.0F));
                const std::uint64_t z = static_cast<std::uint64_t>(std::llround(point[2] * 1000.0F));
                return (x * 73856093ULL) ^ (y * 19349663ULL) ^ (z * 83492791ULL);
              };
              return key(lhs) < key(rhs);
            });
  if (surface.size() > options.maxPoints) {
    surface.resize(options.maxPoints);
  }

  std::filesystem::create_directories(std::filesystem::path(options.plyOut).parent_path());
  writePly(options.plyOut, surface);
  {
    std::ofstream csv(options.previewOut);
    csv << "x,y,z,r,g,b\n";
    for (const std::array<float, 6>& point : surface) {
      csv << point[0] << ',' << point[1] << ',' << point[2] << ',' << point[3] << ',' << point[4]
          << ',' << point[5] << '\n';
    }
  }

  spdlog::info("TSDF 完成：融合 {} 帧（跳过 {} 帧无位姿），体素 {}，表面点 {}，写入 {}",
               fused, skipped, voxels.size(), surface.size(), options.plyOut);
  if (options.icp && !refined.empty() && !options.refinedOut.empty()) {
    const std::size_t written = sfc_slam::io::writeTrajectoryFile(options.refinedOut, refined);
    if (written == 0U) {
      spdlog::error("精化轨迹写入失败：{}", options.refinedOut);
      return 1;
    }
    spdlog::info("ICP 精化轨迹 {} 条（成功 {} 次），写入 {}", refined.size(), icpFrames,
                 options.refinedOut);
  }
  return 0;
}
