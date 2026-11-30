/**
 * @file dense_map.cpp
 * @brief 用已算好的轨迹把 RGB-D 序列反投影成彩色点云（稠密建图离线工具）。
 *
 * 为什么是离线工具而不是在线模块：位姿精度目前由全局 BA + 轨迹平滑在收尾时
 * 确定，在线阶段的地图点只服务于跟踪。把稠密重建挂到跟踪线程里会让每一帧都
 * 多付一份反投影开销，而重建质量完全取决于最终位姿——所以先落轨迹，再离线
 * 反投影，是代价最小、且可以反复重跑（换体素、换抽样率、换深度上限）的做法。
 *
 * 用法：
 *   sfc_dense_map <settings.yaml> [选项]
 * 选项：
 *   --trajectory PATH  覆盖输出配置里的轨迹文件路径
 *   --out PATH         点云输出路径（默认 results/dense_map.ply）
 *   --preview PATH     可视化用抽样 CSV 前缀（默认 results/dense_map）
 *   --voxel METERS     体素边长（默认 0.01）
 *   --pixel-stride N   图像抽样步长（默认 2，即每 2×2 取一点）
 *   --max-frames N     最多融合多少帧（默认全部）
 *   --max-points N     预览 CSV 最多写多少点（默认 120000）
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

#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

using sfc_slam::camera::CameraIntrinsics;
using sfc_slam::io::Frame;
using sfc_slam::io::FramePair;
using sfc_slam::io::TumRgbdSource;
using sfc_slam::io::TumRgbdSourceConfig;
using sfc_slam::utils::Mat4;

/// 命令行参数。
struct Options {
  std::string settingsPath;
  std::string trajectoryPath;
  std::string outPath = "results/dense_map.ply";
  std::string previewPrefix = "results/dense_map";
  double voxelMeters = 0.01;
  int pixelStride = 2;
  std::size_t maxFrames = 0;
  std::size_t maxPreviewPoints = 120000;
  std::size_t minObservations = 2;
  int minNeighbours = 6;
};

/// 一个体素内的累计量。
struct Voxel {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double r = 0.0;
  double g = 0.0;
  double b = 0.0;
  std::uint32_t count = 0;
};

/// 体素坐标打包成 64 位键：每轴 21 位，偏移 2^20，分辨率 0.01 m 时覆盖 ±10 km。
/// 帧与轨迹的关联容差：与评测口径一致（TUM 默认 0.02 s）。
constexpr double kAssociationToleranceSeconds = 0.02;
constexpr int kVoxelBits = 21;
constexpr std::int64_t kVoxelOffset = 1 << (kVoxelBits - 1);

[[nodiscard]] std::uint64_t voxelKey(std::int64_t ix, std::int64_t iy, std::int64_t iz) {
  const auto mask = static_cast<std::uint64_t>((1 << kVoxelBits) - 1);
  const std::uint64_t x = static_cast<std::uint64_t>(ix + kVoxelOffset) & mask;
  const std::uint64_t y = static_cast<std::uint64_t>(iy + kVoxelOffset) & mask;
  const std::uint64_t z = static_cast<std::uint64_t>(iz + kVoxelOffset) & mask;
  return (x << (2 * kVoxelBits)) | (y << kVoxelBits) | z;
}

/**
 * @brief 解析命令行。
 * @return 参数非法时返回空；错误信息已写进日志。
 */
[[nodiscard]] std::optional<Options> parseOptions(int argc, char** argv) {
  if (argc < 2) {
    spdlog::error(
        "用法：sfc_dense_map <settings.yaml> [--trajectory PATH] [--out PATH] "
        "[--preview PREFIX] [--voxel M] [--pixel-stride N] [--max-frames N]");
    return std::nullopt;
  }
  Options options;
  options.settingsPath = argv[1];
  for (int index = 2; index < argc; ++index) {
    const std::string flag = argv[index];
    const bool hasValue = index + 1 < argc;
    if (!hasValue && flag.rfind("--", 0) == 0) {
      spdlog::error("参数 {} 缺少取值", flag);
      return std::nullopt;
    }
    const std::string value = hasValue ? argv[index + 1] : std::string{};
    if (flag == "--trajectory") {
      options.trajectoryPath = value;
    } else if (flag == "--out") {
      options.outPath = value;
    } else if (flag == "--preview") {
      options.previewPrefix = value;
    } else if (flag == "--voxel") {
      options.voxelMeters = std::stod(value);
    } else if (flag == "--pixel-stride") {
      options.pixelStride = std::stoi(value);
    } else if (flag == "--max-frames") {
      options.maxFrames = static_cast<std::size_t>(std::stoull(value));
    } else if (flag == "--min-observations") {
      options.minObservations = static_cast<std::size_t>(std::stoull(value));
    } else if (flag == "--min-neighbours") {
      options.minNeighbours = std::stoi(value);
    } else if (flag == "--max-points") {
      options.maxPreviewPoints = static_cast<std::size_t>(std::stoull(value));
    } else {
      spdlog::error("未知参数：{}", flag);
      return std::nullopt;
    }
    ++index;
  }
  if (options.voxelMeters <= 0.0) {
    spdlog::error("体素边长必须为正，实际 {} m", options.voxelMeters);
    return std::nullopt;
  }
  if (options.pixelStride < 1) {
    spdlog::error("像素步长至少为 1，实际 {}", options.pixelStride);
    return std::nullopt;
  }
  return options;
}

/// 时间升序的位姿表，按最近时间戳查。
class PoseTable {
 public:
  explicit PoseTable(std::vector<sfc_slam::io::TrajectorySample> samples) {
    // 不直接 sort 元素：TrajectorySample 含 16 字节对齐的 Eigen 矩阵，
    // std::stable_sort 的临时缓冲区会触发 MSVC 对 aligned_storage 的扩展对齐断言。
    // 排索引再回填，等价且避开这个坑（tracking/relocalizer.cpp 里吃过同一记。
    std::vector<std::size_t> order(samples.size());
    for (std::size_t index = 0; index < order.size(); ++index) {
      order[index] = index;
    }
    std::stable_sort(order.begin(), order.end(), [&samples](std::size_t lhs, std::size_t rhs) {
      return samples[lhs].timestamp < samples[rhs].timestamp;
    });
    mSamples.reserve(samples.size());
    for (std::size_t index : order) {
      mSamples.push_back(samples[index]);
    }
  }

  /// @return 与 @p timestamp 相差不超过 @p tolerance 秒的最近位姿；没有则空。
  [[nodiscard]] const Mat4* nearest(double timestamp, double tolerance) const {
    if (mSamples.empty()) {
      return nullptr;
    }
    const auto lower = std::lower_bound(
        mSamples.begin(), mSamples.end(), timestamp,
        [](const auto& sample, double value) { return sample.timestamp < value; });
    const Mat4* best = nullptr;
    double bestGap = tolerance;
    const auto consider = [&](const auto& sample) {
      const double gap = std::abs(sample.timestamp - timestamp);
      if (gap <= bestGap) {
        bestGap = gap;
        best = &sample.pose;
      }
    };
    if (lower != mSamples.end()) {
      consider(*lower);
    }
    if (lower != mSamples.begin()) {
      consider(*(lower - 1));
    }
    return best;
  }

  [[nodiscard]] std::size_t size() const { return mSamples.size(); }

 private:
  std::vector<sfc_slam::io::TrajectorySample> mSamples;
};

/// 把一帧反投影并累加进体素表。
void fuseFrame(const Frame& frame, const Mat4& pose, const CameraIntrinsics& intrinsics,
               double voxelMeters, int pixelStride, std::unordered_map<std::uint64_t, Voxel>& voxels) {
  const Eigen::Matrix3d rotation = sfc_slam::utils::rotationOf(pose);
  const Eigen::Vector3d translation = sfc_slam::utils::translationOf(pose);
  const int height = frame.depthMeters.rows;
  const int width = frame.depthMeters.cols;
  for (int v = 0; v < height; v += pixelStride) {
    const float* depthRow = frame.depthMeters.ptr<float>(v);
    const cv::Vec3b* colorRow = frame.color.ptr<cv::Vec3b>(v);
    for (int u = 0; u < width; u += pixelStride) {
      const float depth = depthRow[u];
      if (!(depth > 0.0F)) {
        continue;
      }
      const Eigen::Vector3d cameraPoint((static_cast<double>(u) - intrinsics.cx) /
                                            intrinsics.fx * depth,
                                        (static_cast<double>(v) - intrinsics.cy) /
                                            intrinsics.fy * depth,
                                        depth);
      const Eigen::Vector3d worldPoint = rotation * cameraPoint + translation;
      const std::int64_t ix = static_cast<std::int64_t>(std::floor(worldPoint.x() / voxelMeters));
      const std::int64_t iy = static_cast<std::int64_t>(std::floor(worldPoint.y() / voxelMeters));
      const std::int64_t iz = static_cast<std::int64_t>(std::floor(worldPoint.z() / voxelMeters));
      Voxel& voxel = voxels[voxelKey(ix, iy, iz)];
      voxel.x += worldPoint.x();
      voxel.y += worldPoint.y();
      voxel.z += worldPoint.z();
      voxel.r += colorRow[u][2];
      voxel.g += colorRow[u][1];
      voxel.b += colorRow[u][0];
      ++voxel.count;
    }
  }
}

/// 写二进制 PLY（x,y,z 为 float，颜色为 uchar）。
[[nodiscard]] bool writePly(const std::string& path, const std::vector<Voxel>& points) {
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::error_code ignored;
    std::filesystem::create_directories(target.parent_path(), ignored);
  }
  std::ofstream stream(target, std::ios::binary | std::ios::trunc);
  if (!stream) {
    spdlog::error("点云无法写入：{}", path);
    return false;
  }
  stream << "ply\nformat binary_little_endian 1.0\nelement vertex " << points.size()
         << "\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
  for (const Voxel& voxel : points) {
    const float xyz[3] = {static_cast<float>(voxel.x / voxel.count),
                          static_cast<float>(voxel.y / voxel.count),
                          static_cast<float>(voxel.z / voxel.count)};
    const unsigned char rgb[3] = {static_cast<unsigned char>(voxel.r / voxel.count),
                                  static_cast<unsigned char>(voxel.g / voxel.count),
                                  static_cast<unsigned char>(voxel.b / voxel.count)};
    stream.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
    stream.write(reinterpret_cast<const char*>(rgb), sizeof(rgb));
  }
  return static_cast<bool>(stream);
}

/// 写可视化用的抽样 CSV：x,y,z,r,g,b。
[[nodiscard]] bool writePreview(const std::string& path, const std::vector<Voxel>& points,
                                std::size_t maxPoints) {
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::error_code ignored;
    std::filesystem::create_directories(target.parent_path(), ignored);
  }
  std::ofstream stream(target, std::ios::trunc);
  if (!stream) {
    spdlog::error("预览数据无法写入：{}", path);
    return false;
  }
  stream << "x,y,z,r,g,b\n";
  const std::size_t total = points.size();
  const std::size_t step = (maxPoints == 0 || total <= maxPoints) ? 1 : (total + maxPoints - 1) / maxPoints;
  std::size_t written = 0;
  for (std::size_t index = 0; index < total; index += step) {
    const Voxel& voxel = points[index];
    stream << voxel.x / voxel.count << ',' << voxel.y / voxel.count << ','
           << voxel.z / voxel.count << ',' << static_cast<int>(voxel.r / voxel.count) << ','
           << static_cast<int>(voxel.g / voxel.count) << ','
           << static_cast<int>(voxel.b / voxel.count) << '\n';
    ++written;
  }
  spdlog::info("预览抽样已写出 {} 点（每 {} 个体素取 1 个）到 {}", written, step, path);
  return true;
}

/// 统计点云包围盒与体素占有率，用于日志与文档。
void logStatistics(const std::vector<Voxel>& points) {
  if (points.empty()) {
    return;
  }
  Eigen::Vector3d lower = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
  Eigen::Vector3d upper = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());
  std::size_t oneShot = 0;
  for (const Voxel& voxel : points) {
    const Eigen::Vector3d position(voxel.x / voxel.count, voxel.y / voxel.count, voxel.z / voxel.count);
    lower = lower.cwiseMin(position);
    upper = upper.cwiseMax(position);
    if (voxel.count == 1) {
      ++oneShot;
    }
  }
  const Eigen::Vector3d extent = upper - lower;
  spdlog::info("点云包围盒 {:.2f} × {:.2f} × {:.2f} m，体素总数 {}，只被看到一次的体素 {:.1f}%",
               extent.x(), extent.y(), extent.z(), points.size(),
               100.0 * static_cast<double>(oneShot) / static_cast<double>(points.size()));
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> options = parseOptions(argc, argv);
  if (!options.has_value()) {
    return 1;
  }

  try {
    const auto settingsResult = sfc_slam::io::loadSettings(options->settingsPath);
    if (std::holds_alternative<sfc_slam::io::SettingsErrors>(settingsResult)) {
      spdlog::error("配置读取失败：{}",
                    sfc_slam::io::describeErrors(std::get<sfc_slam::io::SettingsErrors>(settingsResult)));
      return 1;
    }
    const sfc_slam::io::Settings& settings = std::get<sfc_slam::io::Settings>(settingsResult);

    const std::string trajectoryPath =
        options->trajectoryPath.empty() ? settings.output.trajectoryPath : options->trajectoryPath;
    const auto trajectory = sfc_slam::io::parseTrajectoryFile(trajectoryPath);
    if (std::holds_alternative<sfc_slam::io::TrajectoryErrors>(trajectory)) {
      spdlog::error("轨迹读取失败：{}", trajectoryPath);
      return 1;
    }
    const PoseTable poses(std::get<std::vector<sfc_slam::io::TrajectorySample>>(trajectory));
    spdlog::info("轨迹 {} 条，来自 {}", poses.size(), trajectoryPath);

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
    std::unique_ptr<TumRgbdSource> source = std::move(std::get<std::unique_ptr<TumRgbdSource>>(opened));
    spdlog::info("数据集 {} 共 {} 帧，体素 {} m，像素步长 {}", source->name(), source->size(),
                 options->voxelMeters, options->pixelStride);

    std::unordered_map<std::uint64_t, Voxel> voxels;
    std::size_t fused = 0;
    std::size_t skipped = 0;
    while (const std::optional<Frame> frame = source->next()) {
      if (options->maxFrames > 0 && fused >= options->maxFrames) {
        break;
      }
      const Mat4* pose = poses.nearest(frame->timestamp, kAssociationToleranceSeconds);
      if (pose == nullptr) {
        ++skipped;
        continue;
      }
      fuseFrame(*frame, *pose, settings.camera.intrinsics, options->voxelMeters, options->pixelStride,
                voxels);
      ++fused;
      if (fused % 100 == 0) {
        spdlog::info("已融合 {} 帧，体素 {} 个", fused, voxels.size());
      }
    }
    spdlog::info("融合完成：{} 帧（无位姿跳过 {} 帧），体素 {} 个", fused, skipped, voxels.size());
    if (voxels.empty()) {
      spdlog::error("没有产生任何点：检查轨迹时间戳与数据集是否同一序列");
      return 1;
    }

    // 两道过滤：看到次数太少的体素基本是深度噪声/边缘飞点；邻域点数不足的
    // 孤立体素同理。两道都用体素网格本身判，不需要额外空间索引。
    std::vector<Voxel> points;
    points.reserve(voxels.size());
    for (const auto& entry : voxels) {
      if (entry.second.count >= options->minObservations) {
        points.push_back(entry.second);
      }
    }
    spdlog::info("按观测次数过滤（>= {} 次）：{} -> {} 个体素", options->minObservations, voxels.size(),
                 points.size());
    if (options->minNeighbours > 0) {
      std::vector<Voxel> kept;
      kept.reserve(points.size());
      for (const Voxel& voxel : points) {
        const std::int64_t ix = static_cast<std::int64_t>(std::floor(voxel.x / voxel.count / options->voxelMeters));
        const std::int64_t iy = static_cast<std::int64_t>(std::floor(voxel.y / voxel.count / options->voxelMeters));
        const std::int64_t iz = static_cast<std::int64_t>(std::floor(voxel.z / voxel.count / options->voxelMeters));
        int neighbours = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
              if (dx == 0 && dy == 0 && dz == 0) {
                continue;
              }
              if (voxels.find(voxelKey(ix + dx, iy + dy, iz + dz)) != voxels.end()) {
                ++neighbours;
              }
            }
          }
        }
        if (neighbours >= options->minNeighbours) {
          kept.push_back(voxel);
        }
      }
      spdlog::info("按邻域过滤（>={} 个邻居）：{} -> {} 个体素", options->minNeighbours, points.size(),
                   kept.size());
      points = std::move(kept);
    }
    if (points.empty()) {
      spdlog::error("过滤后没有点：放宽 --min-observations / --min-neighbours");
      return 1;
    }
    logStatistics(points);

    if (!writePly(options->outPath, points)) {
      return 1;
    }
    spdlog::info("点云已写出 {} 点 到 {}", points.size(), options->outPath);
    if (!writePreview(options->previewPrefix + ".csv", points, options->maxPreviewPoints)) {
      return 1;
    }
    return 0;
  } catch (const std::exception& error) {
    spdlog::error("稠密建图失败：{}", error.what());
    return 1;
  }
}
