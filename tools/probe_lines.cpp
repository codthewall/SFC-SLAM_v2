/**
 * @file probe_lines.cpp
 * @brief 线段通道的可行性探针：先量清「有多少线、多长、跨帧能不能对上」，
 *        再决定要不要把线段接进 BA 的观测约束。
 *
 * 为什么先做探针而不是直接接线：本项目的精度结论已经反复证明「加约束」几乎总
 * 带来负收益（补挂观测、重力先验、单观测点进 BA 全部恶化）。线段接进 BA 要动
 * 地图结构、观测装配、写回三条链路，一旦前提不成立，拆起来的代价比建起来更高。
 * 先用逐帧统计回答两个问题：
 *
 *  1. LSD 在 fr2_desk 这种「桌面 + 墙面」场景里能提多少条线？长度分布如何？
 *     端点的实测深度缺失率有多高？
 *  2. 相邻采样帧的线段，按端点深度反投影到世界系后能不能对上？
 *     对得上才可能提供有效约束。
 *
 * 第 2 问是关键：线段没有描述子，匹配只能靠几何（端点 3D 距离 + 长度比）。
 * 如果相邻帧的线段端点距离本来就大于线段长度，这条通道提供不了新信息。
 *
 * 用法：
 *   probe_lines <配置文件> [采样帧数=40] [取帧间隔=8] [真值轨迹]
 *
 * 不给真值轨迹时只在像素域统计（不提世界系），这仍然是判断「LSD 在这个场景
 * 够不够用」的最直接证据。
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <opencv2/imgproc.hpp>
#include <spdlog/spdlog.h>

#include "camera/pinhole_rgbd_camera.h"
#include "features/line_extractor.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

using sfc_slam::features::LineExtractor;
using sfc_slam::features::LineExtractorConfig;
using sfc_slam::features::LineFeatures;
using sfc_slam::features::LineSegment;
using sfc_slam::io::TrajectorySample;

/// 一条线段反投影到世界系后的两个端点。
struct WorldSegment {
  Eigen::Vector3d start = Eigen::Vector3d::Zero();
  Eigen::Vector3d end = Eigen::Vector3d::Zero();
  double lengthMeters = 0.0;
};

/// 分位数取值（输入需已排序）。
double percentile(const std::vector<double>& sorted, double fraction) {
  if (sorted.empty()) {
    return 0.0;
  }
  const double position = fraction * static_cast<double>(sorted.size() - 1);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = std::min(lower + 1, sorted.size() - 1);
  const double weight = position - static_cast<double>(lower);
  return sorted[lower] * (1.0 - weight) + sorted[upper] * weight;
}

/// 取某像素的米制深度；越界、类型不符、0 或非有限都返回 nullopt。
std::optional<double> depthAtPixel(const cv::Mat& depthMeters, const Eigen::Vector2d& pixel) {
  if (depthMeters.empty() || depthMeters.type() != CV_32FC1) {
    return std::nullopt;
  }
  const int column = static_cast<int>(std::lround(pixel.x()));
  const int row = static_cast<int>(std::lround(pixel.y()));
  if (row < 0 || column < 0 || row >= depthMeters.rows || column >= depthMeters.cols) {
    return std::nullopt;
  }
  const float value = depthMeters.at<float>(row, column);
  if (!std::isfinite(value) || value <= 0.0f) {
    return std::nullopt;
  }
  return static_cast<double>(value);
}

/**
 * @brief 用端点实测深度把 2D 线段抬进世界系。
 *
 * 任一端点落在深度洞上就整体放弃：线段只有两端，缺一端就无法定位，
 * 而「沿线段插值找深度」等于凭空造一个测量，会把「端点没深度」这个事实掩盖掉。
 */
std::optional<WorldSegment> liftToWorld(const LineSegment& segment, const cv::Mat& depthMeters,
                                       const sfc_slam::utils::Mat4& pose) {
  const std::optional<double> startDepth = depthAtPixel(depthMeters, segment.startPixel);
  const std::optional<double> endDepth = depthAtPixel(depthMeters, segment.endPixel);
  if (!startDepth.has_value() || !endDepth.has_value()) {
    return std::nullopt;
  }
  const Eigen::Matrix3d rotation = sfc_slam::utils::rotationOf(pose);
  const Eigen::Vector3d translation = sfc_slam::utils::translationOf(pose);

  WorldSegment world;
  world.start = rotation * (segment.startBearing * *startDepth) + translation;
  world.end = rotation * (segment.endBearing * *endDepth) + translation;
  world.lengthMeters = (world.end - world.start).norm();
  return world;
}

/**
 * @brief 按时间戳在真值轨迹里找最近采样（容差内）。
 *
 * 真值不保证覆盖每个图像帧（fr2 有 24% 空洞），找不到就返回 nullptr，
 * 让调用方把那帧从世界系统计里剔除而不是拿邻帧位姿硬凑。
 */
const TrajectorySample* nearestByTime(const std::vector<TrajectorySample>& samples,
                                      double timestamp, double tolerance) {
  if (samples.empty()) {
    return nullptr;
  }
  const auto iterator = std::lower_bound(
      samples.begin(), samples.end(), timestamp,
      [](const TrajectorySample& sample, double value) { return sample.timestamp < value; });
  const TrajectorySample* best = nullptr;
  double bestDifference = std::numeric_limits<double>::infinity();
  const auto consider = [&](const TrajectorySample& sample) {
    const double difference = std::abs(sample.timestamp - timestamp);
    if (difference < bestDifference) {
      bestDifference = difference;
      best = &sample;
    }
  };
  if (iterator != samples.end()) {
    consider(*iterator);
  }
  if (iterator != samples.begin()) {
    consider(*(iterator - 1));
  }
  if (best == nullptr || bestDifference > tolerance) {
    return nullptr;
  }
  return best;
}

/// 两个线段的端点平均距离，取正向与反向配对的较小者（LSD 起终点顺序不稳定）。
double endpointDistance(const WorldSegment& lhs, const WorldSegment& rhs) {
  const double forward = 0.5 * ((lhs.start - rhs.start).norm() + (lhs.end - rhs.end).norm());
  const double reversed = 0.5 * ((lhs.start - rhs.end).norm() + (lhs.end - rhs.start).norm());
  return std::min(forward, reversed);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr,
                 "用法: %s <配置文件> [采样帧数=40] [取帧间隔=8] [真值轨迹文件]\n", argv[0]);
    return 2;
  }
  const std::string configPath = argv[1];
  const int maxSamples = (argc > 2) ? std::atoi(argv[2]) : 40;
  const int stride = (argc > 3) ? std::max(1, std::atoi(argv[3])) : 8;
  const std::string groundTruthPath = (argc > 4) ? argv[4] : "";

  const sfc_slam::io::SettingsResult loaded = sfc_slam::io::loadSettings(configPath);
  if (const auto* errors = std::get_if<sfc_slam::io::SettingsErrors>(&loaded)) {
    for (const auto& error : *errors) {
      std::fprintf(stderr, "配置错误: %s\n", error.describe().c_str());
    }
    return 1;
  }
  const sfc_slam::io::Settings& settings = std::get<sfc_slam::io::Settings>(loaded);

  const auto camera =
      std::make_shared<sfc_slam::camera::PinholeRgbdCamera>(settings.camera.intrinsics);

  LineExtractorConfig lineConfig;
  lineConfig.enabled = true;
  lineConfig.minLengthPixels = 30.0;
  lineConfig.maxSegments = 400;  // 探针不限量：先量出真实数量，再谈上限取多少
  const LineExtractor extractor(*camera, lineConfig);

  std::vector<TrajectorySample> groundTruth;
  if (!groundTruthPath.empty()) {
    auto parsed = sfc_slam::io::parseTrajectoryFile(groundTruthPath);
    if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&parsed)) {
      std::fprintf(stderr, "真值轨迹读取失败（%zu 条错误），首个: %s\n", errors->size(),
                   errors->empty() ? "" : errors->front().describe().c_str());
      return 1;
    }
    groundTruth = std::get<std::vector<TrajectorySample>>(parsed);
    std::fprintf(stderr, "真值轨迹: %zu 个采样\n", groundTruth.size());
  }

  sfc_slam::io::TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthScaleCorrection = settings.camera.depthScaleCorrection;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;
  sourceConfig.maxAssociationDifference = 0.02;  // 与 TumRgbdSourceConfig 的默认一致
  sourceConfig.throttle = false;

  auto opened = sfc_slam::io::TumRgbdSource::open(sourceConfig);
  if (const auto* errors = std::get_if<sfc_slam::io::FrameSourceErrors>(&opened)) {
    for (const auto& error : *errors) {
      std::fprintf(stderr, "数据源错误: %s\n", error.describe().c_str());
    }
    return 1;
  }
  std::unique_ptr<sfc_slam::io::TumRgbdSource> source =
      std::move(std::get<std::unique_ptr<sfc_slam::io::TumRgbdSource>>(opened));
  std::fprintf(stderr, "数据源: %s（%zu 帧）\n", source->name().c_str(), source->size());

  std::vector<double> pixelLengths;
  std::vector<double> meterLengths;
  std::vector<double> perFrameCounts;
  std::vector<double> matchDistances;

  std::size_t sampleCount = 0;
  std::size_t framesWithoutGroundTruth = 0;
  std::size_t totalSegments = 0;
  std::size_t segmentsWithDepthHoles = 0;
  std::size_t liftedSegments = 0;
  double extractMillisTotal = 0.0;

  std::size_t pairCount = 0;
  std::size_t pairMatched = 0;
  std::size_t pairConsidered = 0;

  std::vector<WorldSegment> previousSegments;
  bool havePrevious = false;

  int frameIndex = 0;
  while (static_cast<int>(sampleCount) < maxSamples) {
    std::optional<sfc_slam::io::Frame> maybeFrame = source->next();
    if (!maybeFrame.has_value()) {
      break;
    }
    const sfc_slam::io::Frame& frame = *maybeFrame;
    const bool take = (frameIndex % stride) == 0;
    ++frameIndex;
    if (!take) {
      continue;
    }
    ++sampleCount;

    cv::Mat gray;
    cv::cvtColor(frame.color, gray, cv::COLOR_BGR2GRAY);

    const auto extractStart = std::chrono::steady_clock::now();
    const LineFeatures lines = extractor.extract(gray);
    const auto extractEnd = std::chrono::steady_clock::now();
    extractMillisTotal +=
        std::chrono::duration<double, std::milli>(extractEnd - extractStart).count();

    perFrameCounts.push_back(static_cast<double>(lines.size()));
    totalSegments += lines.size();
    for (const LineSegment& segment : lines.segments) {
      pixelLengths.push_back(segment.lengthPixels);
    }
    // 端点深度的可得性：与位姿无关，无论有没有真值都能统计。
    std::size_t missingDepth = 0;
    for (const LineSegment& segment : lines.segments) {
      if (!depthAtPixel(frame.depthMeters, segment.startPixel).has_value() ||
          !depthAtPixel(frame.depthMeters, segment.endPixel).has_value()) {
        ++missingDepth;
      }
    }
    segmentsWithDepthHoles += missingDepth;

    if (groundTruth.empty()) {
      continue;
    }
    const TrajectorySample* sample = nearestByTime(groundTruth, frame.timestamp, 0.02);
    if (sample == nullptr) {
      ++framesWithoutGroundTruth;
      // 真值缺失的帧不能接进跨帧序列：否则前后两帧的位姿差会被当成真实运动。
      havePrevious = false;
      previousSegments.clear();
      continue;
    }

    std::vector<WorldSegment> lifted;
    lifted.reserve(lines.size());
    for (const LineSegment& segment : lines.segments) {
      const std::optional<WorldSegment> world = liftToWorld(segment, frame.depthMeters, sample->pose);
      if (!world.has_value()) {
        continue;
      }
      meterLengths.push_back(world->lengthMeters);
      lifted.push_back(*world);
    }
    liftedSegments += lifted.size();

    if (havePrevious && !previousSegments.empty() && !lifted.empty()) {
      ++pairCount;
      for (const WorldSegment& current : lifted) {
        ++pairConsidered;
        double bestDistance = std::numeric_limits<double>::infinity();
        for (const WorldSegment& previous : previousSegments) {
          const double shorter = std::min(current.lengthMeters, previous.lengthMeters);
          const double longer = std::max(current.lengthMeters, previous.lengthMeters);
          if (!(shorter > 1e-6) || longer / shorter > 2.0) {
            continue;  // 长度差一倍以上，不可能是同一条线
          }
          bestDistance = std::min(bestDistance, endpointDistance(current, previous));
        }
        if (bestDistance <= 0.05) {  // 5 cm：与地图点融合的容差同量级
          ++pairMatched;
          matchDistances.push_back(bestDistance);
        }
      }
    }
    previousSegments = std::move(lifted);
    havePrevious = true;
  }

  std::sort(pixelLengths.begin(), pixelLengths.end());
  std::sort(meterLengths.begin(), meterLengths.end());
  std::sort(matchDistances.begin(), matchDistances.end());

  double countSum = 0.0;
  double countMax = 0.0;
  for (const double count : perFrameCounts) {
    countSum += count;
    countMax = std::max(countMax, count);
  }
  std::vector<double> sortedCounts = perFrameCounts;
  std::sort(sortedCounts.begin(), sortedCounts.end());

  std::printf("\n=== 线段通道可行性（%zu 帧采样，stride=%d）===\n", sampleCount, stride);
  std::printf("每帧线段数    : 均值 %.1f  中位 %.0f  最大 %.0f\n",
              perFrameCounts.empty() ? 0.0 : countSum / static_cast<double>(perFrameCounts.size()),
              percentile(sortedCounts, 0.5), countMax);
  std::printf("提取耗时      : 每帧 %.2f ms\n",
              sampleCount > 0 ? extractMillisTotal / static_cast<double>(sampleCount) : 0.0);
  std::printf("像素长度 (px) : p10 %.1f  p50 %.1f  p90 %.1f\n", percentile(pixelLengths, 0.10),
              percentile(pixelLengths, 0.50), percentile(pixelLengths, 0.90));
  std::printf("端点缺深度    : %zu / %zu 条（%.1f%%）\n", segmentsWithDepthHoles, totalSegments,
              totalSegments > 0 ? 100.0 * static_cast<double>(segmentsWithDepthHoles) /
                                      static_cast<double>(totalSegments)
                                : 0.0);

  if (groundTruth.empty()) {
    std::printf("\n（未给真值轨迹，跳过世界系与跨帧匹配统计）\n");
    std::printf("\n判据：每帧 >= 20 条、p50 长度 >= 60 px、端点缺深度 <= 30%%，\n"
                "      线特征才值得接进 BA（否则约束数量不足以改变结果）。\n");
    return 0;
  }

  std::printf("世界长度 (m)  : p10 %.3f  p50 %.3f  p90 %.3f\n", percentile(meterLengths, 0.10),
              percentile(meterLengths, 0.50), percentile(meterLengths, 0.90));
  std::printf("抬进世界系    : %zu / %zu 条（%.1f%%）\n", liftedSegments, totalSegments,
              totalSegments > 0 ? 100.0 * static_cast<double>(liftedSegments) /
                                      static_cast<double>(totalSegments)
                                : 0.0);
  std::printf("真值缺失帧    : %zu / %zu\n", framesWithoutGroundTruth, sampleCount);
  std::printf("\n--- 相邻采样帧线段匹配（阈值 5 cm，长度比 <= 2）---\n");
  std::printf("帧对          : %zu\n", pairCount);
  std::printf("可匹配线段    : %zu / %zu（%.1f%%）\n", pairMatched, pairConsidered,
              pairConsidered > 0 ? 100.0 * static_cast<double>(pairMatched) /
                                       static_cast<double>(pairConsidered)
                                 : 0.0);
  std::printf("匹配距离 (m)  : p50 %.4f  p90 %.4f\n", percentile(matchDistances, 0.50),
              percentile(matchDistances, 0.90));
  std::printf("\n判据：匹配率 > 30%% 且 p50 距离 < 2 cm，线特征才可能提供有效约束。\n");
  return 0;
}
