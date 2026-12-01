/**
 * @file probe_depth_scale.cpp
 * @brief 用 TUM RGB-D 数据集的真值位姿，检验「深度数据与真值是不是同一尺度」。
 *
 * 这个工具只做三件事：读帧 → 用 `extractDominantPlane` 提主导平面 → 把平面量测与
 * 同帧真值相机中心交给 `mapping::estimateDepthScale` 估计尺度 k。几何推导见
 * `src/mapping/depth_scale.h` 的文件注释。
 *
 * 判读方式：
 *  - `k ≈ 1.00`：深度与真值同尺度，SE(3) 口径 ATE 里的尺度偏差来自估计器；
 *  - `k ≈ 1.04`（fr2）或 `≈ 0.96`（fr1）：深度数据本身就与真值差这么多，
 *    改估计器只会拟合评测口径。
 * 可信度看 `R²` 与残差：只有 R² ≥ 0.9、残差 ≤ 2 cm 的族才下结论——R² 低说明这一族
 * 混进了别的平面（同法向的平行墙面），此时 k 没有意义。
 */

#include <algorithm>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include <Eigen/Core>
#include <spdlog/spdlog.h>

#include "camera/pinhole_rgbd_camera.h"
#include "io/frame.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "mapping/depth_scale.h"
#include "mapping/plane_extractor.h"
#include "utils/se3.h"

namespace {

using sfc_slam::camera::PinholeRgbdCamera;
using sfc_slam::io::Frame;
using sfc_slam::io::TumRgbdSource;
using sfc_slam::io::TumRgbdSourceConfig;
using sfc_slam::io::TrajectorySample;
using sfc_slam::mapping::DepthScaleFit;
using sfc_slam::mapping::DepthScaleSample;
using sfc_slam::mapping::extractDominantPlane;

/// 帧与真值配对的时间容差（秒），与 `sfc_evaluate` 一致。
constexpr double kAssociationToleranceSeconds = 0.02;

struct Options {
  std::string settingsPath;
  std::string truthPath;
  std::string outputPath;
  int stride = 3;
  std::size_t maxFrames = 600;
  double planeToleranceMeters = 0.04;
  double planeMinRatio = 0.12;
  std::size_t planeMinInliers = 180;
  bool planeConfig = false;
  bool segmentFirst = false;
  double minSpanMeters = 1.0;
  std::size_t minInliers = 20;
};

std::optional<Options> parseOptions(int argc, char** argv) {
  Options options;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    const bool hasValue = index + 1 < argc;
    if (argument == "--gt" && hasValue) {
      options.truthPath = argv[++index];
    } else if (argument == "--stride" && hasValue) {
      options.stride = std::max(1, std::stoi(argv[++index]));
    } else if (argument == "--max-frames" && hasValue) {
      options.maxFrames = static_cast<std::size_t>(std::max(1, std::stoi(argv[++index])));
    } else if (argument == "--segment") {
      options.segmentFirst = true;
      options.planeConfig = true;
    } else if (argument == "--min-span" && hasValue) {
      options.minSpanMeters = std::stod(argv[++index]);
    } else if (argument == "--min-inliers" && hasValue) {
      options.minInliers = static_cast<std::size_t>(std::max(1, std::stoi(argv[++index])));
    } else if (argument == "--plane-tolerance" && hasValue) {
      options.planeToleranceMeters = std::stod(argv[++index]);
      options.planeConfig = true;
    } else if (argument == "--plane-ratio" && hasValue) {
      options.planeMinRatio = std::stod(argv[++index]);
      options.planeConfig = true;
    } else if (argument == "--plane-inliers" && hasValue) {
      options.planeMinInliers = static_cast<std::size_t>(std::max(1, std::stoi(argv[++index])));
      options.planeConfig = true;
    } else if (argument == "--out" && hasValue) {
      options.outputPath = argv[++index];
    } else if (!argument.empty() && argument[0] != '-' && options.settingsPath.empty()) {
      options.settingsPath = argument;
    } else {
      return std::nullopt;
    }
  }
  if (options.settingsPath.empty() || options.truthPath.empty()) {
    return std::nullopt;
  }
  return options;
}

void printUsage() {
  std::cout << "用法: sfc_probe_depth_scale <settings.yaml> --gt <groundtruth.txt>\n"
               "       [--stride N] [--max-frames N] [--out CSV]\n"
               "       [--min-span M] [--min-inliers N] [--plane-ratio R] [--segment]\n";
}

/// 把一组 `describe()` 成员拼成一行（帧源与轨迹错误都用这个形状）。
template <typename Errors>
std::string joinErrors(const Errors& errors) {
  std::string joined;
  for (const auto& error : errors) {
    if (!joined.empty()) {
      joined += "; ";
    }
    joined += error.describe();
  }
  return joined;
}

/// 取离给定时间戳最近的真值样本（0.02 s 容差）。
const TrajectorySample* nearestSample(const std::vector<TrajectorySample>& truth,
                                      double timestamp) {
  if (truth.empty()) {
    return nullptr;
  }
  const auto lower = std::lower_bound(
      truth.begin(), truth.end(), timestamp,
      [](const TrajectorySample& sample, double value) { return sample.timestamp < value; });
  const TrajectorySample* best = nullptr;
  double bestGap = kAssociationToleranceSeconds;
  const auto consider = [&](const TrajectorySample& sample) {
    const double gap = std::abs(sample.timestamp - timestamp);
    if (gap <= bestGap) {
      bestGap = gap;
      best = &sample;
    }
  };
  if (lower != truth.end()) {
    consider(*lower);
  }
  if (lower != truth.begin()) {
    consider(*(lower - 1));
  }
  return best;
}

std::vector<DepthScaleSample> collectSamples(const sfc_slam::io::Settings& settings,
                                             const Options& options,
                                             const std::vector<TrajectorySample>& truth) {
  TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;
  auto opened = TumRgbdSource::open(sourceConfig);
  if (std::holds_alternative<sfc_slam::io::FrameSourceErrors>(opened)) {
    spdlog::error("打不开数据集: {}",
                  joinErrors(std::get<sfc_slam::io::FrameSourceErrors>(opened)));
    return {};
  }
  std::unique_ptr<TumRgbdSource> source = std::move(std::get<std::unique_ptr<TumRgbdSource>>(opened));
  const PinholeRgbdCamera camera(settings.camera.intrinsics);
  std::vector<DepthScaleSample> samples;
  std::size_t frameIndex = 0;
  std::size_t extracted = 0;
  while (!source->isDone() && samples.size() < options.maxFrames) {
    const std::optional<Frame> frame = source->next();
    if (!frame.has_value()) {
      break;
    }
    if (frameIndex % static_cast<std::size_t>(options.stride) != 0) {
      ++frameIndex;
      continue;
    }
    ++frameIndex;
    const TrajectorySample* truthSample = nearestSample(truth, frame->timestamp);
    if (truthSample == nullptr) {
      continue;
    }
    sfc_slam::mapping::PlaneExtractorConfig planeConfig;
    if (options.planeConfig) {
      planeConfig.distanceToleranceMeters = options.planeToleranceMeters;
      planeConfig.minInlierRatio = options.planeMinRatio;
      planeConfig.minInliers = options.planeMinInliers;
    }
    if (options.segmentFirst) {
      planeConfig.segmentFirst = true;
    }
    const std::optional<sfc_slam::mapping::PlaneObservation> plane =
        extractDominantPlane(frame->depthMeters, camera, planeConfig);
    if (!plane.has_value()) {
      continue;
    }
    ++extracted;
    const sfc_slam::utils::Mat4& pose = truthSample->pose;
    DepthScaleSample sample;
    sample.timestamp = frame->timestamp;
    sample.offsetMeters = plane->offsetMeters;
    sample.normalWorld = pose.block<3, 3>(0, 0) * plane->normalCamera;
    sample.centerWorld = pose.block<3, 1>(0, 3);
    samples.push_back(sample);
  }
  spdlog::info("读帧 {}，提平面 {}，进样本 {}", frameIndex, extracted, samples.size());
  return samples;
}

void writeCsv(const std::string& path, const std::vector<DepthScaleFit>& fits) {
  if (path.empty()) {
    return;
  }
  std::ofstream file(path);
  if (!file) {
    spdlog::warn("写不了 {}", path);
    return;
  }
  file << "rank,normal_x,normal_y,normal_z,scale,rough_scale,rms_meters,explained_r2,"
          "scale_error,span_meters,samples,used\n";
  file << std::fixed << std::setprecision(6);
  for (std::size_t index = 0; index < fits.size(); ++index) {
    const DepthScaleFit& fit = fits[index];
    file << index + 1 << ',' << fit.normal.x() << ',' << fit.normal.y() << ',' << fit.normal.z()
         << ',' << fit.scale << ',' << fit.scaleError << ',' << fit.rmsMeters << ','
         << fit.explainedR2 << ',' << fit.spanMeters << ',' << fit.samples << ',' << fit.used
         << '\n';
  }
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> parsed = parseOptions(argc, argv);
  if (!parsed.has_value()) {
    printUsage();
    return 1;
  }
  const Options& options = *parsed;
  const sfc_slam::io::SettingsResult loaded = sfc_slam::io::loadSettings(options.settingsPath);
  if (std::holds_alternative<sfc_slam::io::SettingsErrors>(loaded)) {
    spdlog::error("配置读不了: {}",
                  sfc_slam::io::describeErrors(std::get<sfc_slam::io::SettingsErrors>(loaded)));
    return 1;
  }
  const sfc_slam::io::Settings& settings = std::get<sfc_slam::io::Settings>(loaded);
  const auto truth = sfc_slam::io::parseTrajectoryFile(options.truthPath);
  if (std::holds_alternative<sfc_slam::io::TrajectoryErrors>(truth)) {
    spdlog::error("真值读不了: {}",
                  joinErrors(std::get<sfc_slam::io::TrajectoryErrors>(truth)));
    return 1;
  }
  const std::vector<TrajectorySample>& truthSamples =
      std::get<std::vector<TrajectorySample>>(truth);
  const std::vector<DepthScaleSample> samples = collectSamples(settings, options, truthSamples);
  if (samples.size() < 30) {
    spdlog::error("样本只有 {} 条，分不出平面族", samples.size());
    return 1;
  }
  sfc_slam::mapping::DepthScaleConfig scaleConfig;
  scaleConfig.minSpanMeters = options.minSpanMeters;
  scaleConfig.minInliers = options.minInliers;
  const std::vector<DepthScaleFit> fits =
      sfc_slam::mapping::estimateDepthScale(samples, scaleConfig);
  if (fits.empty()) {
    spdlog::error("没有哪个平面族够格估计尺度（观测 {} 条）", samples.size());
    return 1;
  }
  writeCsv(options.outputPath, fits);
  spdlog::info("共 {} 条量测，得到 {} 个平面族（按可信度降序）", samples.size(), fits.size());
  for (std::size_t index = 0; index < fits.size(); ++index) {
    const DepthScaleFit& fit = fits[index];
    spdlog::info(
        "[{}] 法向 ({:.3f}, {:.3f}, {:.3f})  k = {:.5f} ± {:.5f}  残差 {:.4f} m  R² {:.3f}  "
        "跨度 {:.3f} m  {} 条 / 用 {}",
        index + 1, fit.normal.x(), fit.normal.y(), fit.normal.z(), fit.scale, fit.scaleError,
        fit.rmsMeters, fit.explainedR2, fit.spanMeters, fit.samples, fit.used);
  }
  const DepthScaleFit& best = fits.front();
  if (best.explainedR2 < 0.9) {
    spdlog::warn("最可信的平面族 R² 只有 {:.3f}，k = {:.5f} 不构成结论", best.explainedR2, best.scale);
    return 2;
  }
  spdlog::info("结论: 深度相对真值的尺度 k = {:.4f} ± {:.4f}（R² {:.3f}，残差 {:.4f} m，{} 条内点）",
               best.scale, best.scaleError, best.explainedR2, best.rmsMeters, best.used);
  if (best.scale > 1.01) {
    spdlog::info("解读: 深度比真值大约 {:.1f}% —— 尺度偏差在数据侧", (best.scale - 1.0) * 100.0);
  } else if (best.scale < 0.99) {
    spdlog::info("解读: 深度比真值小约 {:.1f}% —— 尺度偏差在数据侧", (1.0 - best.scale) * 100.0);
  } else {
    spdlog::info("解读: 深度与真值同尺度 —— 尺度偏差来自估计器，不是数据");
  }
  return 0;
}
