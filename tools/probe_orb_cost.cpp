/**
 * @file probe_orb_cost.cpp
 * @brief 量 ORB 提取的耗时构成：detect / compute / 均匀化 / 反投影各占多少。
 *
 * 为什么要单独量：system 的 `extract` 段只有一个总数（fr2_desk 实测 18.6 ms/帧），
 * 而多线程化只能针对「可分割且结果不变」的那一步。若耗时集中在 `orb->detect`，
 * 用 OpenCV 自己的并行后端最省事（结果逐位一致）；若集中在随后的逐点换算，
 * 才有自研分块的意义。先量再决定，别猜。
 *
 * 用法：
 *   sfc_probe_orb_cost <settings.yaml> [--frames 60] [--threads N] [--out report.txt]
 *
 * `--threads` 会调 `cv::setNumThreads(N)` 后重跑一遍，并比较两遍描述子的字节哈希：
 * 哈希相同 = 并行不改变结果，可以直接把线程数当参数开（省掉改代码）。
 */
#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/features2d.hpp>
#include <string>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/orb_extractor.h"
#include "io/frame_source.h"
#include "io/settings.h"

namespace {

using Clock = std::chrono::steady_clock;

/// 命令行选项。
struct Options {
  std::string settingsPath;
  std::string outputPath;
  int maxFrames = 60;
  int threads = 0;  ///< 0 表示不改动 OpenCV 线程数
};

void printUsage() {
  std::cerr << "用法：sfc_probe_orb_cost <settings.yaml> [--frames N] [--threads N] [--out 文件]\n";
}

/// 解析命令行；缺参时返回空 optional。
std::optional<Options> parseOptions(int argc, char** argv) {
  if (argc < 2) {
    printUsage();
    return std::nullopt;
  }
  Options options;
  options.settingsPath = argv[1];
  for (int index = 2; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto nextValue = [&](const char* name) -> std::string {
      if (index + 1 >= argc) {
        throw std::invalid_argument(std::string("参数 ") + name + " 缺少取值");
      }
      return argv[++index];
    };
    if (argument == "--frames") {
      options.maxFrames = std::stoi(nextValue("--frames"));
    } else if (argument == "--threads") {
      options.threads = std::stoi(nextValue("--threads"));
    } else if (argument == "--out") {
      options.outputPath = nextValue("--out");
    } else {
      throw std::invalid_argument("未知参数：" + argument);
    }
  }
  if (options.maxFrames <= 0) {
    throw std::invalid_argument("--frames 必须为正");
  }
  return options;
}

/// 均值/标准差。
struct Stats {
  double mean = 0.0;
  double stdev = 0.0;
};

Stats summarize(const std::vector<double>& samples) {
  Stats stats;
  if (samples.empty()) {
    return stats;
  }
  double sum = 0.0;
  for (const double value : samples) sum += value;
  stats.mean = sum / static_cast<double>(samples.size());
  double variance = 0.0;
  for (const double value : samples) variance += (value - stats.mean) * (value - stats.mean);
  stats.stdev = samples.size() > 1 ? std::sqrt(variance / static_cast<double>(samples.size() - 1)) : 0.0;
  return stats;
}

double millisSince(const Clock::time_point& start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

/// 描述子内容哈希（FNV-1a 64），用来判断并行前后是否逐位一致。
std::uint64_t hashDescriptors(const cv::Mat& descriptors) {
  std::uint64_t hash = 1469598103934665603ULL;
  for (int row = 0; row < descriptors.rows; ++row) {
    const auto* line = descriptors.ptr<std::uint8_t>(row);
    for (int column = 0; column < descriptors.cols; ++column) {
      hash ^= static_cast<std::uint64_t>(line[column]);
      hash *= 1099511628211ULL;
    }
  }
  return hash;
}

/**
 * @brief 单遍测量结果。
 */
struct PassResult {
  Stats extract;      ///< OrbExtractor::extract 全流程
  Stats detect;       ///< cv::ORB::detect
  Stats compute;      ///< cv::ORB::compute
  Stats uniformize;   ///< selectUniformly
  Stats unproject;    ///< 逐点反投影（含 scale 计算）
  Stats toGray;       ///< 三通道转灰度
  double keyPoints = 0.0;
  std::uint64_t descriptorHash = 0;
  int opencvThreads = 1;
};

/// 跑一遍完整测量。
PassResult measure(const sfc_slam::io::Settings& settings, int maxFrames) {
  using namespace sfc_slam;
  PassResult result;
  result.opencvThreads = cv::getNumThreads();

  const camera::PinholeRgbdCamera camera(settings.camera.intrinsics);
  const features::OrbExtractor extractor(camera, settings.orbExtractor);

  // 与 OrbExtractor 内部完全一致的 ORB 实例，用来分解 detect / compute。
  const features::OrbExtractorConfig& config = settings.orbExtractor;
  cv::Ptr<cv::ORB> orb = cv::ORB::create(
      config.nFeatures * config.oversampleFactor, static_cast<float>(config.scaleFactor),
      config.nLevels, config.edgeThreshold, 0, 2, cv::ORB::HARRIS_SCORE, config.patchSize,
      config.fastThreshold);

  io::TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthScaleCorrection = settings.camera.depthScaleCorrection;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;

  auto opened = io::TumRgbdSource::open(sourceConfig);
  if (const auto* errors = std::get_if<io::FrameSourceErrors>(&opened)) {
    for (const io::FrameSourceError& error : *errors) {
      spdlog::error("数据源错误：{}", error.describe());
    }
    throw std::runtime_error("数据源打开失败");
  }
  auto source = std::move(std::get<std::unique_ptr<io::TumRgbdSource>>(opened));

  std::vector<double> extractSamples;
  std::vector<double> detectSamples;
  std::vector<double> computeSamples;
  std::vector<double> uniformizeSamples;
  std::vector<double> unprojectSamples;
  std::vector<double> graySamples;
  std::size_t totalKeyPoints = 0;
  std::size_t frames = 0;

  while (frames < static_cast<std::size_t>(maxFrames)) {
    const std::optional<io::Frame> frame = source->next();
    if (!frame.has_value()) break;
    if (frame->color.empty()) continue;

    // 1. 全流程（生产口径）
    {
      const auto start = Clock::now();
      const features::Features features = extractor.extract(frame->color, cv::Mat());
      extractSamples.push_back(millisSince(start));
      totalKeyPoints += features.size();
    }

    // 2. 转灰度
    cv::Mat gray;
    {
      const auto start = Clock::now();
      cv::cvtColor(frame->color, gray, cv::COLOR_BGR2GRAY);
      graySamples.push_back(millisSince(start));
    }

    // 3. detect
    std::vector<cv::KeyPoint> keyPoints;
    {
      const auto start = Clock::now();
      orb->detect(gray, keyPoints, cv::Mat());
      detectSamples.push_back(millisSince(start));
    }

    // 4. compute
    cv::Mat descriptors;
    {
      const auto start = Clock::now();
      if (!keyPoints.empty()) orb->compute(gray, keyPoints, descriptors);
      computeSamples.push_back(millisSince(start));
    }
    if (frames == 0 && !descriptors.empty()) result.descriptorHash = hashDescriptors(descriptors);

    // 5. 均匀化
    std::vector<int> selected;
    {
      const auto start = Clock::now();
      selected = features::OrbExtractor::selectUniformly(keyPoints, config.gridCellSize,
                                                         config.nFeatures, gray.size());
      uniformizeSamples.push_back(millisSince(start));
    }

    // 6. 反投影（提取阶段对每个保留点做的事）
    {
      const auto start = Clock::now();
      double sink = 0.0;
      for (const int index : selected) {
        const auto& point = keyPoints[static_cast<std::size_t>(index)];
        const auto bearing = camera.unproject(
            features::Pixel(static_cast<double>(point.pt.x), static_cast<double>(point.pt.y)));
        if (bearing.has_value()) sink += bearing->x() + bearing->y() + bearing->z();
      }
      unprojectSamples.push_back(millisSince(start));
      if (sink > 1e30) std::cerr << "sink" << sink << '\n';  // 防优化掉
    }
    ++frames;
  }

  result.extract = summarize(extractSamples);
  result.detect = summarize(detectSamples);
  result.compute = summarize(computeSamples);
  result.uniformize = summarize(uniformizeSamples);
  result.unproject = summarize(unprojectSamples);
  result.toGray = summarize(graySamples);
  result.keyPoints = frames == 0 ? 0.0 : static_cast<double>(totalKeyPoints) / static_cast<double>(frames);
  return result;
}

/// 打印一遍结果的表。
void report(std::ostream& out, const std::string& label, const PassResult& result, int frames) {
  const double accounted = result.toGray.mean + result.detect.mean + result.compute.mean +
                           result.uniformize.mean + result.unproject.mean;
  out << "\n[" << label << "] 帧数 " << frames << "，OpenCV 线程 " << result.opencvThreads
      << "，每帧特征 " << result.keyPoints << '\n';
  out << "  extract 全流程   " << result.extract.mean << " ms（σ " << result.extract.stdev << "）\n";
  out << "    转灰度         " << result.toGray.mean << " ms\n";
  out << "    detect         " << result.detect.mean << " ms\n";
  out << "    compute        " << result.compute.mean << " ms\n";
  out << "    均匀化         " << result.uniformize.mean << " ms\n";
  out << "    反投影         " << result.unproject.mean << " ms\n";
  out << "  分项合计         " << accounted << " ms（占 extract "
      << (result.extract.mean > 0.0 ? 100.0 * accounted / result.extract.mean : 0.0) << "%）\n";
  out << "  描述子哈希       0x" << std::hex << result.descriptorHash << std::dec << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  std::optional<Options> options;
  try {
    options = parseOptions(argc, argv);
  } catch (const std::exception& exception) {
    std::cerr << "参数错误：" << exception.what() << '\n';
    return 1;
  }
  if (!options.has_value()) {
    return 1;
  }

  spdlog::set_level(spdlog::level::warn);

  sfc_slam::io::SettingsResult loaded = sfc_slam::io::loadSettings(options->settingsPath);
  if (const auto* errors = std::get_if<sfc_slam::io::SettingsErrors>(&loaded)) {
    for (const sfc_slam::io::SettingsError& error : *errors) {
      spdlog::error("配置错误：{}", error.describe());
    }
    return 1;
  }
  const sfc_slam::io::Settings& settings = std::get<sfc_slam::io::Settings>(loaded);

  std::ofstream file;
  std::ostream* out = &std::cout;
  if (!options->outputPath.empty()) {
    file.open(options->outputPath);
    if (!file) {
      std::cerr << "无法写入 " << options->outputPath << '\n';
      return 1;
    }
    out = &file;
  }

  *out << "ORB 耗时构成探针\n";
  *out << "配置：" << options->settingsPath << '\n';
  *out << "数据集：" << settings.dataSource.datasetPath << '\n';
  *out << "ORB：nFeatures " << settings.orbExtractor.nFeatures << "，nLevels "
       << settings.orbExtractor.nLevels << "，过采样 " << settings.orbExtractor.oversampleFactor
       << "，网格 " << settings.orbExtractor.gridCellSize << '\n';

  const PassResult base = measure(settings, options->maxFrames);
  report(*out, "默认线程", base, options->maxFrames);

  if (options->threads > 0) {
    cv::setNumThreads(options->threads);
    const PassResult parallel = measure(settings, options->maxFrames);
    report(*out, "线程 " + std::to_string(options->threads), parallel, options->maxFrames);
    *out << "\n描述子逐位一致：" << (base.descriptorHash == parallel.descriptorHash ? "是" : "否")
         << '\n';
    cv::setNumThreads(0);
  }

  out->flush();
  return 0;
}
