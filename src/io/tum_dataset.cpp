#include "io/tum_dataset.h"

#include <opencv2/imgcodecs.hpp>

#include <utility>

namespace sfc_slam::io {

namespace {

/// 把可能相对于数据集根目录的路径解析成实际路径。
std::filesystem::path resolvePath(const std::string& datasetPath, const std::string& path) {
  const std::filesystem::path candidate(path);
  if (candidate.is_absolute()) {
    return candidate;
  }
  return std::filesystem::path(datasetPath) / candidate;
}

}  // namespace

FrameSourceErrors validateTumSourceConfig(const TumRgbdSourceConfig& config) {
  FrameSourceErrors errors;

  if (config.datasetPath.empty()) {
    errors.push_back(FrameSourceError{"DataSource.datasetPath", "数据集路径不能为空"});
    return errors;
  }

  std::error_code ignored;
  if (!std::filesystem::is_directory(config.datasetPath, ignored)) {
    errors.push_back(FrameSourceError{"DataSource.datasetPath",
                                      "数据集目录不存在：" + config.datasetPath});
  }

  // 深度参数在这一层就校验：它们是换算米制的直接输入，错了后面全是错的。
  if (!(config.depthScale > 0.0)) {
    errors.push_back(FrameSourceError{"Camera.depthScale",
                                      "depthScale 必须为正，实际为 " +
                                          std::to_string(config.depthScale)});
  }
  if (!(config.depthScaleCorrection > 0.0)) {
    errors.push_back(FrameSourceError{"Camera.depthScaleCorrection",
                                      "depthScaleCorrection 必须为正，实际为 " +
                                          std::to_string(config.depthScaleCorrection)});
  }
  if (!(config.depthMax > config.depthMin)) {
    errors.push_back(FrameSourceError{"Camera.depthMax",
                                      "depthMax (" + std::to_string(config.depthMax) +
                                          ") 必须大于 depthMin (" + std::to_string(config.depthMin) +
                                          ")"});
  }

  return errors;
}

std::variant<std::vector<FramePair>, FrameSourceErrors> resolveTumPairs(
    const TumRgbdSourceConfig& config) {
  if (!config.associationsFile.empty()) {
    // 显式给了关联文件就完全以它为准，不再做自动配对——混用两种来源会让
    // 「为什么这一帧没跑」变得无法追查。
    const std::filesystem::path associationsPath =
        resolvePath(config.datasetPath, config.associationsFile);
    auto parsed = parseAssociationsFile(associationsPath.string());
    if (std::holds_alternative<FrameSourceErrors>(parsed)) {
      return std::get<FrameSourceErrors>(parsed);
    }
    std::vector<FramePair> pairs = std::get<std::vector<FramePair>>(std::move(parsed));
    if (pairs.empty()) {
      return FrameSourceErrors{FrameSourceError{"DataSource.associationsFile",
                                               "关联文件里没有任何有效配对：" + associationsPath.string()}};
    }
    return pairs;
  }

  const std::filesystem::path datasetRoot(config.datasetPath);
  auto rgbParsed = parseTimestampFile((datasetRoot / "rgb.txt").string());
  if (std::holds_alternative<FrameSourceErrors>(rgbParsed)) {
    return std::get<FrameSourceErrors>(rgbParsed);
  }
  auto depthParsed = parseTimestampFile((datasetRoot / "depth.txt").string());
  if (std::holds_alternative<FrameSourceErrors>(depthParsed)) {
    return std::get<FrameSourceErrors>(depthParsed);
  }

  std::vector<FramePair> pairs = associateByTimestamp(
      std::get<std::vector<TimestampedEntry>>(rgbParsed),
      std::get<std::vector<TimestampedEntry>>(depthParsed), config.maxAssociationDifference);
  if (pairs.empty()) {
    return FrameSourceErrors{FrameSourceError{
        "DataSource.maxAssociationDifference",
        "rgb.txt 与 depth.txt 在 " + std::to_string(config.maxAssociationDifference) +
            " 秒容差内没有任何可配对的帧；请确认两个文件来自同一段采集"}};
  }
  return pairs;
}

TumFrameFiles resolveTumFrameFiles(const std::string& datasetPath, const FramePair& pair) {
  return TumFrameFiles{resolvePath(datasetPath, pair.first.relativePath),
                       resolvePath(datasetPath, pair.second.relativePath)};
}

std::optional<Frame> loadTumFrame(const TumRgbdSourceConfig& config, const FramePair& pair) {
  const TumFrameFiles files = resolveTumFrameFiles(config.datasetPath, pair);

  // 深度必须按原样读：TUM 的深度 PNG 是 16 位量化值，IMREAD_COLOR 会把它压成 8 位。
  cv::Mat rawDepth = cv::imread(files.depth.string(), cv::IMREAD_UNCHANGED);
  cv::Mat color = cv::imread(files.color.string(), cv::IMREAD_COLOR);
  if (color.empty() || rawDepth.empty()) {
    return std::nullopt;
  }

  Frame frame;
  frame.timestamp = pair.first.timestamp;
  frame.color = std::move(color);
  frame.depthMeters = convertDepthToMeters(rawDepth, config.depthScale, config.depthMin,
                                           config.depthMax, config.depthScaleCorrection);
  return frame;
}

TumDataset::TumDataset(TumRgbdSourceConfig config, std::vector<FramePair> pairs)
    : mConfig(std::move(config)), mPairs(std::move(pairs)) {}

std::variant<std::unique_ptr<TumDataset>, FrameSourceErrors> TumDataset::open(
    const TumRgbdSourceConfig& config) {
  FrameSourceErrors errors = validateTumSourceConfig(config);
  if (!errors.empty()) {
    return errors;
  }

  auto resolved = resolveTumPairs(config);
  if (std::holds_alternative<FrameSourceErrors>(resolved)) {
    return std::get<FrameSourceErrors>(resolved);
  }

  return std::unique_ptr<TumDataset>(
      new TumDataset(config, std::get<std::vector<FramePair>>(std::move(resolved))));
}

std::optional<double> TumDataset::timestampAt(std::size_t index) const {
  if (index >= mPairs.size()) {
    return std::nullopt;
  }
  return mPairs[index].first.timestamp;
}

std::optional<Frame> TumDataset::frameAt(std::size_t index) const {
  if (index >= mPairs.size()) {
    return std::nullopt;
  }
  std::optional<Frame> frame = loadTumFrame(mConfig, mPairs[index]);
  if (!frame.has_value()) {
    mSkippedFrames.fetch_add(1, std::memory_order_relaxed);
  }
  return frame;
}

std::size_t TumDataset::skippedFrames() const {
  return mSkippedFrames.load(std::memory_order_relaxed);
}

std::string TumDataset::name() const { return "TumDataset(" + mConfig.datasetPath + ")"; }

}  // namespace sfc_slam::io
