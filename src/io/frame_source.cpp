#include "io/frame_source.h"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace sfc_slam::io {

namespace {

/// 把一行按空白切分成字段。
std::vector<std::string> splitFields(const std::string& line) {
  std::istringstream stream(line);
  std::vector<std::string> fields;
  std::string token;
  while (stream >> token) {
    fields.push_back(std::move(token));
  }
  return fields;
}

/// 判断是否是应该跳过的行：空行或以 '#' 开头的注释行。
bool isSkippable(const std::string& line) {
  const std::size_t first = line.find_first_not_of(" \t\r\n");
  return first == std::string::npos || line[first] == '#';
}

/// 解析一个双精度字段，失败时原样返回 false 而不抛异常（错误由调用方组织）。
bool parseDouble(const std::string& text, double& value) {
  try {
    std::size_t consumed = 0;
    value = std::stod(text, &consumed);
    return consumed == text.size();
  } catch (const std::exception&) {
    return false;
  }
}

/// 把可能相对于数据集根目录的路径解析成实际路径。
std::filesystem::path resolvePath(const std::string& datasetPath, const std::string& path) {
  const std::filesystem::path candidate(path);
  if (candidate.is_absolute()) {
    return candidate;
  }
  return std::filesystem::path(datasetPath) / candidate;
}

}  // namespace

std::string FrameSourceError::describe() const {
  if (field.empty()) {
    return message;
  }
  return "[" + field + "] " + message;
}

std::variant<std::vector<TimestampedEntry>, FrameSourceErrors> parseTimestampFile(
    const std::string& path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    return FrameSourceErrors{
        FrameSourceError{path, "无法打开时间戳文件（文件不存在或没有读权限）"}};
  }

  std::vector<TimestampedEntry> entries;
  FrameSourceErrors errors;
  std::string line;
  int lineNumber = 0;
  while (std::getline(stream, line)) {
    ++lineNumber;
    if (isSkippable(line)) {
      continue;
    }
    const std::vector<std::string> fields = splitFields(line);
    if (fields.size() < 2) {
      errors.push_back(FrameSourceError{
          path, "第 " + std::to_string(lineNumber) + " 行字段不足 2 个，无法解析为「时间戳 路径」"});
      continue;
    }
    TimestampedEntry entry;
    if (!parseDouble(fields[0], entry.timestamp)) {
      errors.push_back(FrameSourceError{path, "第 " + std::to_string(lineNumber) + " 行的时间戳 '" +
                                                  fields[0] + "' 不是合法数字"});
      continue;
    }
    entry.relativePath = fields[1];
    entries.push_back(std::move(entry));
  }

  if (!errors.empty()) {
    return errors;
  }
  if (entries.empty()) {
    return FrameSourceErrors{FrameSourceError{path, "文件中没有任何有效条目"}};
  }
  return entries;
}

std::variant<std::vector<FramePair>, FrameSourceErrors> parseAssociationsFile(
    const std::string& path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    return FrameSourceErrors{
        FrameSourceError{path, "无法打开关联文件（文件不存在或没有读权限）"}};
  }

  std::vector<FramePair> pairs;
  FrameSourceErrors errors;
  std::string line;
  int lineNumber = 0;
  while (std::getline(stream, line)) {
    ++lineNumber;
    if (isSkippable(line)) {
      continue;
    }
    const std::vector<std::string> fields = splitFields(line);
    if (fields.size() < 4) {
      errors.push_back(
          FrameSourceError{path, "第 " + std::to_string(lineNumber) +
                                     " 行字段不足 4 个，无法解析为「rgb时间 rgb路径 深度时间 深度路径」"});
      continue;
    }
    FramePair pair;
    if (!parseDouble(fields[0], pair.first.timestamp) ||
        !parseDouble(fields[2], pair.second.timestamp)) {
      errors.push_back(FrameSourceError{
          path, "第 " + std::to_string(lineNumber) + " 行的时间戳不是合法数字"});
      continue;
    }
    pair.first.relativePath = fields[1];
    pair.second.relativePath = fields[3];
    pairs.push_back(std::move(pair));
  }

  if (!errors.empty()) {
    return errors;
  }
  if (pairs.empty()) {
    return FrameSourceErrors{FrameSourceError{path, "文件中没有任何有效条目"}};
  }
  return pairs;
}

std::vector<FramePair> associateByTimestamp(const std::vector<TimestampedEntry>& rgb,
                                            const std::vector<TimestampedEntry>& depth,
                                            double maxDifference) {
  if (maxDifference < 0.0) {
    throw std::invalid_argument("associateByTimestamp: maxDifference 不能为负，实际为 " +
                                std::to_string(maxDifference));
  }
  if (rgb.empty() || depth.empty()) {
    return {};
  }

  // 索引排序，不改动调用方传进来的数组顺序。
  std::vector<std::size_t> rgbOrder(rgb.size());
  std::iota(rgbOrder.begin(), rgbOrder.end(), std::size_t{0});
  std::sort(rgbOrder.begin(), rgbOrder.end(), [&rgb](std::size_t lhs, std::size_t rhs) {
    return rgb[lhs].timestamp < rgb[rhs].timestamp;
  });

  std::vector<std::size_t> depthOrder(depth.size());
  std::iota(depthOrder.begin(), depthOrder.end(), std::size_t{0});
  std::sort(depthOrder.begin(), depthOrder.end(), [&depth](std::size_t lhs, std::size_t rhs) {
    return depth[lhs].timestamp < depth[rhs].timestamp;
  });

  struct Candidate {
    double difference = 0.0;
    std::size_t rgbIndex = 0;
    std::size_t depthIndex = 0;
  };
  std::vector<Candidate> candidates;

  // 双指针滑窗：rgb 时间戳递增 => 窗口下界单调右移，整体 O(n·k)，k 是窗口内条目数。
  std::size_t lower = 0;
  for (const std::size_t rgbPosition : rgbOrder) {
    const double target = rgb[rgbPosition].timestamp;
    while (lower < depthOrder.size() &&
           depth[depthOrder[lower]].timestamp < target - maxDifference) {
      ++lower;
    }
    for (std::size_t position = lower; position < depthOrder.size(); ++position) {
      const std::size_t depthIndex = depthOrder[position];
      const double delta = depth[depthIndex].timestamp - target;
      if (delta > maxDifference) {
        break;
      }
      candidates.push_back(Candidate{std::abs(delta), rgbPosition, depthIndex});
    }
  }

  // 先配差值最小的：与 TUM 官方 associate.py 的贪心顺序一致。
  // 并列时用时间戳兜底排序，保证同样的输入永远得到同样的输出（否则测试会随
  // 排序实现细节漂移）。
  std::sort(candidates.begin(), candidates.end(),
            [&rgb, &depth](const Candidate& lhs, const Candidate& rhs) {
              if (lhs.difference != rhs.difference) {
                return lhs.difference < rhs.difference;
              }
              const double lhsTime = rgb[lhs.rgbIndex].timestamp;
              const double rhsTime = rgb[rhs.rgbIndex].timestamp;
              if (lhsTime != rhsTime) {
                return lhsTime < rhsTime;
              }
              return depth[lhs.depthIndex].timestamp < depth[rhs.depthIndex].timestamp;
            });

  std::vector<bool> rgbUsed(rgb.size(), false);
  std::vector<bool> depthUsed(depth.size(), false);
  std::vector<FramePair> pairs;
  pairs.reserve(std::min(rgb.size(), depth.size()));

  for (const Candidate& candidate : candidates) {
    if (rgbUsed[candidate.rgbIndex] || depthUsed[candidate.depthIndex]) {
      continue;
    }
    rgbUsed[candidate.rgbIndex] = true;
    depthUsed[candidate.depthIndex] = true;
    pairs.emplace_back(rgb[candidate.rgbIndex], depth[candidate.depthIndex]);
  }

  // 对外按 RGB 时间戳升序，调用方可以直接顺序消费。
  std::sort(pairs.begin(), pairs.end(), [](const FramePair& lhs, const FramePair& rhs) {
    return lhs.first.timestamp < rhs.first.timestamp;
  });

  return pairs;
}

TumRgbdSource::TumRgbdSource(TumRgbdSourceConfig config, std::vector<FramePair> pairs)
    : mConfig(std::move(config)), mPairs(std::move(pairs)) {}

std::variant<std::unique_ptr<TumRgbdSource>, FrameSourceErrors> TumRgbdSource::open(
    const TumRgbdSourceConfig& config) {
  FrameSourceErrors errors;

  if (config.datasetPath.empty()) {
    errors.push_back(FrameSourceError{"DataSource.datasetPath", "数据集路径不能为空"});
    return errors;
  }

  const std::filesystem::path datasetRoot(config.datasetPath);
  std::error_code ignored;
  if (!std::filesystem::is_directory(datasetRoot, ignored)) {
    errors.push_back(FrameSourceError{"DataSource.datasetPath",
                                      "数据集目录不存在：" + config.datasetPath});
    return errors;
  }

  // 深度参数在这一层就校验：它们是换算米制的直接输入，错了后面全是错的。
  if (!(config.depthScale > 0.0)) {
    errors.push_back(FrameSourceError{"Camera.depthScale",
                                      "depthScale 必须为正，实际为 " + std::to_string(config.depthScale)});
  }
  if (!(config.depthMax > config.depthMin)) {
    errors.push_back(FrameSourceError{"Camera.depthMax",
                                      "depthMax (" + std::to_string(config.depthMax) +
                                          ") 必须大于 depthMin (" + std::to_string(config.depthMin) +
                                          ")"});
  }
  if (!errors.empty()) {
    return errors;
  }

  std::vector<FramePair> pairs;

  if (!config.associationsFile.empty()) {
    // 显式给了关联文件就完全以它为准，不再做自动配对——混用两种来源会让
    // 「为什么这一帧没跑」变得无法追查。
    const std::filesystem::path associationsPath =
        resolvePath(config.datasetPath, config.associationsFile);
    auto parsed = parseAssociationsFile(associationsPath.string());
    if (std::holds_alternative<FrameSourceErrors>(parsed)) {
      return std::get<FrameSourceErrors>(parsed);
    }
    pairs = std::get<std::vector<FramePair>>(parsed);
  } else {
    const std::filesystem::path rgbListPath = datasetRoot / "rgb.txt";
    const std::filesystem::path depthListPath = datasetRoot / "depth.txt";

    auto rgbParsed = parseTimestampFile(rgbListPath.string());
    if (std::holds_alternative<FrameSourceErrors>(rgbParsed)) {
      return std::get<FrameSourceErrors>(rgbParsed);
    }
    auto depthParsed = parseTimestampFile(depthListPath.string());
    if (std::holds_alternative<FrameSourceErrors>(depthParsed)) {
      return std::get<FrameSourceErrors>(depthParsed);
    }

    pairs = associateByTimestamp(std::get<std::vector<TimestampedEntry>>(rgbParsed),
                                 std::get<std::vector<TimestampedEntry>>(depthParsed),
                                 config.maxAssociationDifference);
    if (pairs.empty()) {
      errors.push_back(FrameSourceError{
          "DataSource.maxAssociationDifference",
          "rgb.txt 与 depth.txt 在 " + std::to_string(config.maxAssociationDifference) +
              " 秒容差内没有任何可配对的帧；请确认两个文件来自同一段采集"});
      return errors;
    }
  }

  return std::unique_ptr<TumRgbdSource>(new TumRgbdSource(config, std::move(pairs)));
}

std::optional<Frame> TumRgbdSource::next() {
  while (mIndex < mPairs.size()) {
    const FramePair& pair = mPairs[mIndex];
    ++mIndex;

    const std::filesystem::path colorPath =
        resolvePath(mConfig.datasetPath, pair.first.relativePath);
    const std::filesystem::path depthPath =
        resolvePath(mConfig.datasetPath, pair.second.relativePath);

    // 深度必须按原样读：TUM 的深度 PNG 是 16 位量化值，IMREAD_COLOR 会把它压成 8 位。
    cv::Mat rawDepth = cv::imread(depthPath.string(), cv::IMREAD_UNCHANGED);
    cv::Mat color = cv::imread(colorPath.string(), cv::IMREAD_COLOR);
    if (color.empty() || rawDepth.empty()) {
      ++mSkippedFrames;
      continue;
    }

    Frame frame;
    frame.timestamp = pair.first.timestamp;
    frame.color = std::move(color);
    frame.depthMeters =
        convertDepthToMeters(rawDepth, mConfig.depthScale, mConfig.depthMin, mConfig.depthMax);

    if (mConfig.throttle && mPreviousTimestamp > 0.0) {
      const double delta = frame.timestamp - mPreviousTimestamp;
      // 上限 1 秒：数据集中间有长时间空档时不该真的睡那么久。
      if (delta > 0.0 && delta < 1.0) {
        std::this_thread::sleep_for(std::chrono::duration<double>(delta));
      }
    }
    mPreviousTimestamp = frame.timestamp;

    return frame;
  }
  return std::nullopt;
}

bool TumRgbdSource::isDone() const { return mIndex >= mPairs.size(); }

std::size_t TumRgbdSource::size() const { return mPairs.size(); }

std::string TumRgbdSource::name() const { return "TumRgbdSource(" + mConfig.datasetPath + ")"; }

}  // namespace sfc_slam::io
