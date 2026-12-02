#include <spdlog/spdlog.h>

#include <cstddef>
#include <exception>
#include <string>

#include "system/system.h"

namespace {

/// 命令行选项。
struct Options {
  std::string settingsPath;            ///< 配置文件的路径。
  std::size_t maxFrames = 0;           ///< 处理帧数上限，0 表示不限制。
  std::string oraclePosePath;          ///< 真值轨迹路径；空表示不做 oracle 注入。
};

/**
 * @brief 解析命令行参数。
 *
 * 支持 `sfc_slam_run <settings.yaml> [--max-frames N] [--oracle-pose GT.txt]`。
 * 限制帧数是为了让参数筛选不必跑完整段序列（fr2_desk 全量约 250 s，前 400 帧约 26 s）。
 * 注意截断会改变关键帧分支走向，所以限帧结果只用于筛选，不用于验收（R-040）。
 * `--oracle-pose` 打开诊断模式：每帧用真值位姿当初值，量单帧观测的位姿下界。
 *
 * @param argc 参数个数。
 * @param argv 参数数组。
 * @param options 输出参数，失败时不修改。
 * @return 解析成功返回 true；参数不合法返回 false（已记录原因）。
 */
bool parseOptions(int argc, char** argv, Options& options) {
  Options parsed;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--max-frames") {
      if (index + 1 >= argc) {
        spdlog::error("--max-frames 后面要跟一个正整数");
        return false;
      }
      try {
        const unsigned long long value = std::stoull(argv[++index]);
        parsed.maxFrames = static_cast<std::size_t>(value);
      } catch (const std::exception& error) {
        spdlog::error("--max-frames 的值无法解析：{}", error.what());
        return false;
      }
      continue;
    }
    if (argument == "--oracle-pose") {
      if (index + 1 >= argc) {
        spdlog::error("--oracle-pose 后面要跟真值轨迹路径");
        return false;
      }
      parsed.oraclePosePath = argv[++index];
      continue;
    }
    if (!parsed.settingsPath.empty()) {
      spdlog::error("多余的位置参数：{}", argument);
      return false;
    }
    parsed.settingsPath = argument;
  }
  if (parsed.settingsPath.empty()) {
    spdlog::error("用法：sfc_slam_run <settings.yaml> [--max-frames N] [--oracle-pose GT.txt]");
    return false;
  }
  options = parsed;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!parseOptions(argc, argv, options)) {
    return 1;
  }

  try {
    sfc_slam::system::System slam{options.settingsPath};
    spdlog::info("系统版本 {}", slam.version());
    if (!options.oraclePosePath.empty()) {
      slam.loadOraclePoses(options.oraclePosePath);
      spdlog::warn("oracle 注入：每帧用真值位姿当初值，写出的轨迹量的是单帧观测下界，不是可交付精度");
    }
    if (options.maxFrames > 0) {
      spdlog::warn("限帧运行：最多处理 {} 帧，结果只作筛选、不进验收", options.maxFrames);
    }

    std::size_t processed = 0;
    while (slam.trackNext()) {
      ++processed;
      if (options.maxFrames > 0 && processed >= options.maxFrames) {
        spdlog::warn("已达到限帧 {}，提前结束", options.maxFrames);
        break;
      }
    }

    slam.shutdown();
    return 0;
  } catch (const std::exception& e) {
    spdlog::error("运行失败：{}", e.what());
    return 1;
  }
}
