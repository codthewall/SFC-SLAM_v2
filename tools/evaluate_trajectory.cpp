/**
 * @file evaluate_trajectory.cpp
 * @brief 命令行轨迹评测：读真值 + 估计轨迹，输出 ATE / RPE。
 *
 * 与 `tools/evaluate.py` 的分工：那个脚本封装 `evo`，功能更全（画图、对齐方式
 * 可选），但要求本机有 Python + evo。这个 C++ 工具没有外部依赖，`ctest` 之外
 * 也能直接在评测机上跑，是 CI 与「换台机器先看个数」的默认路径。两者读的是同
 * 一份 TUM 八列文件，指标定义也来自同一份实现（`src/io/trajectory_evaluation`），
 * 所以数字可以直接对照。
 *
 * 用法：
 *   sfc_evaluate <真值轨迹> <估计轨迹> [选项]
 *
 * 选项：
 *   --max-diff <秒>   时间戳关联上限（默认 0.02）
 *   --no-align        不做 SE(3) 对齐（ATE 会更大，但能看出原始偏移）
 *   --outlier <米>    离群点阈值（默认 0.5）
 *   --label <名字>    报告标题里的名字（默认用估计文件名）
 *   --out <路径>      把报告另存一份到文件
 *   -h, --help        打印本帮助
 *
 * 退出码：0 成功；1 参数错误或评测失败。
 */

#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "io/trajectory_evaluation.h"
#include "io/trajectory_writer.h"

namespace {

/// 命令行参数。
struct Options {
  std::string referencePath;
  std::string estimatePath;
  std::string label;
  std::string outputPath;
  double maxTimeDifference = 0.02;
  double outlierThresholdMeters = 0.5;
  bool align = true;
  bool similarity = false;
};

/// 打印用法；调用方负责返回退出码。
void printUsage(std::ostream& stream) {
  stream << "用法：sfc_evaluate <真值轨迹> <估计轨迹> [选项]\n"
         << "  --max-diff <秒>   时间戳关联上限（默认 0.02）\n"
         << "  --no-align        不做 SE(3) 对齐\n"
         << "  --similarity      额外报放开尺度的诊断（不进验收口径）\n"
         << "  --outlier <米>    离群点阈值（默认 0.5）\n"
         << "  --label <名字>    报告标题里的名字\n"
         << "  --out <路径>      报告另存一份到文件\n"
         << "  -h, --help        打印本帮助\n";
}

/// 解析一个正浮点数；失败返回空。
std::optional<double> parsePositive(const std::string& text) {
  try {
    const double value = std::stod(text);
    if (!(value > 0.0)) {
      return std::nullopt;
    }
    return value;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

/// 解析命令行；成功返回选项，失败返回空（并已打印原因）。
std::optional<Options> parseArguments(int argc, char** argv) {
  Options options;
  std::vector<std::string> positional;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "-h" || argument == "--help") {
      printUsage(std::cout);
      std::exit(0);
    }
    if (argument == "--no-align") {
      options.align = false;
      continue;
    }
    if (argument == "--similarity") {
      options.similarity = true;
      continue;
    }
    const bool needsValue =
        (argument == "--max-diff" || argument == "--outlier" || argument == "--label" ||
         argument == "--out");
    if (needsValue) {
      if (index + 1 >= argc) {
        std::cerr << "参数 " << argument << " 缺少取值\n";
        return std::nullopt;
      }
      const std::string value = argv[++index];
      if (argument == "--label") {
        options.label = value;
      } else if (argument == "--out") {
        options.outputPath = value;
      } else {
        const std::optional<double> parsed = parsePositive(value);
        if (!parsed.has_value()) {
          std::cerr << "参数 " << argument << " 需要正数，收到：" << value << '\n';
          return std::nullopt;
        }
        if (argument == "--max-diff") {
          options.maxTimeDifference = *parsed;
        } else {
          options.outlierThresholdMeters = *parsed;
        }
      }
      continue;
    }
    if (argument.rfind("--", 0) == 0) {
      std::cerr << "未知选项：" << argument << '\n';
      return std::nullopt;
    }
    positional.push_back(argument);
  }

  if (positional.size() != 2) {
    std::cerr << "需要两个轨迹文件（真值、估计），实际收到 " << positional.size() << " 个\n";
    return std::nullopt;
  }
  options.referencePath = positional[0];
  options.estimatePath = positional[1];
  if (options.label.empty()) {
    options.label = std::filesystem::path(options.estimatePath).filename().string();
  }
  return options;
}

/// 读轨迹；失败时打印每条错误并返回空。
std::optional<std::vector<sfc_slam::io::TrajectorySample>> loadTrajectory(const std::string& path,
                                                                        const char* role) {
  auto outcome = sfc_slam::io::parseTrajectoryFile(path);
  if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&outcome)) {
    std::cerr << role << "轨迹读取失败（" << path << "）：\n";
    std::size_t printed = 0;
    for (const auto& error : *errors) {
      if (printed >= 8) {
        std::cerr << "  …… 另有 " << (errors->size() - printed) << " 条\n";
        break;
      }
      std::cerr << "  " << error.describe() << '\n';
      ++printed;
    }
    return std::nullopt;
  }
  return std::get<std::vector<sfc_slam::io::TrajectorySample>>(outcome);
}

/// 把报告写到文件；失败只告警，不影响退出码。
void saveReport(const std::string& path, const std::string& report) {
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::error_code ignored;
    std::filesystem::create_directories(target.parent_path(), ignored);
  }
  std::ofstream stream(target, std::ios::binary | std::ios::trunc);
  if (!stream) {
    std::cerr << "无法写入报告文件：" << path << '\n';
    return;
  }
  stream << report;
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> options = parseArguments(argc, argv);
  if (!options.has_value()) {
    printUsage(std::cerr);
    return 1;
  }

  const auto reference = loadTrajectory(options->referencePath, "真值");
  if (!reference.has_value()) {
    return 1;
  }
  const auto estimate = loadTrajectory(options->estimatePath, "估计");
  if (!estimate.has_value()) {
    return 1;
  }

  sfc_slam::io::EvaluationConfig config;
  config.maxTimeDifference = options->maxTimeDifference;
  config.alignForAte = options->align;
  config.outlierThresholdMeters = options->outlierThresholdMeters;
  config.similarityDiagnostic = options->similarity;

  const sfc_slam::io::EvaluationOutcome outcome =
      sfc_slam::io::evaluateTrajectory(*reference, *estimate, config);
  if (const auto* error = std::get_if<sfc_slam::io::EvaluationError>(&outcome)) {
    std::cerr << "评测失败：" << error->describe() << '\n';
    return 1;
  }

  const auto& result = std::get<sfc_slam::io::EvaluationResult>(outcome);
  const std::string report = sfc_slam::io::describeEvaluation(result, options->label);
  std::cout << report;
  if (!options->outputPath.empty()) {
    saveReport(options->outputPath, report);
  }
  return 0;
}
