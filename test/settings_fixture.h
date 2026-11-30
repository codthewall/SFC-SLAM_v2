#pragma once

/**
 * @file settings_fixture.h
 * @brief 配置加载测试的共享夹具：一份合法 YAML、临时文件、加载/找错误的辅助。
 *
 * 为什么独立成文件：`test_settings.cpp`（正常加载 + 文件级错误）与
 * `test_settings_validation.cpp`（字段取值/枚举/聚合）必须基于**同一份**
 * 基准配置构造变体，否则「把 nnRatio 改成 1.4」这类断言在两个文件里
 * 参照的原文不同、改动一个字段会让另一个文件的 replaceOnce 静默失效。
 * R-012 的单文件 400 行上限也要求按职责拆开。
 */

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "io/settings.h"

namespace sfc_slam::io {

/// 一份最小可用配置，各字段取值与 P3.1 期望一致，便于逐字段断言。
inline constexpr std::string_view kValidConfig = R"(
Camera:
  type: PinholeRGBD
  fx: 517.3
  fy: 516.5
  cx: 318.6
  cy: 255.3
  k1: 0.2624
  k2: -0.9531
  p1: 0.0054
  p2: 0.0026
  k3: 0.0
  depthScale: 5000.0
  depthMin: 0.1
  depthMax: 10.0
  width: 640
  height: 480
  fps: 30.0
ORBExtractor:
  nFeatures: 1000
  nLevels: 8
  scaleFactor: 1.2
  iniThFAST: 20
  minThFAST: 7
  gridCellSize: 32
FeatureMatcher:
  nnRatio: 0.7
  maxHammingDistance: 64
  ransacThreshold: 3.0
  ransacMaxIterations: 1000
  ransacConfidence: 0.99
Tracking:
  motionModelWindow: 2
  pnpReprojectionError: 4.0
  pnpIterations: 200
  pnpConfidence: 0.99
  minInliers: 30
  matchSearchRadius: 20.0
  matchRatioTest: 0.75
  minFramesBetweenKeyFrames: 20
  maxFramesBetweenKeyFrames: 30
  keyFrameMaxTrackedRatio: 0.9
  keyFrameMinInlierRatio: 0.25
  keyFrameEmergencyTrackedRatio: 0.25
  keyFrameMinInlierCount: 20
LocalMapping:
  minParallaxDeg: 1.0
  maxReprojectionError: 4.0
  minObservations: 1
  useMeasuredDepth: true
  asyncLocalBa: false
  redundantKeyFrameRatio: 0.9
Optimization:
  maxIterations: 20
  convergenceThreshold: 0.001
  lambdaInitial: 0.00001
  depthSigmaMeters: 0.005
  depthHuberMeters: 0.05
  verbose: false
DataSource:
  type: TUM_RGBD
  datasetPath: "data/rgbd_dataset_freiburg1_xyz"
  associationsFile: ""
  throttle: false
Output:
  trajectoryPath: "results/trajectory.txt"
  logPath: "results/logs"
  logLevel: info
)";

/// 把 YAML 文本写到临时文件并立刻加载，返回加载结果。
///
/// 用临时文件而不是内存字符串，因为 loadSettings 的对外契约就是「从路径读」，
/// 测内存解析会绕开真实入口（文件不存在/无权限等分支就测不到了）。
class TempYaml {
 public:
  explicit TempYaml(std::string_view content) {
    static int counter = 0;
    mPath = std::filesystem::temp_directory_path() /
            ("sfc_slam_settings_" + std::to_string(++counter) + ".yaml");
    std::ofstream stream(mPath, std::ios::binary);
    stream << content;
    stream.close();
  }

  ~TempYaml() {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  TempYaml(const TempYaml&) = delete;
  TempYaml& operator=(const TempYaml&) = delete;
  TempYaml(TempYaml&&) = delete;
  TempYaml& operator=(TempYaml&&) = delete;

  [[nodiscard]] std::string path() const { return mPath.string(); }

 private:
  std::filesystem::path mPath;
};

/// 加载一段 YAML 文本并断言成功，返回 Settings。
inline Settings loadOk(std::string_view content) {
  TempYaml file(content);
  SettingsResult result = loadSettings(file.path());
  EXPECT_TRUE(std::holds_alternative<Settings>(result))
      << (std::holds_alternative<SettingsErrors>(result)
              ? describeErrors(std::get<SettingsErrors>(result))
              : std::string{});
  return std::holds_alternative<Settings>(result) ? std::get<Settings>(result) : Settings{};
}

/// 加载一段 YAML 文本并断言失败，返回错误列表。
inline SettingsErrors loadErr(std::string_view content) {
  TempYaml file(content);
  SettingsResult result = loadSettings(file.path());
  EXPECT_TRUE(std::holds_alternative<SettingsErrors>(result)) << "本用例应当报错却加载成功";
  return std::holds_alternative<SettingsErrors>(result) ? std::get<SettingsErrors>(result)
                                                       : SettingsErrors{};
}

/// 在某条错误里找字段路径，找不到返回 nullptr。
inline const SettingsError* findError(const SettingsErrors& errors, std::string_view field) {
  for (const SettingsError& error : errors) {
    if (error.field == field) {
      return &error;
    }
  }
  return nullptr;
}

/// 把 kValidConfig 里的某段替换成给定文本，用于构造「缺字段」「错取值」的变体。
inline std::string replaceOnce(std::string text, std::string_view from, std::string_view to) {
  const std::size_t position = text.find(from);
  if (position != std::string::npos) {
    text.replace(position, from.size(), to);
  }
  return text;
}

}  // namespace sfc_slam::io
