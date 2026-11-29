#pragma once

/**
 * @file system_pipeline_fixture.h
 * @brief 跑完整条 `System` 链路所需的合成件与临时文件助手。
 *
 * 拆分自 `test_system.cpp`：三个测试文件（pipeline / trajectory / wiring）都要
 * 同一套「6 帧合成序列 + 注入式帧源 + 序列化提取器」，各写一份必然分叉。
 *
 * 用合成件而不是真数据集：这里要钉住的是「编排顺序与接线」，真数据集的成败还
 * 叠着参数与图像质量，失败时分不清是哪一层的问题。
 */

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "io/frame.h"
#include "io/settings.h"
#include "system/system.h"
#include "system_fixture.h"

namespace sfc_slam::test {

/// 一条短序列：6 帧、每帧 0.05 米。
///
/// 初始点数取 120 而不是刚好 100：`Initializer` 默认要求 `minMapPoints = 100`，
/// 刚好卡在门槛上时，只要生成器因为避让像素碰撞少收几个点，首帧就会初始化失败，
/// 而失败原因看起来像「编排错了」。留 20 个余量让这条断言稳定。
inline constexpr std::size_t kFrameCount = 6;
inline constexpr double kStepMeters = 0.05;
inline constexpr std::size_t kInitialPointCount = 120;
/// 首帧没有深度、留给三角化去建的点数（见 `makeSyntheticSequence` 的说明）。
inline constexpr std::size_t kDeferredPointCount = 40;
inline constexpr std::size_t kTotalPointCount = kInitialPointCount + kDeferredPointCount;

/// 初始化阶段要求的地图点数下限在合成场景里只给 40 个点，因此这里关掉默认门槛。
///
/// 生产配置里 `kDefaultMinMapPoints = 100` 是针对真实图像留的余量；合成场景的
/// 点数由生成器写死，用 100 会让每一帧都判「初始化失败」，测的就不是编排了。
inline io::Settings pipelineSettings() {
  io::Settings settings = syntheticSettings();
  settings.tracking.minInliers = 4;
  return settings;
}

/// 一套跑完整链路所需的全部件。
struct PipelineRig {
  camera::PinholeRgbdCamera camera = makeCamera();
  SyntheticSequence sequence = makeSyntheticSequence(camera, kFrameCount, kStepMeters,
                                                      kInitialPointCount, kDeferredPointCount);
  std::shared_ptr<SequenceExtractor> extractor;
  std::vector<io::Frame> frames;

  PipelineRig() {
    extractor = std::make_shared<SequenceExtractor>(makeFeatureSequence(sequence));
    frames = makeSyntheticFrames(sequence);
  }

  /// 每个新 System 都要一份新的帧源（帧源是一次性消耗品），提取器则要新的，
  /// 因为 `SequenceExtractor` 自己记着读到第几帧。
  system::SystemDependencies dependencies() {
    extractor = std::make_shared<SequenceExtractor>(makeFeatureSequence(sequence));
    system::SystemDependencies deps;
    deps.frameSource = std::make_unique<ReplayFrameSource>(frames);
    deps.extractor = extractor;
    return deps;
  }
};

/// 跑完整条序列，返回每次 `trackRgbd` 的报告。
inline std::vector<system::FrameReport> runPipeline(system::System& slam,
                                                    const std::vector<io::Frame>& frames) {
  std::vector<system::FrameReport> reports;
  reports.reserve(frames.size());
  for (const io::Frame& frame : frames) {
    reports.push_back(slam.trackRgbd(frame));
  }
  return reports;
}

/// 临时文件路径，析构时删除——测试不该在仓库里留垃圾。
class TempPath {
 public:
  explicit TempPath(std::string name) {
    const std::filesystem::path base = std::filesystem::temp_directory_path();
    mPath = base / ("sfc_slam_test_" + std::move(name));
  }

  ~TempPath() {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  TempPath(const TempPath&) = delete;
  TempPath& operator=(const TempPath&) = delete;

  [[nodiscard]] std::string text() const { return mPath.string(); }

  [[nodiscard]] std::vector<std::string> lines() const {
    std::ifstream input(mPath);
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
      if (!line.empty()) {
        rows.push_back(line);
      }
    }
    return rows;
  }

 private:
  std::filesystem::path mPath;
};

}  // namespace sfc_slam::test
