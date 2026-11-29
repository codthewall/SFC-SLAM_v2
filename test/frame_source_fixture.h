#pragma once

/**
 * @file frame_source_fixture.h
 * @brief TUM RGB-D 数据源测试的共享夹具：临时目录、合成图像、合成数据集。
 *
 * 为什么独立成文件：`convertDepthToMeters` / 时间戳解析 / 关联 的测试
 * （test_frame_source.cpp）与 `TumRgbdSource` 的端到端测试
 * （test_tum_rgbd_source.cpp）必须用同一套目录布局与量化值约定，
 * 否则「5000 代表 1 米」这类约定会在两个文件里各写一份、迟早漂移。
 * R-012 的单文件 400 行上限也要求按职责拆开。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <filesystem>
#include <fstream>
#include <string>

#include "io/frame_source.h"

namespace sfc_slam::io {

/// 一个会自动清理的临时目录，用来放合成的数据集。
class TempDir {
 public:
  TempDir() {
    static int counter = 0;
    mPath = std::filesystem::temp_directory_path() /
            ("sfc_slam_framesource_" + std::to_string(++counter));
    std::error_code ignored;
    std::filesystem::remove_all(mPath, ignored);
    std::filesystem::create_directories(mPath);
  }

  ~TempDir() {
    std::error_code ignored;
    std::filesystem::remove_all(mPath, ignored);
  }

  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;

  [[nodiscard]] std::filesystem::path path() const { return mPath; }

  /// 相对路径建目录并写文本文件，返回文件绝对路径。
  std::string writeText(const std::string& relative, const std::string& content) {
    const std::filesystem::path target = mPath / relative;
    std::filesystem::create_directories(target.parent_path());
    std::ofstream stream(target, std::ios::binary);
    stream << content;
    stream.close();
    return target.string();
  }

 private:
  std::filesystem::path mPath;
};

/// 写一张 8 位三通道图，像素值由 seed 决定，便于区分不同帧。
inline void writeColorImage(const std::filesystem::path& path, int seed) {
  std::filesystem::create_directories(path.parent_path());
  cv::Mat image(8, 8, CV_8UC3, cv::Scalar(seed, seed + 1, seed + 2));
  EXPECT_TRUE(cv::imwrite(path.string(), image));
}

/// 写一张 16 位深度图，全部填充同一个原始量化值。
inline void writeDepthImage(const std::filesystem::path& path, unsigned short rawValue) {
  std::filesystem::create_directories(path.parent_path());
  cv::Mat depth(8, 8, CV_16UC1, cv::Scalar(rawValue));
  EXPECT_TRUE(cv::imwrite(path.string(), depth));
}

/// 一个最小的可用 TUM 布局数据集：两帧 rgb、两帧 depth，时间差 10ms 可配对。
///
/// 两帧深度量化值分别给 5000（=1.0 米）与 2500（=0.5 米），
/// 这样「除以 depthScale」与「量程裁剪」两条逻辑都能被断言到。
struct SyntheticDataset {
  TempDir dir;
  std::string root;

  SyntheticDataset() {
    root = dir.path().string();
    writeColorImage(dir.path() / "rgb" / "1.0.png", 10);
    writeColorImage(dir.path() / "rgb" / "2.0.png", 20);
    writeDepthImage(dir.path() / "depth" / "0.99.png", 5000);
    writeDepthImage(dir.path() / "depth" / "1.99.png", 2500);

    dir.writeText("rgb.txt",
                  "# timestamp filename\n"
                  "1.000000 rgb/1.0.png\n"
                  "2.000000 rgb/2.0.png\n");
    dir.writeText("depth.txt",
                  "# timestamp filename\n"
                  "0.990000 depth/0.99.png\n"
                  "1.990000 depth/1.99.png\n");
  }

  TumRgbdSourceConfig config() const {
    TumRgbdSourceConfig result;
    result.datasetPath = root;
    result.depthScale = 5000.0;
    result.depthMin = 0.1;
    result.depthMax = 10.0;
    result.throttle = false;
    return result;
  }
};

}  // namespace sfc_slam::io
