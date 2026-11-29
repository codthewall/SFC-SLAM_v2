/**
 * @file feature_matcher_fixture.h
 * @brief `test_feature_matcher*.cpp` 共用的描述子/关键点构造助手。
 *
 * 这批助手全部是「造确定性数据」的：描述子用索引派生而不是随机数（避免结果随种子
 * 或标准库实现漂移），关键点按像素网格铺开。两个测试文件（匹配核心、几何校验）
 * 都要用，所以抽到头文件里，避免第二份拷贝。
 */

#pragma once

#include <array>
#include <cstddef>
#include <opencv2/core.hpp>
#include <vector>

#include "features/feature_matcher.h"
#include "features/orb_extractor.h"

namespace sfc_slam::features::test {

inline constexpr int kDescriptorBytes = OrbExtractor::kDescriptorBytes;

/// 与仓库样例配置一致的一组匹配参数；各项可在用例里单独改写。
inline FeatureMatcherConfig makeConfig() {
  FeatureMatcherConfig config;
  config.nnRatio = 0.7;
  config.maxHammingDistance = 64;
  config.ransacThreshold = 3.0;
  config.ransacMaxIterations = 2000;
  config.ransacConfidence = 0.99;
  config.crossCheck = true;
  return config;
}

inline KeyPoint makeKeyPoint(double x, double y) {
  KeyPoint keyPoint;
  keyPoint.pixel = Pixel(x, y);
  keyPoint.level = 0;
  keyPoint.scale = 1.0;
  keyPoint.bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
  return keyPoint;
}

/// 全部为 0x00 的描述子：任意两行之间距离为 0。
inline cv::Mat zeroDescriptors(int count) {
  return cv::Mat::zeros(count, kDescriptorBytes, CV_8U);
}

/// 与全零描述子距离恰好为 bitCount 的描述子（把低 bitCount 位置 1）。
inline std::array<unsigned char, kDescriptorBytes> descriptorWithBits(int bitCount) {
  std::array<unsigned char, kDescriptorBytes> bytes{};
  for (int bit = 0; bit < bitCount; ++bit) {
    bytes[static_cast<std::size_t>(bit / 8)] |= static_cast<unsigned char>(1u << (bit % 8));
  }
  return bytes;
}

/// 一行全 0x00，一行低 bits 位置 1 的两行描述子矩阵。
inline cv::Mat twoRowDescriptors(int secondRowBits) {
  cv::Mat descriptors = zeroDescriptors(2);
  const auto bytes = descriptorWithBits(secondRowBits);
  for (int column = 0; column < kDescriptorBytes; ++column) {
    descriptors.at<unsigned char>(1, column) = bytes[static_cast<std::size_t>(column)];
  }
  return descriptors;
}

/// 单行描述子，低 bits 位置 1。
inline cv::Mat singleRowDescriptors(int bits) {
  cv::Mat descriptors(1, kDescriptorBytes, CV_8U);
  const auto bytes = descriptorWithBits(bits);
  for (int column = 0; column < kDescriptorBytes; ++column) {
    descriptors.at<unsigned char>(0, column) = bytes[static_cast<std::size_t>(column)];
  }
  return descriptors;
}

/// 用确定性的「索引派生」字节填充 count 行描述子：不同行内容不同、二值分布均匀。
///
/// 不用随机数，避免测试结果随种子或标准库实现漂移。
inline cv::Mat derivedDescriptors(int count) {
  cv::Mat descriptors(count, kDescriptorBytes, CV_8U);
  for (int row = 0; row < count; ++row) {
    for (int column = 0; column < kDescriptorBytes; ++column) {
      const int value = (row * 37 + column * 91 + 13) % 256;
      descriptors.at<unsigned char>(row, column) = static_cast<unsigned char>(value);
    }
  }
  return descriptors;
}

/// 按像素网格铺开 count 个关键点，整体平移 offset。
inline Features makeFeatures(int count, double offset = 0.0) {
  Features features;
  features.descriptors = derivedDescriptors(count);
  features.keyPoints.reserve(static_cast<std::size_t>(count));
  for (int row = 0; row < count; ++row) {
    features.keyPoints.push_back(makeKeyPoint(offset + static_cast<double>(row % 40) * 8.0,
                                             offset + static_cast<double>(row / 40) * 8.0));
  }
  return features;
}

}  // namespace sfc_slam::features::test
