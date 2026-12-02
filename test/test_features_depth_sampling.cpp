/**
 * @file test_features_depth_sampling.cpp
 * @brief 深度取样唯一实现（features/depth_sampling.h）的取值语义。
 *
 * 这个文件守的是「重构不改变既有轨迹」：2026-12-02 之前 mapping / features / tracking
 * 三处各有一份取样代码，合并后必须逐位复现历史行为，否则 fr2 的 32.463 mm 基线
 * 会在没人察觉的情况下换一条轨迹分支（R-040）。因此这里专门钉住三件事：
 * 1. 半径 0 时就是「最近格单像素」，逐位等于旧实现；
 * 2. 偶数个样本取上中位——旧 `robustDepthAt` 用的是 `nth_element(begin(), begin()+n/2)`，
 *    改成下中位会让每一个跟踪点位的深度都可能动一格；
 * 3. 跳变门限只做「拒绝」，不做「换一个值」。
 */

#include <cmath>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "features/depth_sampling.h"

namespace sfc_slam::test {
namespace {

using features::DepthSampleOptions;
using features::sampleDepthMeters;

/// 造一张按行填充的米制深度图；负值表示深度洞（0 在真实数据里就是无效）。
cv::Mat depthFromRows(const std::vector<std::vector<float>>& rows) {
  cv::Mat depth(static_cast<int>(rows.size()), static_cast<int>(rows.front().size()), CV_32F);
  for (int r = 0; r < depth.rows; ++r) {
    for (int c = 0; c < depth.cols; ++c) {
      depth.at<float>(r, c) = rows[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)];
    }
  }
  return depth;
}

TEST(FeaturesDepthSampling, 半径为零时取最近格单像素) {
  const cv::Mat depth = depthFromRows({{1.0f, 2.0f}, {3.0f, 4.0f}});
  EXPECT_DOUBLE_EQ(*sampleDepthMeters(depth, Eigen::Vector2d(1.0, 0.0)), 2.0);
  EXPECT_DOUBLE_EQ(*sampleDepthMeters(depth, Eigen::Vector2d(1.4, 1.4)), 4.0);
  // 0.5 会四舍五入到下一格（lround 的语义），旧实现同样如此。
  EXPECT_DOUBLE_EQ(*sampleDepthMeters(depth, Eigen::Vector2d(0.6, 0.0)), 2.0);
}

TEST(FeaturesDepthSampling, 半径为零时不因邻域跳变而拒绝) {
  const cv::Mat depth = depthFromRows({{0.5f, 3.0f}});
  DepthSampleOptions options;
  options.discontinuityMeters = 0.3;
  // 单像素窗口的极差恒为 0，跳变门限对它没有意义，不该误杀。
  EXPECT_DOUBLE_EQ(*sampleDepthMeters(depth, Eigen::Vector2d(0.0, 0.0), options), 0.5);
}

TEST(FeaturesDepthSampling, 邻域中位数跳过深度洞) {
  const cv::Mat depth = depthFromRows({
      {0.0f, 1.00f, 0.0f},
      {1.01f, 0.00f, 1.02f},
      {0.0f, 0.0f, 0.0f},
  });
  DepthSampleOptions options;
  options.radiusPixels = 1;
  const std::optional<double> value = sampleDepthMeters(depth, Eigen::Vector2d(1.0, 1.0), options);
  ASSERT_TRUE(value.has_value());
  // 深度图存的是 float，1.01f 本身就有 1e-8 量级的表示误差，容差按 float 精度给。
  EXPECT_NEAR(*value, 1.01, 1e-6);
}

TEST(FeaturesDepthSampling, 偶数个样本取上中位以复现历史行为) {
  // 3x3 窗口里只有 4 个有效值，升序 1,2,3,4；上中位 = 第 2 个（0 基）= 3。
  const cv::Mat depth = depthFromRows({
      {1.0f, 2.0f, 0.0f},
      {3.0f, 4.0f, 0.0f},
      {0.0f, 0.0f, 0.0f},
  });
  DepthSampleOptions options;
  options.radiusPixels = 1;
  EXPECT_DOUBLE_EQ(*sampleDepthMeters(depth, Eigen::Vector2d(0.0, 0.0), options), 3.0);
}

TEST(FeaturesDepthSampling, 跳变门限把边缘混像素判为无效) {
  const cv::Mat depth = depthFromRows({
      {0.50f, 3.00f, 3.00f},
      {0.50f, 3.00f, 3.00f},
      {0.50f, 3.00f, 3.00f},
  });
  DepthSampleOptions options;
  options.radiusPixels = 1;
  options.discontinuityMeters = 0.3;
  // 窗口内极差 2.5 m 远超门限：这里取样点压在物体边界上，中位数没有物理意义。
  EXPECT_FALSE(sampleDepthMeters(depth, Eigen::Vector2d(0.0, 1.0), options).has_value());

  DepthSampleOptions relaxed = options;
  relaxed.discontinuityMeters = 3.0;
  EXPECT_TRUE(sampleDepthMeters(depth, Eigen::Vector2d(0.0, 1.0), relaxed).has_value());
}

TEST(FeaturesDepthSampling, 无效输入一律返回空) {
  const cv::Mat depth = depthFromRows({{1.0f}});
  EXPECT_FALSE(sampleDepthMeters(cv::Mat(), Eigen::Vector2d(0.0, 0.0)).has_value());
  EXPECT_FALSE(sampleDepthMeters(depth, Eigen::Vector2d(5.0, 5.0)).has_value());
  EXPECT_FALSE(sampleDepthMeters(depth, Eigen::Vector2d(-1.0, 0.0)).has_value());
  EXPECT_FALSE(sampleDepthMeters(depth, Eigen::Vector2d(std::nan(""), 0.0)).has_value());

  cv::Mat integerDepth(2, 2, CV_16U, cv::Scalar(5000));
  EXPECT_FALSE(sampleDepthMeters(integerDepth, Eigen::Vector2d(0.0, 0.0)).has_value());

  const cv::Mat holeOnly = depthFromRows({{0.0f, 0.0f}, {0.0f, 0.0f}});
  DepthSampleOptions options;
  options.radiusPixels = 1;
  EXPECT_FALSE(sampleDepthMeters(holeOnly, Eigen::Vector2d(0.0, 0.0), options).has_value());
}

}  // namespace
}  // namespace sfc_slam::test
