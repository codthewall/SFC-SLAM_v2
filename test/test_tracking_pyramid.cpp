/**
 * @file test_tracking_pyramid.cpp
 * @brief 金字塔两阶段匹配（P1-2）：粗匹配半径与层门、两路择优、平局规则。
 *
 * 为什么单独一个文件：`test_tracking_assignment.cpp` 测的是「谁和谁配对」的
 * 判据与分配，这一份测的是「在哪个范围内找配对」。两者失败时的排查方向不同
 * （前者是判据阈值，后者是半径与金字塔层），混在一起反而难定位（R-002）。
 */

#include <cstddef>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "tracking/projection_match.h"

#include "tracker_fixture.h"

namespace sfc_slam::test {
namespace {

using tracking::detail::MatchContext;
using tracking::detail::PyramidMatchContext;
using tracking::detail::RadiusMatch;

/// 造一行描述子：先取确定性的第 seed 个描述子，再按 bitFlips 翻转低位。
///
/// 翻转位数直接就是 Hamming 距离，因此测试里可以精确指定「差几位」，
/// 不依赖随机描述子碰巧接近。
cv::Mat flippedDescriptor(std::size_t seed, int bitFlips) {
  cv::Mat row = descriptorRow(seed);
  for (int bit = 0; bit < bitFlips; ++bit) {
    const int index = bit / 8;
    row.at<unsigned char>(0, index) ^= static_cast<unsigned char>(1u << (bit % 8));
  }
  return row;
}

/// 造一帧特征：像素、层号、描述子逐条给出（本文件要同时控制这三者）。
features::Features makeFeatures(const std::vector<Eigen::Vector2d>& pixels,
                                const std::vector<int>& levels,
                                const std::vector<cv::Mat>& descriptors) {
  features::Features features;
  features.keyPoints.reserve(pixels.size());
  for (std::size_t index = 0; index < pixels.size(); ++index) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = pixels[index];
    keyPoint.level = levels[index];
    features.keyPoints.push_back(keyPoint);
  }
  features.descriptors = cv::Mat(static_cast<int>(descriptors.size()), kDescriptorBytes, CV_8U);
  for (std::size_t index = 0; index < descriptors.size(); ++index) {
    descriptors[index].copyTo(features.descriptors.row(static_cast<int>(index)));
  }
  return features;
}

/// 单层上下文（半径按像素给出，内部存平方）。
MatchContext makeContext(const features::Features& features, double radiusPixels, int minLevel) {
  MatchContext context;
  context.features = &features;
  context.radiusSquared = radiusPixels * radiusPixels;
  context.maxDistance = 64;
  context.minLevel = minLevel;
  return context;
}

// ---------------------------------------------------------------------------
// 半径与层门
// ---------------------------------------------------------------------------

TEST(TrackingPyramid, 粗匹配半径放宽后能找回细匹配半径外的特征) {
  // 投影点 (100,100)；唯一候选在 (135,100)，距投影 35 像素：
  // 20 像素的细匹配半径内没有任何特征，40 像素的粗匹配半径内才有。
  const features::Features features =
      makeFeatures({{135.0, 100.0}}, {3}, {flippedDescriptor(0, 4)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/2);

  const std::optional<RadiusMatch> fineOnly = tracking::detail::findRadiusMatch(
      pyramid.fine, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  EXPECT_FALSE(fineOnly.has_value()) << "细匹配半径 20 像素内不该有候选";

  const std::optional<RadiusMatch> match = tracking::detail::findPyramidMatch(
      pyramid, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->index, 0u);
  EXPECT_EQ(match->bestDistance, 4);
}

TEST(TrackingPyramid, 层门把低层特征排除在粗匹配之外) {
  // 几何同上（35 像素外），但这个特征只在第 1 层：粗匹配要求第 2 层及以上，
  // 因此两路都不该认下它。这条断言保证「放大半径」不会顺手把低层的
  // 另一个角点当成最近邻。
  const features::Features features =
      makeFeatures({{135.0, 100.0}}, {1}, {flippedDescriptor(0, 4)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/2);

  EXPECT_FALSE(tracking::detail::findPyramidMatch(pyramid, descriptorRow(0),
                                                  Eigen::Vector2d(100.0, 100.0))
                   .has_value());
}

TEST(TrackingPyramid, 层门为0时粗匹配不筛层) {
  // 与上一条同样的几何与层号，只把粗匹配的层门设成 0（不筛层）：此时能认下，
  // 说明否决确实来自层门而不是半径。
  const features::Features features =
      makeFeatures({{135.0, 100.0}}, {1}, {flippedDescriptor(0, 4)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/0);

  const std::optional<RadiusMatch> match = tracking::detail::findPyramidMatch(
      pyramid, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->bestDistance, 4);
}

// ---------------------------------------------------------------------------
// 两路择优
// ---------------------------------------------------------------------------

TEST(TrackingPyramid, 细匹配有候选时不再动用粗匹配) {
  // 细匹配半径内有一个差 10 位的特征，粗匹配半径内另有一个差 2 位的：
  // 若按描述子距离择优会选后者，但粗匹配只做兜底——细匹配有候选就返回它。
  // 这条断言锁的是实测结论（见 findPyramidMatch 的注释：择优会把 ATE 拉坏）。
  const features::Features features =
      makeFeatures({{104.0, 100.0}, {132.0, 100.0}}, {0, 3},
                   {flippedDescriptor(0, 10), flippedDescriptor(0, 2)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/2);

  const std::optional<RadiusMatch> match = tracking::detail::findPyramidMatch(
      pyramid, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->index, 0u);
  EXPECT_EQ(match->bestDistance, 10);
}

TEST(TrackingPyramid, 细匹配与粗匹配都命中同一特征时结果一致) {
  // 投影点附近同时满足两个半径（距离 2 像素）：两路都会认下索引 0，
  // 返回的次近邻也应当来自同一层搜索，不会出现「合并出更小的距离」。
  const features::Features features =
      makeFeatures({{102.0, 100.0}}, {3}, {flippedDescriptor(0, 4)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/2);

  const std::optional<RadiusMatch> match = tracking::detail::findPyramidMatch(
      pyramid, descriptorRow(0), Eigen::Vector2d(100.0, 100.0));
  ASSERT_TRUE(match.has_value());
  EXPECT_EQ(match->index, 0u);
  EXPECT_EQ(match->bestDistance, 4);
}

TEST(TrackingPyramid, 两路都为空时返回空) {
  const features::Features features =
      makeFeatures({{400.0, 400.0}}, {3}, {flippedDescriptor(0, 4)});

  PyramidMatchContext pyramid;
  pyramid.fine = makeContext(features, 20.0, /*minLevel=*/0);
  pyramid.coarse = makeContext(features, 40.0, /*minLevel=*/2);

  EXPECT_FALSE(tracking::detail::findPyramidMatch(pyramid, descriptorRow(0),
                                                  Eigen::Vector2d(100.0, 100.0))
                   .has_value());
}

}  // namespace
}  // namespace sfc_slam::test
