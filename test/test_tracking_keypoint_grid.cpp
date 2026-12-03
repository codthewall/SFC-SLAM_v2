/**
 * @file test_tracking_keypoint_grid.cpp
 * @brief `KeypointGrid` 与线性扫描的等价性：网格只许加速，不许改变匹配结果。
 *
 * 为什么这类测试比「网格查询到的邻居数对不对」更重要：F3 的验收硬约束是
 * 「加了索引之后轨迹逐字节一致」。等价性一旦破掉，ATE 可能只动几毫米，肉眼
 * 看不出来，但每一帧的对应都可能换了特征——这类回归最难定位，必须在单测里
 * 用构造数据把它锁死。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "features/feature_extractor.h"
#include "tracking/keypoint_grid.h"
#include "tracking/projection_match.h"
#include "tracking/tracker.h"

namespace sfc_slam::tracking::detail {
namespace {

/// 造一份特征：像素按给定网格散布，第 i 个描述子 = 第 i 行全 (i+1)。
[[nodiscard]] features::Features makeFeatures(int columns, int rows, double step,
                                              int levels = 1) {
  features::Features out;
  out.descriptors = cv::Mat(columns * rows, 32, CV_8U);
  for (int index = 0; index < columns * rows; ++index) {
    features::KeyPoint keyPoint;
    keyPoint.pixel = Eigen::Vector2d(static_cast<double>(index % columns) * step,
                                     static_cast<double>(index / columns) * step);
    keyPoint.level = levels > 1 ? index % levels : 0;
    keyPoint.scale = 1.0;
    out.keyPoints.push_back(keyPoint);
    out.descriptors.row(index).setTo(cv::Scalar(static_cast<unsigned char>(index + 1)));
  }
  return out;
}

[[nodiscard]] MatchContext makeContext(const features::Features& features,
                                       const KeypointGrid* grid, double radius, int minLevel) {
  MatchContext context;
  context.features = &features;
  context.radiusSquared = radius * radius;
  context.minLevel = minLevel;
  context.grid = grid;
  return context;
}

TEST(KeypointGridTest, 网格与线性扫描给出相同的最近邻与次近邻) {
  const features::Features features = makeFeatures(40, 30, 16.0, 3);
  const KeypointGrid grid(features.keyPoints, 20.0);
  const cv::Mat reference = cv::Mat::zeros(1, 32, CV_8U);

  int compared = 0;
  for (int y = 0; y < 480; y += 7) {
    for (int x = 0; x < 640; x += 11) {
      const Eigen::Vector2d projected(static_cast<double>(x), static_cast<double>(y));
      for (const int minLevel : {0, 1, 2}) {
        const std::optional<RadiusMatch> linear = findRadiusMatch(
            makeContext(features, nullptr, 20.0, minLevel), reference, projected);
        const std::optional<RadiusMatch> indexed =
            findRadiusMatch(makeContext(features, &grid, 20.0, minLevel), reference, projected);
        ASSERT_EQ(linear.has_value(), indexed.has_value());
        if (linear.has_value()) {
          EXPECT_EQ(linear->index, indexed->index);
          EXPECT_EQ(linear->bestDistance, indexed->bestDistance);
          EXPECT_EQ(linear->secondDistance, indexed->secondDistance);
        }
        ++compared;
      }
    }
  }
  EXPECT_GT(compared, 0);
}

TEST(KeypointGridTest, 等距候选时取下标更小的那个) {
  // 两个像素完全对称的特征、描述子完全相同：最近邻不再唯一，唯一能确定的行为
  // 是「取下标更小者」——这正是线性扫描（升序）的既有行为，也是网格路径必须
  // 复刻的行为，否则索引一换最近邻就换人。
  features::Features features = makeFeatures(2, 1, 10.0);
  const Eigen::Vector2d projected(5.0, 0.0);
  const KeypointGrid grid(features.keyPoints, 20.0);
  const cv::Mat reference = cv::Mat::zeros(1, 32, CV_8U);

  const std::optional<RadiusMatch> indexed =
      findRadiusMatch(makeContext(features, &grid, 20.0, 0), reference, projected);
  ASSERT_TRUE(indexed.has_value());
  EXPECT_EQ(indexed->index, 0U);
  EXPECT_EQ(indexed->secondDistance, indexed->bestDistance);
}

TEST(KeypointGridTest, 空关键点时不返回匹配) {
  features::Features features;
  const KeypointGrid grid(features.keyPoints, 20.0);
  EXPECT_TRUE(grid.empty());
  const cv::Mat reference = cv::Mat::zeros(1, 32, CV_8U);
  const std::optional<RadiusMatch> match =
      findRadiusMatch(makeContext(features, &grid, 20.0, 0), reference, Eigen::Vector2d::Zero());
  EXPECT_FALSE(match.has_value());
}

TEST(KeypointGridTest, 网格边长必须为正) {
  const features::Features features = makeFeatures(4, 4, 8.0);
  EXPECT_THROW((KeypointGrid{features.keyPoints, 0.0}), std::invalid_argument);
  EXPECT_THROW((KeypointGrid{features.keyPoints, -1.0}), std::invalid_argument);
}

TEST(KeypointGridTest, 落在图外的查询点不会越界) {
  const features::Features features = makeFeatures(4, 4, 8.0);
  const KeypointGrid grid(features.keyPoints, 20.0);
  const cv::Mat reference = cv::Mat::zeros(1, 32, CV_8U);
  for (const Eigen::Vector2d& outside :
       {Eigen::Vector2d(-500.0, -500.0), Eigen::Vector2d(5000.0, 5000.0)}) {
    const std::optional<RadiusMatch> match =
        findRadiusMatch(makeContext(features, &grid, 20.0, 0), reference, outside);
    EXPECT_FALSE(match.has_value());
  }
}

}  // namespace
}  // namespace sfc_slam::tracking::detail
