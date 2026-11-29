/**
 * @file test_feature_matcher.cpp
 * @brief P5 单元测试（匹配核心）：配置校验、最近邻 + ratio test、距离上限、双向交叉检验。
 *
 * 这一份只管「哪些描述子对上」；极线约束（`filterByFundamental`）的用例在
 * `test_feature_matcher_geometry.cpp`。分开的理由是失败含义完全不同：
 * 这里的断言坏了说明匹配判据错了，那边的断言坏了说明几何约束或 RANSAC 错了。
 *
 * 数据全部由 `feature_matcher_fixture.h` 确定性构造，不用随机数。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <vector>

#include "feature_matcher_fixture.h"
#include "features/feature_matcher.h"

namespace sfc_slam {
namespace {

using features::FeatureMatcher;
using features::FeatureMatcherConfig;
using features::Match;
using features::test::derivedDescriptors;
using features::test::descriptorWithBits;
using features::test::kDescriptorBytes;
using features::test::makeConfig;
using features::test::makeFeatures;
using features::test::makeKeyPoint;
using features::test::singleRowDescriptors;
using features::test::twoRowDescriptors;
using features::test::zeroDescriptors;

// ---------- 配置校验 ----------

TEST(FeatureMatcher, RejectsInvalidConfig) {
  // 注意用花括号构造：EXPECT_THROW(FeatureMatcher(cfg), ...) 里的
  // `FeatureMatcher(cfg)` 会被当成变量声明（most vexing parse），要求默认构造函数。
  FeatureMatcherConfig zeroRatio = makeConfig();
  zeroRatio.nnRatio = 0.0;
  EXPECT_THROW(FeatureMatcher{zeroRatio}, std::invalid_argument);

  FeatureMatcherConfig tooLargeRatio = makeConfig();
  tooLargeRatio.nnRatio = 1.5;
  EXPECT_THROW(FeatureMatcher{tooLargeRatio}, std::invalid_argument);

  FeatureMatcherConfig negativeDistance = makeConfig();
  negativeDistance.maxHammingDistance = -1;
  EXPECT_THROW(FeatureMatcher{negativeDistance}, std::invalid_argument);

  FeatureMatcherConfig zeroIterations = makeConfig();
  zeroIterations.ransacMaxIterations = 0;
  EXPECT_THROW(FeatureMatcher{zeroIterations}, std::invalid_argument);
}

TEST(FeatureMatcher, AcceptsExplicitRatioOfOne) {
  // nnRatio = 1.0 是合法配置（ratio test 退化为「严格优于次优」），不能当非法值拒绝。
  FeatureMatcherConfig config = makeConfig();
  config.nnRatio = 1.0;
  EXPECT_NO_THROW(FeatureMatcher{config});
}

// ---------- 基本匹配 ----------

TEST(FeatureMatcher, MatchesIdenticalFeatureSetsPerfectly) {
  const features::Features features = makeFeatures(60);
  const FeatureMatcher matcher(makeConfig());

  const std::vector<Match> matches = matcher.match(features, features);
  // 同一组特征自匹配：每个描述子的最近邻就是自己，距离 0。
  EXPECT_EQ(matches.size(), features.size());
  for (const Match& match : matches) {
    EXPECT_EQ(match.queryIndex, match.trainIndex);
    EXPECT_EQ(match.distance, 0);
  }
}

TEST(FeatureMatcher, MatchesReorderedSetByContent) {
  // 训练集描述子内容与查询集一一对应，但物理顺序整体逆序、像素整体平移。
  const features::Features query = makeFeatures(50);
  const features::Features straight = makeFeatures(50, /*offset=*/15.0);

  features::Features reversed;
  reversed.descriptors = cv::Mat(static_cast<int>(straight.size()), kDescriptorBytes, CV_8U);
  reversed.keyPoints.resize(straight.size());
  const int count = static_cast<int>(straight.size());
  for (int row = 0; row < count; ++row) {
    const int source = count - 1 - row;
    straight.descriptors.row(source).copyTo(reversed.descriptors.row(row));
    reversed.keyPoints[static_cast<std::size_t>(row)] =
        straight.keyPoints[static_cast<std::size_t>(source)];
  }

  const FeatureMatcher matcher(makeConfig());
  const std::vector<Match> matches = matcher.match(query, reversed);

  ASSERT_EQ(matches.size(), query.size());
  for (const Match& match : matches) {
    EXPECT_EQ(match.distance, 0);
    // 内容对应的那一行在逆序表中位于 count-1-queryIndex。
    EXPECT_EQ(match.trainIndex, count - 1 - match.queryIndex);
  }
}

TEST(FeatureMatcher, ReturnsEmptyForEmptyOrIncompatibleInput) {
  const FeatureMatcher matcher(makeConfig());
  const features::Features features = makeFeatures(10);
  EXPECT_TRUE(matcher.match({}, features).empty());
  EXPECT_TRUE(matcher.match(features, {}).empty());
  EXPECT_TRUE(matcher.match({}, {}).empty());

  // 描述子行数与关键点数不一致属于上游 bug：返回空，不能越界读取。
  features::Features broken = makeFeatures(20);
  broken.keyPoints.resize(10);
  EXPECT_TRUE(matcher.match(broken, broken).empty());

  // 描述子类型不是 CV_8U：ORB 描述子只能是 8 位。
  features::Features wrongType = makeFeatures(10);
  wrongType.descriptors.convertTo(wrongType.descriptors, CV_32F);
  EXPECT_TRUE(matcher.match(wrongType, wrongType).empty());

  // 两帧描述子字节数不同（比如 ORB 32 字节 vs 64 字节描述子）无法比较。
  features::Features otherWidth = makeFeatures(10);
  otherWidth.descriptors = cv::Mat::zeros(10, kDescriptorBytes * 2, CV_8U);
  EXPECT_TRUE(matcher.match(features, otherWidth).empty());
}

// ---------- ratio test ----------

TEST(FeatureMatcher, RatioTestRejectsExactTie) {
  // 训练集两行描述子完全相同，查询描述子与二者距离都是 0：
  // 两个候选无优劣之分，ratio = 1.0 必须拒绝，否则匹配方向随机。
  features::Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  features::Features train;
  train.descriptors = twoRowDescriptors(/*secondRowBits=*/0);
  train.keyPoints = {makeKeyPoint(11.0, 10.0), makeKeyPoint(12.0, 10.0)};

  const FeatureMatcher matcher(makeConfig());
  EXPECT_TRUE(matcher.match(query, train).empty());
}

TEST(FeatureMatcher, RatioTestKeepsClearWinner) {
  // 对照：最优距离 0、次优距离 8，0 < 0.7×8 成立，应保留。
  features::Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  features::Features train;
  train.descriptors = twoRowDescriptors(/*secondRowBits=*/8);
  train.keyPoints = {makeKeyPoint(11.0, 10.0), makeKeyPoint(30.0, 10.0)};

  const FeatureMatcher matcher(makeConfig());
  const std::vector<Match> matches = matcher.match(query, train);
  ASSERT_EQ(matches.size(), std::size_t{1});
  EXPECT_EQ(matches.front().trainIndex, 0);
  EXPECT_EQ(matches.front().distance, 0);
}

TEST(FeatureMatcher, RatioTestRejectsWhenBestIsCloseToSecond) {
  // 最优距离 8、次优距离 10：8 < 0.7×10 = 7 不成立，必须拒绝。
  features::Features query;
  query.descriptors = singleRowDescriptors(/*bits=*/8);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  features::Features train;
  train.descriptors = cv::Mat(2, kDescriptorBytes, CV_8U);
  const auto bestBytes = descriptorWithBits(0);   // 与查询差 8 位
  const auto secondBytes = descriptorWithBits(2); // 与查询差 10 位
  for (int column = 0; column < kDescriptorBytes; ++column) {
    const auto index = static_cast<std::size_t>(column);
    train.descriptors.at<unsigned char>(0, column) = bestBytes[index];
    train.descriptors.at<unsigned char>(1, column) = secondBytes[index];
  }
  train.keyPoints = {makeKeyPoint(11.0, 10.0), makeKeyPoint(12.0, 11.0)};

  const FeatureMatcher matcher(makeConfig());
  EXPECT_TRUE(matcher.match(query, train).empty());
}

// ---------- 绝对距离上限 ----------

TEST(FeatureMatcher, MaxHammingDistanceRejectsDissimilarDescriptors) {
  // 查询全 0、训练全 1：Hamming 距离 256，远超上限 64。
  // 训练集只放一行，确保「没有次优候选」，拒绝只能来自距离上限。
  features::Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  features::Features train;
  train.descriptors = cv::Mat(1, kDescriptorBytes, CV_8U, cv::Scalar(0xFF));
  train.keyPoints = {makeKeyPoint(10.0, 10.0)};

  const FeatureMatcher matcher(makeConfig());
  EXPECT_TRUE(matcher.match(query, train).empty());
}

TEST(FeatureMatcher, WithoutDistanceLimitSamePairStillMatches) {
  // 对照组：同一对描述子，把上限放大到 300 就能匹配上，距离应为 256。
  features::Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  features::Features train;
  train.descriptors = cv::Mat(1, kDescriptorBytes, CV_8U, cv::Scalar(0xFF));
  train.keyPoints = {makeKeyPoint(10.0, 10.0)};

  FeatureMatcherConfig config = makeConfig();
  config.maxHammingDistance = 300;
  const FeatureMatcher matcher(config);

  const std::vector<Match> matches = matcher.match(query, train);
  ASSERT_EQ(matches.size(), std::size_t{1});
  EXPECT_EQ(matches.front().distance, 256);
}

// ---------- 双向交叉检验 ----------

TEST(FeatureMatcher, CrossCheckRejectsOneSidedMatches) {
  // 3 个查询点对一个训练点：只有距离为 0 的那一行该保留，
  // 另外两行虽然「最近邻」也指向同一个训练点，但反向最优不是它们。
  features::Features reversed;
  reversed.descriptors = derivedDescriptors(3);
  reversed.keyPoints = {makeKeyPoint(10.0, 10.0), makeKeyPoint(80.0, 10.0),
                        makeKeyPoint(150.0, 10.0)};

  features::Features train;
  train.descriptors = reversed.descriptors.row(0).clone();
  train.keyPoints = {makeKeyPoint(12.0, 11.0)};

  FeatureMatcherConfig dualConfig = makeConfig();
  dualConfig.nnRatio = 1.0;
  dualConfig.maxHammingDistance = 0;
  dualConfig.crossCheck = true;
  const FeatureMatcher dual(dualConfig);
  const std::vector<Match> dualMatches = dual.match(reversed, train);
  ASSERT_EQ(dualMatches.size(), std::size_t{1});
  EXPECT_EQ(dualMatches.front().queryIndex, 0);
  EXPECT_EQ(dualMatches.front().distance, 0);

  // 关掉交叉检验后三行都自称匹配到同一个训练点：这正是它要拦的情况。
  FeatureMatcherConfig singleConfig = dualConfig;
  singleConfig.crossCheck = false;
  const FeatureMatcher single(singleConfig);
  EXPECT_EQ(single.match(reversed, train).size(), std::size_t{3});
}

}  // namespace
}  // namespace sfc_slam
