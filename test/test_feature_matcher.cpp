#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <vector>

#include "features/feature_matcher.h"
#include "features/orb_extractor.h"

namespace sfc_slam::features {
namespace {

constexpr int kDescriptorBytes = OrbExtractor::kDescriptorBytes;

FeatureMatcherConfig makeConfig() {
  FeatureMatcherConfig config;
  config.nnRatio = 0.7;
  config.maxHammingDistance = 64;
  config.ransacThreshold = 3.0;
  config.ransacMaxIterations = 2000;
  config.ransacConfidence = 0.99;
  config.crossCheck = true;
  return config;
}

KeyPoint makeKeyPoint(double x, double y) {
  KeyPoint keyPoint;
  keyPoint.pixel = Pixel(x, y);
  keyPoint.level = 0;
  keyPoint.scale = 1.0;
  keyPoint.bearing = Eigen::Vector3d(0.0, 0.0, 1.0);
  return keyPoint;
}

/// 全部为 0x00 的描述子：任意两行之间距离为 0。
cv::Mat zeroDescriptors(int count) {
  return cv::Mat::zeros(count, kDescriptorBytes, CV_8U);
}

/// 与全零描述子距离恰好为 bitCount 的描述子（把低 bitCount 位置 1）。
std::array<unsigned char, kDescriptorBytes> descriptorWithBits(int bitCount) {
  std::array<unsigned char, kDescriptorBytes> bytes{};
  for (int bit = 0; bit < bitCount; ++bit) {
    bytes[static_cast<std::size_t>(bit / 8)] |= static_cast<unsigned char>(1u << (bit % 8));
  }
  return bytes;
}

/// 一行全 0x00，一行低 bits 位置 1 的两行描述子矩阵。
cv::Mat twoRowDescriptors(int secondRowBits) {
  cv::Mat descriptors = zeroDescriptors(2);
  const auto bytes = descriptorWithBits(secondRowBits);
  for (int column = 0; column < kDescriptorBytes; ++column) {
    descriptors.at<unsigned char>(1, column) = bytes[static_cast<std::size_t>(column)];
  }
  return descriptors;
}

/// 单行描述子，低 bits 位置 1。
cv::Mat singleRowDescriptors(int bits) {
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
cv::Mat derivedDescriptors(int count) {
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
Features makeFeatures(int count, double offset = 0.0) {
  Features features;
  features.descriptors = derivedDescriptors(count);
  features.keyPoints.reserve(static_cast<std::size_t>(count));
  for (int row = 0; row < count; ++row) {
    features.keyPoints.push_back(makeKeyPoint(offset + static_cast<double>(row % 40) * 8.0,
                                             offset + static_cast<double>(row / 40) * 8.0));
  }
  return features;
}

}  // namespace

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
  const Features features = makeFeatures(60);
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
  const Features query = makeFeatures(50);
  const Features straight = makeFeatures(50, /*offset=*/15.0);

  Features reversed;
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
  const Features features = makeFeatures(10);
  EXPECT_TRUE(matcher.match({}, features).empty());
  EXPECT_TRUE(matcher.match(features, {}).empty());
  EXPECT_TRUE(matcher.match({}, {}).empty());

  // 描述子行数与关键点数不一致属于上游 bug：返回空，不能越界读取。
  Features broken = makeFeatures(20);
  broken.keyPoints.resize(10);
  EXPECT_TRUE(matcher.match(broken, broken).empty());

  // 描述子类型不是 CV_8U：ORB 描述子只能是 8 位。
  Features wrongType = makeFeatures(10);
  wrongType.descriptors.convertTo(wrongType.descriptors, CV_32F);
  EXPECT_TRUE(matcher.match(wrongType, wrongType).empty());

  // 两帧描述子字节数不同（比如 ORB 32 字节 vs 64 字节描述子）无法比较。
  Features otherWidth = makeFeatures(10);
  otherWidth.descriptors = cv::Mat::zeros(10, kDescriptorBytes * 2, CV_8U);
  EXPECT_TRUE(matcher.match(features, otherWidth).empty());
}

// ---------- ratio test ----------

TEST(FeatureMatcher, RatioTestRejectsExactTie) {
  // 训练集两行描述子完全相同，查询描述子与二者距离都是 0：
  // 两个候选无优劣之分，ratio = 1.0 必须拒绝，否则匹配方向随机。
  Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  Features train;
  train.descriptors = twoRowDescriptors(/*secondRowBits=*/0);
  train.keyPoints = {makeKeyPoint(11.0, 10.0), makeKeyPoint(12.0, 10.0)};

  const FeatureMatcher matcher(makeConfig());
  EXPECT_TRUE(matcher.match(query, train).empty());
}

TEST(FeatureMatcher, RatioTestKeepsClearWinner) {
  // 对照：最优距离 0、次优距离 8，0 < 0.7×8 成立，应保留。
  Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  Features train;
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
  Features query;
  query.descriptors = singleRowDescriptors(/*bits=*/8);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  Features train;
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
  Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  Features train;
  train.descriptors = cv::Mat(1, kDescriptorBytes, CV_8U, cv::Scalar(0xFF));
  train.keyPoints = {makeKeyPoint(10.0, 10.0)};

  const FeatureMatcher matcher(makeConfig());
  EXPECT_TRUE(matcher.match(query, train).empty());
}

TEST(FeatureMatcher, WithoutDistanceLimitSamePairStillMatches) {
  // 对照组：同一对描述子，把上限放大到 300 就能匹配上，距离应为 256。
  Features query;
  query.descriptors = zeroDescriptors(1);
  query.keyPoints = {makeKeyPoint(10.0, 10.0)};

  Features train;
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
  Features reversed;
  reversed.descriptors = derivedDescriptors(3);
  reversed.keyPoints = {makeKeyPoint(10.0, 10.0), makeKeyPoint(80.0, 10.0),
                        makeKeyPoint(150.0, 10.0)};

  Features train;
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

// ---------- 基础矩阵校验 ----------

TEST(FeatureMatcher, FilterByFundamentalDropsInjectedOutliers) {
  // 用已知的相似变换生成几何一致的对应点（平面场景下满足极线约束），
  // 再注入明显错位的匹配，检验 RANSAC 能把它们剔掉。
  constexpr int kInlierCount = 40;
  constexpr double kScale = 1.05;
  constexpr double kShiftX = 12.0;
  constexpr double kShiftY = -7.0;

  Features query;
  Features train;
  query.descriptors = derivedDescriptors(kInlierCount);
  train.descriptors = derivedDescriptors(kInlierCount);
  query.keyPoints.reserve(kInlierCount);
  train.keyPoints.reserve(kInlierCount);

  for (int row = 0; row < kInlierCount; ++row) {
    const double x = 40.0 + static_cast<double>((row * 53) % 560);
    const double y = 40.0 + static_cast<double>((row * 97) % 400);
    query.keyPoints.push_back(makeKeyPoint(x, y));
    train.keyPoints.push_back(makeKeyPoint(x * kScale + kShiftX, y * kScale + kShiftY));
  }

  const FeatureMatcher matcher(makeConfig());
  std::vector<Match> matches = matcher.match(query, train);
  ASSERT_EQ(matches.size(), std::size_t{kInlierCount});

  // 注入 10 个几何上不可能的匹配：把索引打乱配对到远处的点。
  for (int k = 0; k < 10; ++k) {
    Match bogus;
    bogus.queryIndex = k;
    bogus.trainIndex = kInlierCount - 1 - k * 3;  // 与查询点毫无几何关系
    bogus.distance = 0;
    matches.push_back(bogus);
  }
  const std::size_t total = matches.size();

  std::vector<unsigned char> mask;
  const std::vector<Match> inliers = matcher.filterByFundamental(matches, query, train, &mask);

  ASSERT_EQ(mask.size(), total);
  // 绝大多数真实对应应被保留。
  EXPECT_GT(inliers.size(), total / 2);
  // 注入的错误匹配不应被全盘接受（允许 RANSAC 偶发误留 1~2 个）。
  EXPECT_LT(inliers.size(), total);

  // mask 与返回值必须一致。
  std::size_t maskInlierCount = 0;
  for (unsigned char flag : mask) {
    if (flag != 0) {
      ++maskInlierCount;
    }
  }
  EXPECT_EQ(maskInlierCount, inliers.size());
}

TEST(FeatureMatcher, FilterByFundamentalReturnsInputWhenFewerThanEightMatches) {
  Features query = makeFeatures(5);
  Features train = makeFeatures(5);

  std::vector<Match> matches;
  for (int i = 0; i < 5; ++i) {
    matches.push_back(Match{i, i, 0});
  }

  const FeatureMatcher matcher(makeConfig());
  std::vector<unsigned char> mask;
  const std::vector<Match> result = matcher.filterByFundamental(matches, query, train, &mask);

  // 少于 8 个点无法求解基础矩阵：原样返回，且不产出 mask。
  EXPECT_EQ(result.size(), std::size_t{5});
  EXPECT_TRUE(mask.empty());
}

TEST(FeatureMatcher, FilterByFundamentalToleratesNullMaskPointer) {
  Features query = makeFeatures(12);
  Features train = makeFeatures(12);

  std::vector<Match> matches;
  for (int i = 0; i < 12; ++i) {
    matches.push_back(Match{i, i, 0});
  }

  const FeatureMatcher matcher(makeConfig());
  EXPECT_NO_THROW({
    const std::vector<Match> result = matcher.filterByFundamental(matches, query, train, nullptr);
    static_cast<void>(result);
  });
}

TEST(FeatureMatcher, FilterByFundamentalRejectsOutOfRangeIndices) {
  // 越界索引属于上游 bug：返回空，不能顺着野索引读像素。
  Features query = makeFeatures(10);
  Features train = makeFeatures(10);

  std::vector<Match> matches;
  for (int i = 0; i < 9; ++i) {
    matches.push_back(Match{i, i, 0});
  }
  matches.push_back(Match{0, 999, 0});

  const FeatureMatcher matcher(makeConfig());
  std::vector<unsigned char> mask;
  EXPECT_TRUE(matcher.filterByFundamental(matches, query, train, &mask).empty());
}

}  // namespace sfc_slam::features
