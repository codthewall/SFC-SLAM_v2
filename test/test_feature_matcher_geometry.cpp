/**
 * @file test_feature_matcher_geometry.cpp
 * @brief P5 单元测试（几何校验）：`filterByFundamental` 的极线约束与 RANSAC 剔除。
 *
 * 与 `test_feature_matcher.cpp` 分开的理由：那边测「最近邻选得对不对」，这边测
 * 「选出来的匹配在几何上说不说得通」。一个用纯描述子构造数据，一个要造出满足
 * 单应/极线约束的像素坐标，失败时的排查方向完全不同。
 *
 * 数据构造全部确定（`feature_matcher_fixture.h`），不用随机数。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <vector>

#include "feature_matcher_fixture.h"
#include "features/feature_matcher.h"

namespace sfc_slam {
namespace {

using features::FeatureMatcher;
using features::Match;
using features::test::derivedDescriptors;
using features::test::makeConfig;
using features::test::makeFeatures;
using features::test::makeKeyPoint;

TEST(FeatureMatcherGeometry, FilterByFundamentalDropsInjectedOutliers) {
  // 用已知的相似变换生成几何一致的对应点（平面场景下满足极线约束），
  // 再注入明显错位的匹配，检验 RANSAC 能把它们剔掉。
  constexpr int kInlierCount = 40;
  constexpr double kScale = 1.05;
  constexpr double kShiftX = 12.0;
  constexpr double kShiftY = -7.0;

  features::Features query;
  features::Features train;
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

TEST(FeatureMatcherGeometry, FilterByFundamentalReturnsInputWhenFewerThanEightMatches) {
  features::Features query = makeFeatures(5);
  features::Features train = makeFeatures(5);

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

TEST(FeatureMatcherGeometry, FilterByFundamentalToleratesNullMaskPointer) {
  features::Features query = makeFeatures(12);
  features::Features train = makeFeatures(12);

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

TEST(FeatureMatcherGeometry, FilterByFundamentalRejectsOutOfRangeIndices) {
  // 越界索引属于上游 bug：返回空，不能顺着野索引读像素。
  features::Features query = makeFeatures(10);
  features::Features train = makeFeatures(10);

  std::vector<Match> matches;
  for (int i = 0; i < 9; ++i) {
    matches.push_back(Match{i, i, 0});
  }
  matches.push_back(Match{0, 999, 0});

  const FeatureMatcher matcher(makeConfig());
  std::vector<unsigned char> mask;
  EXPECT_TRUE(matcher.filterByFundamental(matches, query, train, &mask).empty());
}

}  // namespace
}  // namespace sfc_slam
