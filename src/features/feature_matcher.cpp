#include "features/feature_matcher.h"

#include <algorithm>
#include <array>
#include <bit>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>
#include <string>

namespace sfc_slam::features {

namespace {

/// 无效距离哨兵，表示「还没找到」。
constexpr int kInvalidDistance = std::numeric_limits<int>::max();

void validateConfig(const FeatureMatcherConfig& config) {
  if (!(config.nnRatio > 0.0) || config.nnRatio > 1.0) {
    throw std::invalid_argument("FeatureMatcher: nnRatio 必须在 (0, 1]，当前 " +
                                std::to_string(config.nnRatio));
  }
  if (config.maxHammingDistance < 0) {
    throw std::invalid_argument("FeatureMatcher: maxHammingDistance 不能为负，当前 " +
                                std::to_string(config.maxHammingDistance));
  }
  if (!(config.ransacThreshold > 0.0)) {
    throw std::invalid_argument("FeatureMatcher: ransacThreshold 必须为正，当前 " +
                                std::to_string(config.ransacThreshold));
  }
  if (config.ransacMaxIterations <= 0) {
    throw std::invalid_argument("FeatureMatcher: ransacMaxIterations 必须为正，当前 " +
                                std::to_string(config.ransacMaxIterations));
  }
}

/**
 * @brief 两组特征是否可匹配：行数等于点数、列数一致、类型为 8 位无符号。
 *
 * 描述子字节数从数据本身取（descriptors.cols），不写死 ORB 的 32 字节 ——
 * 换成 64 字节的 BEBLID 或自定义描述子时这里不用改。
 */
bool compatible(const Features& query, const Features& train) {
  if (query.empty() || train.empty()) {
    return false;
  }
  if (query.descriptors.type() != CV_8U || train.descriptors.type() != CV_8U) {
    return false;
  }
  if (query.descriptors.cols <= 0 || query.descriptors.cols != train.descriptors.cols) {
    return false;
  }
  return query.descriptors.rows == static_cast<int>(query.size()) &&
         train.descriptors.rows == static_cast<int>(train.size());
}

/**
 * @brief 计算两个二进制描述子的 Hamming 距离。
 *
 * 用 std::popcount 而不是 cv::norm(NORM_HAMMING)：后者要为每对匹配构造 Mat，
 * 在 1e6 次比较的规模下分配开销远大于计算本身。
 * 用 C++20 的 std::popcount 而非 MSVC 专有的 __popcnt，保持跨平台。
 */
int hammingDistance(const unsigned char* lhs, const unsigned char* rhs, int byteCount) {
  int distance = 0;
  for (int byte = 0; byte < byteCount; ++byte) {
    distance += std::popcount(static_cast<unsigned int>(
        static_cast<unsigned char>(lhs[byte] ^ rhs[byte])));
  }
  return distance;
}

/**
 * @brief 每个查询描述子的最优候选。
 *
 * 距离与索引必须一起记住：只存距离的话，后面还得再扫一遍全程才能拿回索引，
 * 白做一遍 O(n²)。这是第一版实现里踩过的坑。
 */
struct BestCandidate {
  int distance = kInvalidDistance;
  int index = -1;
};

/// 为每个查询描述子在训练集中找最优两个候选（最近邻 + 次近邻）。
std::vector<std::array<BestCandidate, 2>> findBestTwo(const Features& query,
                                                      const Features& train) {
  const int byteCount = query.descriptors.cols;
  std::vector<std::array<BestCandidate, 2>> bestTwo(query.size());

  for (std::size_t queryRow = 0; queryRow < query.size(); ++queryRow) {
    const unsigned char* queryDescriptor =
        query.descriptors.ptr<unsigned char>(static_cast<int>(queryRow));
    std::array<BestCandidate, 2>& slot = bestTwo[queryRow];

    for (std::size_t trainRow = 0; trainRow < train.size(); ++trainRow) {
      const unsigned char* trainDescriptor =
          train.descriptors.ptr<unsigned char>(static_cast<int>(trainRow));
      const int distance = hammingDistance(queryDescriptor, trainDescriptor, byteCount);
      const auto index = static_cast<int>(trainRow);

      if (distance < slot[0].distance) {
        slot[1] = slot[0];
        slot[0] = BestCandidate{distance, index};
      } else if (distance < slot[1].distance) {
        slot[1] = BestCandidate{distance, index};
      }
    }
  }
  return bestTwo;
}

/**
 * @brief 训练集每个描述子在查询集中的最优索引，用于双向交叉检验。
 *
 * 用反向映射表而不是再算一遍 findBestTwo：交叉检验只需要「训练行 r 的最优
 * 查询行是不是 q」，一张 O(train) 的反向表就够了。
 */
std::vector<int> findReverseBest(const Features& query, const Features& train) {
  const int byteCount = query.descriptors.cols;
  std::vector<int> reverseBest(train.size(), -1);
  std::vector<int> reverseDistance(train.size(), kInvalidDistance);

  for (std::size_t queryRow = 0; queryRow < query.size(); ++queryRow) {
    const unsigned char* queryDescriptor =
        query.descriptors.ptr<unsigned char>(static_cast<int>(queryRow));

    for (std::size_t trainRow = 0; trainRow < train.size(); ++trainRow) {
      const unsigned char* trainDescriptor =
          train.descriptors.ptr<unsigned char>(static_cast<int>(trainRow));
      const int distance = hammingDistance(queryDescriptor, trainDescriptor, byteCount);
      if (distance < reverseDistance[trainRow]) {
        reverseDistance[trainRow] = distance;
        reverseBest[trainRow] = static_cast<int>(queryRow);
      }
    }
  }
  return reverseBest;
}

}  // namespace

FeatureMatcher::FeatureMatcher(FeatureMatcherConfig config) : mConfig(config) {
  validateConfig(mConfig);
}

std::vector<Match> FeatureMatcher::match(const Features& query, const Features& train) const {
  if (!compatible(query, train)) {
    return {};
  }

  const std::vector<std::array<BestCandidate, 2>> bestTwo = findBestTwo(query, train);

  std::vector<int> reverseBest;
  if (mConfig.crossCheck) {
    reverseBest = findReverseBest(query, train);
  }

  std::vector<Match> matches;
  matches.reserve(query.size());

  for (std::size_t queryRow = 0; queryRow < query.size(); ++queryRow) {
    const BestCandidate& best = bestTwo[queryRow][0];
    const BestCandidate& second = bestTwo[queryRow][1];

    if (best.index < 0) {
      continue;
    }
    if (mConfig.maxHammingDistance > 0 && best.distance > mConfig.maxHammingDistance) {
      continue;
    }
    // ratio test：次优距离必须明显大于最优距离。两者接近说明该描述子在训练集里
    // 有多处同样相似的位置（重复纹理），匹配方向不可信。
    //
    // 判据取严格形式「最优 >= nnRatio × 次优 即拒绝」，与 ORB-SLAM2 的
    // `bestDist1 < nnratio * bestDist2` 一致。严格性只在「最优与次优完全相等」
    // 时与宽松形式不同：那时 ratio 是 0/0，无优劣可分，必须拒绝。
    if (second.index >= 0 && static_cast<double>(best.distance) >=
                                 mConfig.nnRatio * static_cast<double>(second.distance)) {
      continue;
    }
    if (mConfig.crossCheck &&
        reverseBest[static_cast<std::size_t>(best.index)] != static_cast<int>(queryRow)) {
      continue;
    }

    Match match;
    match.queryIndex = static_cast<int>(queryRow);
    match.trainIndex = best.index;
    match.distance = best.distance;
    matches.push_back(match);
  }

  return matches;
}

std::vector<Match> FeatureMatcher::filterByFundamental(const std::vector<Match>& matches,
                                                       const Features& query,
                                                       const Features& train,
                                                       std::vector<unsigned char>* inlierMask) const {
  if (inlierMask != nullptr) {
    inlierMask->clear();
  }
  if (matches.size() < 8) {
    return matches;  // 少于 8 个匹配无法求解基础矩阵，原样返回
  }

  std::vector<cv::Point2f> queryPoints;
  std::vector<cv::Point2f> trainPoints;
  queryPoints.reserve(matches.size());
  trainPoints.reserve(matches.size());

  for (const Match& match : matches) {
    if (match.queryIndex < 0 || match.trainIndex < 0 ||
        static_cast<std::size_t>(match.queryIndex) >= query.size() ||
        static_cast<std::size_t>(match.trainIndex) >= train.size()) {
      return {};  // 索引越界属于上游 bug，返回空而不是读到别处内存
    }
    const Pixel& queryPixel = query.keyPoints[static_cast<std::size_t>(match.queryIndex)].pixel;
    const Pixel& trainPixel = train.keyPoints[static_cast<std::size_t>(match.trainIndex)].pixel;
    queryPoints.emplace_back(static_cast<float>(queryPixel.x()), static_cast<float>(queryPixel.y()));
    trainPoints.emplace_back(static_cast<float>(trainPixel.x()), static_cast<float>(trainPixel.y()));
  }

  std::vector<unsigned char> mask;
  const cv::Mat fundamental =
      cv::findFundamentalMat(queryPoints, trainPoints, cv::FM_RANSAC, mConfig.ransacThreshold,
                             mConfig.ransacConfidence, mConfig.ransacMaxIterations, mask);

  if (fundamental.empty() || mask.size() != matches.size()) {
    // RANSAC 未产出模型（通常意味着匹配本身全是错的）：全部判为外点。
    // 这里刻意不「返回全部输入」—— 那等于放行错误匹配，比丢帧更危险。
    if (inlierMask != nullptr) {
      inlierMask->assign(matches.size(), 0);
    }
    return {};
  }

  std::vector<Match> inliers;
  inliers.reserve(matches.size());
  for (std::size_t i = 0; i < matches.size(); ++i) {
    if (mask[i] != 0) {
      inliers.push_back(matches[i]);
    }
  }

  if (inlierMask != nullptr) {
    *inlierMask = std::move(mask);
  }
  return inliers;
}

}  // namespace sfc_slam::features
