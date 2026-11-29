#pragma once

/**
 * @file feature_matcher.h
 * @brief 描述子匹配：Hamming 距离 + 最近邻距离比 + 几何校验。
 *
 * 单帧 ORB 有 1000 个点、每点 256 bit 描述子，暴力匹配是 1e6 次 Hamming 距离，
 * 在 30fps 下完全可接受（比 FLANN 的建树开销更划算），所以首版用暴力匹配。
 * 后续点数增长到万级再换成 LSH / 分层匹配。
 */

#include <Eigen/Core>
#include <opencv2/core.hpp>
#include <vector>

#include "features/feature_extractor.h"

namespace sfc_slam::features {

/**
 * @brief 一对匹配（索引指向各自 Features 的 keyPoints 与 descriptors 行）。
 */
struct Match {
  /// 查询帧中的特征索引。
  int queryIndex = -1;
  /// 训练帧中的特征索引。
  int trainIndex = -1;
  /// Hamming 距离（描述子差异位数，0~256）。
  int distance = 0;
};

/**
 * @brief 匹配器配置，字段名与 config/tum_rgbd.yaml 的 FeatureMatcher 段对应。
 */
struct FeatureMatcherConfig {
  /// Lowe's ratio test 阈值：最近邻距离必须小于 次近邻距离 × nnRatio。
  ///
  /// 阈值越小越严格。ORB 在连续帧（视差小）上通常取 0.7~0.8；
  /// 取 1.0 等于关掉 ratio test。
  double nnRatio = 0.7;
  /// 绝对距离上限：超过该 Hamming 距离的匹配直接丢弃（0 表示不限制）。
  int maxHammingDistance = 64;
  /// RANSAC 重投影阈值（像素），用于基础矩阵校验。
  double ransacThreshold = 3.0;
  /// RANSAC 最大迭代次数。
  int ransacMaxIterations = 1000;
  /// RANSAC 置信度。
  double ransacConfidence = 0.99;
  /// 启用 ratio test 所需的交叉检验：双向匹配一致才保留。
  ///
  /// 关掉时只做单向 ratio test，速度快但误匹配更多；
  /// 跟踪阶段用双向（精度优先），重定位等对召回要求高的场景可关。
  bool crossCheck = true;
};

/**
 * @brief ORB 描述子匹配器。
 *
 * 全部方法为 const 且不持有可变状态，可被多线程并发调用。
 */
class FeatureMatcher {
 public:
  /**
   * @brief 构造。
   * @param config 匹配参数。
   * @throws std::invalid_argument nnRatio 不在 (0, 1]、或 RANSAC 参数非法时抛出。
   */
  explicit FeatureMatcher(FeatureMatcherConfig config);

  [[nodiscard]] const FeatureMatcherConfig& config() const { return mConfig; }

  /**
   * @brief 暴力匹配两组 ORB 描述子。
   * @param query 查询帧特征。
   * @param train 训练帧特征。
   * @return 通过 ratio test（以及开启时的双向校验）的匹配，按查询索引升序。
   */
  [[nodiscard]] std::vector<Match> match(const Features& query, const Features& train) const;

  /**
   * @brief 用基础矩阵 RANSAC 剔除几何上不一致的匹配。
   *
   * 要求匹配数 >= 8（基础矩阵求解的最少点数），否则原样返回。
   * 内点判定用对称极线距离，阈值取 config().ransacThreshold。
   *
   * @param matches 候选匹配。
   * @param query 查询帧特征（提供像素坐标）。
   * @param train 训练帧特征。
   * @param inlierMask 输出参数，与 matches 等长，1 表示内点；允许传 nullptr。
   * @return 内点匹配，保持输入顺序。
   */
  [[nodiscard]] std::vector<Match> filterByFundamental(const std::vector<Match>& matches,
                                                       const Features& query,
                                                       const Features& train,
                                                       std::vector<unsigned char>* inlierMask) const;

 private:
  FeatureMatcherConfig mConfig;
};

}  // namespace sfc_slam::features
