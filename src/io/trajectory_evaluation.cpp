/**
 * @file trajectory_evaluation.cpp
 * @brief TUM 口径的轨迹关联、SE(3) 对齐、ATE 与 RPE。
 */

#include "io/trajectory_evaluation.h"

#include <spdlog/spdlog.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace sfc_slam::io {

namespace {

/// 参与统计所需的最少点数：少于 3 对时无法判断旋转是否退化。
constexpr std::size_t kMinimumPairsForStats = 3;

/// 第二个奇异值相对第一个的下限：低于它说明点近似共线，绕轴旋转解不出来。
constexpr double kMinimumSingularRatio = 1e-6;

/// 真值平移小于该值时跳过：旋转中心重合，相对位姿的平移分量没有意义。
constexpr double kMinimumReferenceSpan = 1e-9;

/// 角度弧度转度。
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

/// 一组标量的描述统计。
struct ScalarStats {
  double mean = 0.0;
  double rmse = 0.0;
  double median = 0.0;
  double max = 0.0;
  double standardDeviation = 0.0;
};

/// 计算均值、RMSE、中位数、最大值与标准差；空输入返回全零。
ScalarStats summarize(const std::vector<double>& values) {
  ScalarStats stats;
  if (values.empty()) {
    return stats;
  }
  std::vector<double> sorted = values;
  std::sort(sorted.begin(), sorted.end());

  stats.mean = std::accumulate(values.begin(), values.end(), 0.0) / static_cast<double>(values.size());
  double squaredSum = 0.0;
  for (const double value : values) {
    squaredSum += value * value;
  }
  stats.rmse = std::sqrt(squaredSum / static_cast<double>(values.size()));

  const std::size_t middle = sorted.size() / 2;
  stats.median =
      (sorted.size() % 2 == 0) ? 0.5 * (sorted[middle - 1] + sorted[middle]) : sorted[middle];
  stats.max = sorted.back();

  double variance = 0.0;
  for (const double value : values) {
    const double delta = value - stats.mean;
    variance += delta * delta;
  }
  stats.standardDeviation = std::sqrt(variance / static_cast<double>(values.size()));
  return stats;
}

/// 旋转角（弧度）；用角轴而不是 acos(trace)：后者在接近 0 与 π 时会把舍入误差放大。
double rotationAngleRadians(const utils::Mat3& rotation) { return Eigen::AngleAxisd(rotation).angle(); }

}  // namespace

std::string EvaluationError::describe() const { return message; }

std::vector<TrajectoryPair> associateTrajectories(const std::vector<TrajectorySample>& reference,
                                                  const std::vector<TrajectorySample>& estimate,
                                                  double maxDifference) {
  std::vector<TrajectoryPair> pairs;
  if (reference.empty() || estimate.empty() || !(maxDifference > 0.0)) {
    return pairs;
  }

  // 两条轨迹都按时间戳升序，用双指针线性扫，不必二分或建表。
  std::size_t referenceIndex = 0;
  std::size_t estimateIndex = 0;
  while (referenceIndex < reference.size() && estimateIndex < estimate.size()) {
    const double difference = reference[referenceIndex].timestamp - estimate[estimateIndex].timestamp;
    if (std::abs(difference) <= maxDifference) {
      pairs.push_back(TrajectoryPair{reference[referenceIndex].timestamp, reference[referenceIndex].pose,
                                     estimate[estimateIndex].pose});
      ++referenceIndex;
      ++estimateIndex;
      continue;
    }
    // 真值还太早：等到估计的时刻；反之亦然。单向推进保证不会重复使用同一条采样。
    if (difference < 0.0) {
      ++referenceIndex;
    } else {
      ++estimateIndex;
    }
  }
  return pairs;
}

std::optional<utils::Mat4> estimateAlignment(const std::vector<TrajectoryPair>& pairs) {
  if (pairs.size() < kMinimumPairsForStats) {
    return std::nullopt;
  }

  // Umeyama（不含尺度）：RGB-D 有度量深度，放开尺度会把整条轨迹缩到真值大小，
  // ATE 凭空变小，掩盖真实漂移。
  utils::Vec3 referenceMean = utils::Vec3::Zero();
  utils::Vec3 estimateMean = utils::Vec3::Zero();
  for (const TrajectoryPair& pair : pairs) {
    referenceMean += utils::translationOf(pair.reference);
    estimateMean += utils::translationOf(pair.estimate);
  }
  const double count = static_cast<double>(pairs.size());
  referenceMean /= count;
  estimateMean /= count;

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const TrajectoryPair& pair : pairs) {
    covariance += (utils::translationOf(pair.reference) - referenceMean) *
                  (utils::translationOf(pair.estimate) - estimateMean).transpose();
  }
  covariance /= count;

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Vector3d singular = svd.singularValues();
  if (!(singular[0] > 0.0) || singular[1] < kMinimumSingularRatio * singular[0]) {
    // 点近似共线：绕这条线的旋转在残差上完全不可见，强行解只会给出随机朝向。
    spdlog::warn("Evaluation: 轨迹近似共线，SE(3) 对齐解不出旋转");
    return std::nullopt;
  }

  const Eigen::Matrix3d u = svd.matrixU();
  const Eigen::Matrix3d v = svd.matrixV();
  Eigen::Matrix3d correction = Eigen::Matrix3d::Identity();
  // 反射纠正：det(U V^T) 为负说明解出了镜像，翻转最小奇异值对应的轴。
  if ((u * v.transpose()).determinant() < 0.0) {
    correction(2, 2) = -1.0;
  }
  // covariance 是 Σ(ref)(est)^T，即 Kabsch 里的 H^T；对它做 SVD 得到的是
  // H^T = U Σ V^T，因此把 est 转到 ref 的旋转是 U S V^T。写成 V S U^T 会把
  // 旋转转置成它的反向旋转——两个纯平移的相对偏移下 U=V=I 看不出来，一旦
  // 出现真实转角就会把 ATE 抬高数倍（实测 desk2 全量 0.105 m → 0.586 m）。
  const utils::Mat3 rotation = u * correction * v.transpose();
  const utils::Vec3 translation = referenceMean - rotation * estimateMean;
  return utils::makeTransform(rotation, translation);
}

EvaluationOutcome evaluateTrajectory(const std::vector<TrajectorySample>& reference,
                                     const std::vector<TrajectorySample>& estimate,
                                     const EvaluationConfig& config) {
  if (reference.empty() || estimate.empty()) {
    return EvaluationError{EvaluationErrorCode::kEmptyTrajectory,
                           "轨迹为空：真值 " + std::to_string(reference.size()) + " 条，估计 " +
                               std::to_string(estimate.size()) + " 条"};
  }
  if (!(config.maxTimeDifference > 0.0) || !std::isfinite(config.maxTimeDifference)) {
    return EvaluationError{EvaluationErrorCode::kNoMatchedPairs, "时间戳关联上限必须为正的有限值"};
  }

  const std::vector<TrajectoryPair> pairs =
      associateTrajectories(reference, estimate, config.maxTimeDifference);
  if (pairs.empty()) {
    return EvaluationError{EvaluationErrorCode::kNoMatchedPairs,
                           "没有一帧的时间戳能与真值对上（上限 " +
                               std::to_string(config.maxTimeDifference) + " 秒）"};
  }

  EvaluationResult result;
  result.pairCount = pairs.size();

  // 对齐用全部关联对；对齐不上就退化为不对齐，仍然给出 ATE（只是值会更大）。
  // 这里必须先把结果存下来：连写两次 estimateAlignment 会做两次 SVD，而且拿
  // 两次结果里的不同副本比对，逻辑上自相矛盾。
  utils::Mat4 alignment = utils::identityTransform();
  if (config.alignForAte) {
    const std::optional<utils::Mat4> estimated = estimateAlignment(pairs);
    if (estimated.has_value()) {
      alignment = *estimated;
      result.aligned = true;
    } else {
      spdlog::warn("Evaluation: SE(3) 对齐失败，ATE 按未对齐计算");
    }
  }
  result.alignment = alignment;

  std::vector<double> ateValues;
  ateValues.reserve(pairs.size());
  for (const TrajectoryPair& pair : pairs) {
    const utils::Mat4 aligned = alignment * pair.estimate;
    const double error = (utils::translationOf(aligned) - utils::translationOf(pair.reference)).norm();
    ateValues.push_back(error);
    if (error > config.outlierThresholdMeters) {
      ++result.outlierCount;
    }
  }
  const ScalarStats ateStats = summarize(ateValues);
  result.ateCount = ateValues.size();
  result.ateRmse = ateStats.rmse;
  result.ateMean = ateStats.mean;
  result.ateMedian = ateStats.median;
  result.ateMax = ateStats.max;
  result.ateStd = ateStats.standardDeviation;

  // RPE：相邻关联对之间的相对位姿误差。不做全局对齐——RPE 的用途正是看局部
  // 漂移，先对齐等于把要测的东西抹掉了。
  std::vector<double> translationErrors;
  std::vector<double> rotationErrors;
  for (std::size_t index = 0; index + 1 < pairs.size(); ++index) {
    const utils::Mat4 referenceStep =
        utils::se3Relative(pairs[index].reference, pairs[index + 1].reference);
    if ((utils::translationOf(referenceStep)).norm() < kMinimumReferenceSpan) {
      // 相机几乎没动：相对平移的比值会被噪声主导，跳过这一步而不是报一个天文数字。
      continue;
    }
    const utils::Mat4 estimateStep =
        utils::se3Relative(pairs[index].estimate, pairs[index + 1].estimate);
    const utils::Mat4 error = utils::se3Relative(referenceStep, estimateStep);
    translationErrors.push_back(utils::translationOf(error).norm());
    rotationErrors.push_back(rotationAngleRadians(utils::rotationOf(error)) * kRadiansToDegrees);
  }

  if (translationErrors.empty()) {
    if (pairs.size() < kMinimumPairsForStats) {
      return EvaluationError{EvaluationErrorCode::kTooFewPairs,
                             "只关联到 " + std::to_string(pairs.size()) + " 对，不足以计算 RPE"};
    }
    spdlog::warn("Evaluation: 真值全程几乎静止，RPE 无非零相对运动可算");
    return result;
  }

  const ScalarStats translationStats = summarize(translationErrors);
  const ScalarStats rotationStats = summarize(rotationErrors);
  result.rpeCount = translationErrors.size();
  result.rpeTranslationRmse = translationStats.rmse;
  result.rpeTranslationMean = translationStats.mean;
  result.rpeRotationRmseDegrees = rotationStats.rmse;
  result.rpeRotationMeanDegrees = rotationStats.mean;
  return result;
}

std::string describeEvaluation(const EvaluationResult& result, const std::string& label) {
  std::ostringstream stream;
  stream.setf(std::ios::fixed);
  stream.precision(6);
  stream << "== 轨迹评测：" << label << " ==\n";
  stream << "关联采样对   : " << result.pairCount << '\n';
  stream << "SE(3) 对齐   : " << (result.aligned ? "是" : "否") << '\n';
  stream << "ATE 点数     : " << result.ateCount << '\n';
  stream << "ATE  RMSE    : " << result.ateRmse << " m\n";
  stream << "ATE  均值    : " << result.ateMean << " m\n";
  stream << "ATE  中位数  : " << result.ateMedian << " m\n";
  stream << "ATE  最大    : " << result.ateMax << " m\n";
  stream << "ATE  标准差  : " << result.ateStd << " m\n";
  stream << "ATE  离群点  : " << result.outlierCount << '\n';
  stream << "RPE 步数     : " << result.rpeCount << '\n';
  stream << "RPE 平移 RMSE: " << result.rpeTranslationRmse << " m\n";
  stream << "RPE 平移均值 : " << result.rpeTranslationMean << " m\n";
  stream << "RPE 旋转 RMSE: " << result.rpeRotationRmseDegrees << " deg\n";
  stream << "RPE 旋转均值 : " << result.rpeRotationMeanDegrees << " deg\n";
  return stream.str();
}

}  // namespace sfc_slam::io
