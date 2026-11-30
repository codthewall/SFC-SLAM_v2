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

namespace {

/// 最小二乘对齐的结果：`reference ≈ scale * rotation * estimate + translation`。
///
/// `scale` 只在对齐显式放开尺度时才可能不等于 1；默认的 ATE 口径永远是刚体
/// （见 `EvaluationConfig::alignForAte` 的注释）。
struct AlignmentFit {
  utils::Mat3 rotation = utils::Mat3::Identity();
  utils::Vec3 translation = utils::Vec3::Zero();
  double scale = 1.0;
};

/// 用 Umeyama 算法解对齐；`withScale` 为真时同时解尺度（Sim(3)）。
///
/// @param pairs 已关联的配对。
/// @param withScale 是否放开尺度。
/// @return 点数不足或分布退化（共线、重合）时返回空。
std::optional<AlignmentFit> fitAlignment(const std::vector<TrajectoryPair>& pairs, bool withScale) {
  if (pairs.size() < kMinimumPairsForStats) {
    return std::nullopt;
  }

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
  double estimateSpread = 0.0;
  for (const TrajectoryPair& pair : pairs) {
    const utils::Vec3 referenceOffset = utils::translationOf(pair.reference) - referenceMean;
    const utils::Vec3 estimateOffset = utils::translationOf(pair.estimate) - estimateMean;
    covariance += referenceOffset * estimateOffset.transpose();
    estimateSpread += estimateOffset.squaredNorm();
  }
  covariance /= count;
  estimateSpread /= count;

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Vector3d singular = svd.singularValues();
  if (!(singular[0] > 0.0) || singular[1] < kMinimumSingularRatio * singular[0]) {
    // 点近似共线：绕这条线的旋转在残差上完全不可见，强行解只会给出随机朝向。
    spdlog::warn("Evaluation: 轨迹近似共线，对齐解不出旋转");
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
  AlignmentFit fit;
  fit.rotation = u * correction * v.transpose();
  if (withScale) {
    // Umeyama 的尺度：s = tr(D Σ) / σ_est²，D 是反射纠正矩阵。
    // 分子取「纠正后奇异值的加权和」，分母是估计轨迹相对自身质心的均方半径；
    // 两者都是二阶量，因此 s 对整条轨迹是全局最小二乘意义下的最优缩放。
    if (!(estimateSpread > 0.0)) {
      spdlog::warn("Evaluation: 估计轨迹退化成一点，解不出尺度");
      return std::nullopt;
    }
    fit.scale = (singular.array() * Eigen::Vector3d(correction.diagonal()).array()).sum() /
                estimateSpread;
    if (!(fit.scale > 0.0) || !std::isfinite(fit.scale)) {
      return std::nullopt;
    }
  }
  fit.translation = referenceMean - fit.scale * fit.rotation * estimateMean;
  return fit;
}

}  // namespace

std::optional<utils::Mat4> estimateAlignment(const std::vector<TrajectoryPair>& pairs) {
  const std::optional<AlignmentFit> fit = fitAlignment(pairs, false);
  if (!fit.has_value()) {
    return std::nullopt;
  }
  return utils::makeTransform(fit->rotation, fit->translation);
}

namespace {

/// 对齐后的逐点平移误差（米）；`scale` 为 1 时是标准 ATE 口径。
std::vector<double> absoluteErrors(const std::vector<TrajectoryPair>& pairs, const AlignmentFit& fit) {
  std::vector<double> errors;
  errors.reserve(pairs.size());
  for (const TrajectoryPair& pair : pairs) {
    const utils::Vec3 predicted = fit.scale * fit.rotation * utils::translationOf(pair.estimate) +
                                  fit.translation;
    errors.push_back((predicted - utils::translationOf(pair.reference)).norm());
  }
  return errors;
}

}  // namespace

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
  // 这里必须先把结果存下来：连写两次 fitAlignment 会做两次 SVD，而且拿
  // 两次结果里的不同副本比对，逻辑上自相矛盾。
  AlignmentFit fit;
  if (config.alignForAte) {
    if (const std::optional<AlignmentFit> estimated = fitAlignment(pairs, false)) {
      fit = *estimated;
      result.aligned = true;
    } else {
      spdlog::warn("Evaluation: SE(3) 对齐失败，ATE 按未对齐计算");
    }
  }
  result.alignment = utils::makeTransform(fit.rotation, fit.translation);

  const std::vector<double> ateValues = absoluteErrors(pairs, fit);
  for (const double error : ateValues) {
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

  // 尺度诊断（可选）：放开尺度再解一次，报告「剩余误差里有多少是整体尺度偏差」。
  // 它绝不替换上面的 ATE——放开尺度能让数字凭空变小，只适合定位问题。
  if (config.similarityDiagnostic && result.aligned) {
    if (const std::optional<AlignmentFit> similarity = fitAlignment(pairs, true)) {
      result.similarityAvailable = true;
      result.similarityScale = similarity->scale;
      result.ateRmseSimilarity = summarize(absoluteErrors(pairs, *similarity)).rmse;
    } else {
      spdlog::warn("Evaluation: 相似对齐（含尺度）解不出来，跳过尺度诊断");
    }
  }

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
  if (result.similarityAvailable) {
    stream << "尺度诊断     : 最优尺度比 " << result.similarityScale
           << "（放开尺度后 ATE RMSE " << result.ateRmseSimilarity
           << " m，仅用于判断尺度偏差，不进验收）\n";
  }
  return stream.str();
}

}  // namespace sfc_slam::io
