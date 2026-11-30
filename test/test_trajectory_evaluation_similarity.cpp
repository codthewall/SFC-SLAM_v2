// 尺度诊断子主题：ATE 里有多少是整体尺度偏差。
//
// 验收用的 ATE 是不含尺度的 SE(3) Umeyama，所以任何整体尺度偏差都会原样留在
// ATE 里。这里测的是 `EvaluationConfig::similarityDiagnostic` 这条**诊断**通路：
// 它必须能准确解出已知的尺度偏差，同时一分一毫都不能影响验收口径的 ATE。
// 相关规矩见 CODE-RULES.md 的 R-035。

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "io/trajectory_evaluation.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using io::EvaluationConfig;
using io::EvaluationError;
using io::EvaluationOutcome;
using io::EvaluationResult;
using io::evaluateTrajectory;
using io::TrajectorySample;

/// 一段非退化的螺旋轨迹：xy 走圆、z 缓慢上升，保证协方差矩阵满秩。
std::vector<TrajectorySample> makeSpiralTrajectory(std::size_t count, double timestampStep = 0.1) {
  std::vector<TrajectorySample> samples;
  samples.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double angle = 0.15 * static_cast<double>(index);
    const Eigen::Matrix3d rotation(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d position(2.0 * std::cos(angle), 2.0 * std::sin(angle),
                                   0.2 * static_cast<double>(index));
    samples.push_back(TrajectorySample{timestampStep * static_cast<double>(index),
                                       utils::makeTransform(rotation, position)});
  }
  return samples;
}

/// 把轨迹的平移整体乘一个系数（保持旋转）：模拟「深度尺度偏差 N%」的失效形态。
std::vector<TrajectorySample> scaleTranslations(const std::vector<TrajectorySample>& source,
                                               double scale) {
  std::vector<TrajectorySample> result;
  result.reserve(source.size());
  for (const TrajectorySample& sample : source) {
    result.push_back(
        TrajectorySample{sample.timestamp,
                         utils::makeTransform(utils::rotationOf(sample.pose),
                                              scale * utils::translationOf(sample.pose))});
  }
  return result;
}

/// 取评测结果；失败时让测试失败并打印原因。
EvaluationResult evaluateOk(const std::vector<TrajectorySample>& reference,
                            const std::vector<TrajectorySample>& estimate,
                            const EvaluationConfig& config) {
  const EvaluationOutcome outcome = evaluateTrajectory(reference, estimate, config);
  if (const auto* error = std::get_if<EvaluationError>(&outcome)) {
    ADD_FAILURE() << "评测失败：" << error->describe();
    return {};
  }
  return std::get<EvaluationResult>(outcome);
}

TEST(TrajectoryEvaluation, SimilarityDiagnosticRecoversKnownScale) {
  // 估计轨迹比真值小 5%：这正是「深度尺度偏小」在轨迹上的表现。
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(30);
  const std::vector<TrajectorySample> estimate = scaleTranslations(reference, 0.95);

  EvaluationConfig config;
  config.similarityDiagnostic = true;
  const EvaluationResult result = evaluateOk(reference, estimate, config);

  ASSERT_TRUE(result.similarityAvailable);
  // 定义是「真值 ≈ s·R·估计 + t」，估计小 5% 时 s 必须是 1/0.95 ≈ 1.0526。
  EXPECT_NEAR(result.similarityScale, 1.0 / 0.95, 1e-9);
  // 放开尺度后残差必须归零，否则说明尺度解错了（或者没真的参与对齐）。
  EXPECT_LT(result.ateRmseSimilarity, 1e-9);
  // 刚体口径下的 ATE 必须仍然明显非零——诊断绝不能污染验收指标。
  EXPECT_GT(result.ateRmse, 0.1);
}

TEST(TrajectoryEvaluation, SimilarityDiagnosticIsOptIn) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(30);
  const std::vector<TrajectorySample> estimate = scaleTranslations(reference, 0.95);
  const EvaluationConfig config;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  EXPECT_FALSE(result.similarityAvailable) << "默认不得放开尺度：ATE 会被凭空缩小";
  EXPECT_DOUBLE_EQ(result.similarityScale, 1.0);
  EXPECT_DOUBLE_EQ(result.ateRmseSimilarity, 0.0);
}

}  // namespace
}  // namespace sfc_slam
