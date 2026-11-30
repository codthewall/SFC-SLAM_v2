/**
 * @file test_trajectory_evaluation.cpp
 * @brief 轨迹关联、SE(3) 对齐、ATE 与 RPE 的数值对拍。
 *
 * 这里几乎全部用解析值断言，而不是「跑一遍记下来」：ATE/RPE 的定义一旦被改错
 * （例如对齐放开尺度、RPE 也做全局对齐、同序号配对），指标会变得更好看而不是
 * 报错，只对着数字看是发现不了的。
 */

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "io/trajectory_evaluation.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using io::associateTrajectories;
using io::describeEvaluation;
using io::estimateAlignment;
using io::evaluateTrajectory;
using io::EvaluationConfig;
using io::EvaluationError;
using io::EvaluationErrorCode;
using io::EvaluationOutcome;
using io::EvaluationResult;
using io::TrajectoryPair;
using io::TrajectorySample;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadiansToDegrees = 180.0 / kPi;
/// 往返与对齐都只用 double 运算，误差在 1e-9 量级；留两个量级余量。
constexpr double kTolerance = 1e-9;

/// 一段非退化的螺旋轨迹：xy 走圆、z 缓慢上升，保证协方差矩阵满秩。
std::vector<TrajectorySample> makeSpiralTrajectory(std::size_t count, double timestampStep = 0.1) {
  std::vector<TrajectorySample> samples;
  samples.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    const double angle = 0.15 * static_cast<double>(index);
    const Eigen::Matrix3d rotation(
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d position(2.0 * std::cos(angle), 2.0 * std::sin(angle),
                                   0.2 * static_cast<double>(index));
    samples.push_back(TrajectorySample{timestampStep * static_cast<double>(index),
                                       utils::makeTransform(rotation, position)});
  }
  return samples;
}

/// 在世界系左乘一个常量变换：用于「整体平移/旋转偏移」的构造。
std::vector<TrajectorySample> offsetTrajectory(const std::vector<TrajectorySample>& source,
                                               const utils::Mat4& offset) {
  std::vector<TrajectorySample> result;
  result.reserve(source.size());
  for (const TrajectorySample& sample : source) {
    result.push_back(TrajectorySample{sample.timestamp, offset * sample.pose});
  }
  return result;
}

/// 取评测结果；失败时让测试失败并打印原因。
EvaluationResult evaluateOk(const std::vector<TrajectorySample>& reference,
                            const std::vector<TrajectorySample>& estimate,
                            const EvaluationConfig& config = {}) {
  const EvaluationOutcome outcome = evaluateTrajectory(reference, estimate, config);
  if (const auto* error = std::get_if<EvaluationError>(&outcome)) {
    ADD_FAILURE() << "评测失败：" << error->describe();
    return {};
  }
  return std::get<EvaluationResult>(outcome);
}

/// 取评测错误；意外成功时让测试失败。
EvaluationError evaluateError(const std::vector<TrajectorySample>& reference,
                             const std::vector<TrajectorySample>& estimate,
                             const EvaluationConfig& config = {}) {
  const EvaluationOutcome outcome = evaluateTrajectory(reference, estimate, config);
  if (const auto* result = std::get_if<EvaluationResult>(&outcome)) {
    ADD_FAILURE() << "本应失败，却给出了 ATE " << result->ateRmse << " 米";
    return {};
  }
  return std::get<EvaluationError>(outcome);
}

TEST(TrajectoryEvaluation, PerfectMatchGivesZeroError) {
  const std::vector<TrajectorySample> trajectory = makeSpiralTrajectory(30);
  const EvaluationResult result = evaluateOk(trajectory, trajectory);
  EXPECT_EQ(result.pairCount, 30u);
  EXPECT_LT(result.ateRmse, kTolerance);
  EXPECT_LT(result.rpeTranslationRmse, kTolerance);
  EXPECT_LT(result.rpeRotationRmseDegrees, kTolerance);
  EXPECT_EQ(result.outlierCount, 0u);
}

TEST(TrajectoryEvaluation, AssociationUsesTimestampsNotIndices) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(30);
  // 估计轨迹只保留偶数帧：长度是 15，与真值几乎不等，同序号配对必然错。
  std::vector<TrajectorySample> estimate;
  for (std::size_t index = 0; index < reference.size(); index += 2) {
    estimate.push_back(reference[index]);
  }
  const EvaluationResult result = evaluateOk(reference, estimate);
  EXPECT_EQ(result.pairCount, estimate.size()) << "每一条估计都应找到时间戳对应的真值";
  EXPECT_LT(result.ateRmse, kTolerance);
}

TEST(TrajectoryEvaluation, AssociationHonoursMaximumDifference) {
  const std::vector<TrajectorySample> reference{{0.0, utils::identityTransform()},
                                                {1.0, utils::identityTransform()}};
  const std::vector<TrajectorySample> estimate{{0.05, utils::identityTransform()},
                                               {1.2, utils::identityTransform()}};
  // 0.05 在 0.05 的上限内（含边界）；1.2 与 1.0 差 0.2 超限。
  const std::vector<TrajectoryPair> pairs = associateTrajectories(reference, estimate, 0.05);
  ASSERT_EQ(pairs.size(), 1u);
  EXPECT_NEAR(pairs[0].timestamp, 0.0, kTolerance);
}

TEST(TrajectoryEvaluation, AssociationNeverReusesOneSample) {
  const std::vector<TrajectorySample> reference{{0.0, utils::identityTransform()}};
  const std::vector<TrajectorySample> estimate{{0.001, utils::identityTransform()},
                                               {0.002, utils::identityTransform()}};
  const std::vector<TrajectoryPair> pairs = associateTrajectories(reference, estimate, 0.01);
  EXPECT_EQ(pairs.size(), 1u) << "一条真值只能配一条估计，否则统计量会被同一真值重复计入";
}

TEST(TrajectoryEvaluation, AlignmentRecoversKnownWorldOffset) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(40);
  const Eigen::Vector3d offset(0.1, -0.2, 0.05);
  const std::vector<TrajectorySample> estimate =
      offsetTrajectory(reference, utils::makeTransform(Eigen::Matrix3d::Identity(), offset));

  const EvaluationResult result = evaluateOk(reference, estimate);
  EXPECT_TRUE(result.aligned);
  // 估计 = Trans(offset) * 真值，所以对齐应该是 Trans(-offset)。
  const Eigen::Vector3d applied = utils::translationOf(result.alignment);
  EXPECT_LT((applied + offset).norm(), 1e-6) << "对齐平移应为 " << (-offset).transpose();
  EXPECT_LT(result.ateRmse, 1e-6) << "纯平移偏移对齐后 ATE 应归零";
}

TEST(TrajectoryEvaluation, AlignmentRecoversKnownRotationOffset) {
  // 只平移的偏移里 U=V=I，把旋转写成转置也看不出来。这里必须带真实转角：
  // 估计 = T_offset * 真值，对齐后的 ATE 应归零，恢复的旋转应是 R_offset^T。
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(40);
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, -2.0, 3.0).normalized()).toRotationMatrix();
  const utils::Mat4 offset = utils::makeTransform(rotation, Eigen::Vector3d(0.3, 0.4, -0.2));
  const std::vector<TrajectorySample> estimate = offsetTrajectory(reference, offset);

  const EvaluationResult result = evaluateOk(reference, estimate);
  EXPECT_TRUE(result.aligned);
  const Eigen::Matrix3d recovered = utils::rotationOf(result.alignment);
  EXPECT_LT((recovered - rotation.transpose()).norm(), 1e-6)
      << "对齐旋转应为偏移旋转的转置（估计→真值方向）";
  EXPECT_LT(result.ateRmse, 1e-6) << "纯刚体偏移对齐后 ATE 应归零";
}

TEST(TrajectoryEvaluation, WithoutAlignmentAteEqualsOffsetNorm) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(40);
  const Eigen::Vector3d offset(0.1, -0.2, 0.05);
  const std::vector<TrajectorySample> estimate =
      offsetTrajectory(reference, utils::makeTransform(Eigen::Matrix3d::Identity(), offset));

  EvaluationConfig config;
  config.alignForAte = false;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  EXPECT_FALSE(result.aligned);
  EXPECT_NEAR(result.ateRmse, offset.norm(), 1e-9) << "不对齐时 ATE 就是偏移量的模";
}

TEST(TrajectoryEvaluation, RpeIgnoresGlobalAlignment) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(40);
  const Eigen::Vector3d offset(1.0, 2.0, 3.0);
  const std::vector<TrajectorySample> estimate =
      offsetTrajectory(reference, utils::makeTransform(Eigen::Matrix3d::Identity(), offset));

  const EvaluationResult result = evaluateOk(reference, estimate);
  EXPECT_LT(result.ateRmse, 1e-6);
  EXPECT_LT(result.rpeTranslationRmse, kTolerance) << "整体平移不产生局部漂移";
  EXPECT_LT(result.rpeRotationRmseDegrees, kTolerance);
}

TEST(TrajectoryEvaluation, RpeReportsKnownRotationDrift) {
  // 真值：纯平移沿 x 走，朝向恒为单位阵。
  // 估计：同样的平移，但每步绕 z 多转 δ。此时 refStep^-1 * estStep 的旋转部分
  // 恰好是 Rot(z, δ)，角度解析可知——这是唯一能逐位验证 RPE 旋转口径的构造。
  const double stepMeters = 0.1;
  const double stepAngle = 0.01;
  const std::size_t count = 20;
  std::vector<TrajectorySample> reference;
  std::vector<TrajectorySample> estimate;
  for (std::size_t index = 0; index < count; ++index) {
    const double timestamp = 0.1 * static_cast<double>(index);
    const Eigen::Vector3d position = Eigen::Vector3d::UnitX() * (stepMeters * static_cast<double>(index));
    reference.push_back(TrajectorySample{timestamp,
                                        utils::makeTransform(Eigen::Matrix3d::Identity(), position)});
    const Eigen::Matrix3d rotation(
        Eigen::AngleAxisd(stepAngle * static_cast<double>(index), Eigen::Vector3d::UnitZ()));
    estimate.push_back(TrajectorySample{timestamp, utils::makeTransform(rotation, position)});
  }

  EvaluationConfig config;
  config.alignForAte = false;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  ASSERT_EQ(result.rpeCount, count - 1);
  EXPECT_NEAR(result.rpeRotationRmseDegrees, stepAngle * kRadiansToDegrees, 1e-6);
  EXPECT_NEAR(result.rpeRotationMeanDegrees, stepAngle * kRadiansToDegrees, 1e-6);
  EXPECT_GT(result.rpeTranslationRmse, 0.0) << "旋转会让相对平移在世界系里偏转";
}

TEST(TrajectoryEvaluation, RpeReportsKnownTranslationDrift) {
  // 估计每步多走 δ 米，朝向不变：RPE 平移恰好是 δ。
  const double stepMeters = 0.1;
  const double extraMeters = 0.002;
  const std::size_t count = 20;
  std::vector<TrajectorySample> reference;
  std::vector<TrajectorySample> estimate;
  for (std::size_t index = 0; index < count; ++index) {
    const double timestamp = 0.1 * static_cast<double>(index);
    const double traveled = stepMeters * static_cast<double>(index);
    reference.push_back(TrajectorySample{
        timestamp, utils::makeTransform(Eigen::Matrix3d::Identity(),
                                        Eigen::Vector3d(traveled, 0.0, 0.0))});
    estimate.push_back(TrajectorySample{
        timestamp, utils::makeTransform(Eigen::Matrix3d::Identity(),
                                        Eigen::Vector3d(traveled + extraMeters * static_cast<double>(index),
                                                        0.0, 0.0))});
  }

  EvaluationConfig config;
  config.alignForAte = false;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  ASSERT_GT(result.rpeCount, 0u);
  EXPECT_NEAR(result.rpeTranslationRmse, extraMeters, 1e-9);
  EXPECT_LT(result.rpeRotationRmseDegrees, 1e-9) << "朝向没变，旋转分量应为零";
}

TEST(TrajectoryEvaluation, SkipsStepsWhereReferenceStandsStill) {
  // 真值全程静止：相对平移恒为 0，RPE 没有可算的量，应返回 0 步而不是报天文数字。
  std::vector<TrajectorySample> reference;
  std::vector<TrajectorySample> estimate;
  for (std::size_t index = 0; index < 6; ++index) {
    const double timestamp = 0.1 * static_cast<double>(index);
    reference.push_back(TrajectorySample{timestamp, utils::identityTransform()});
    estimate.push_back(TrajectorySample{
        timestamp, utils::makeTransform(Eigen::Matrix3d::Identity(),
                                        Eigen::Vector3d(0.01 * static_cast<double>(index), 0.0, 0.0))});
  }

  EvaluationConfig config;
  config.alignForAte = false;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  EXPECT_EQ(result.rpeCount, 0u);
  EXPECT_GT(result.ateRmse, 0.0) << "ATE 仍然有值：位置确实偏了";
}

TEST(TrajectoryEvaluation, CountsOutliersAboveThreshold) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(20);
  std::vector<TrajectorySample> estimate = reference;
  // 只把最后 3 帧推远，其余保持精确。
  for (std::size_t index = estimate.size() - 3; index < estimate.size(); ++index) {
    estimate[index].pose = utils::makeTransform(
        utils::rotationOf(estimate[index].pose),
        utils::translationOf(estimate[index].pose) + Eigen::Vector3d(0.0, 0.0, 1.0));
  }

  EvaluationConfig config;
  config.alignForAte = false;
  config.outlierThresholdMeters = 0.5;
  const EvaluationResult result = evaluateOk(reference, estimate, config);
  EXPECT_EQ(result.outlierCount, 3u);
  EXPECT_GT(result.ateMax, 0.9);
}

TEST(TrajectoryEvaluation, EstimateAlignmentRejectsCollinearPoints) {
  // 沿 x 轴的一条直线：绕这条线旋转在残差上完全不可见，对齐无解。
  std::vector<TrajectoryPair> pairs;
  for (std::size_t index = 0; index < 10; ++index) {
    const double x = 0.5 * static_cast<double>(index);
    pairs.push_back(TrajectoryPair{0.1 * static_cast<double>(index),
                                   utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                        Eigen::Vector3d(x, 0.0, 0.0)),
                                   utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                        Eigen::Vector3d(x, 0.0, 0.0))});
  }
  EXPECT_FALSE(estimateAlignment(pairs).has_value()) << "共线轨迹不应解出旋转";
}

TEST(TrajectoryEvaluation, CollinearTrajectoryFallsBackToUnalignedAte) {
  std::vector<TrajectorySample> reference;
  std::vector<TrajectorySample> estimate;
  for (std::size_t index = 0; index < 10; ++index) {
    const double x = 0.5 * static_cast<double>(index);
    reference.push_back(TrajectorySample{0.1 * static_cast<double>(index),
                                        utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                             Eigen::Vector3d(x, 0.0, 0.0))});
    estimate.push_back(TrajectorySample{0.1 * static_cast<double>(index),
                                       utils::makeTransform(Eigen::Matrix3d::Identity(),
                                                            Eigen::Vector3d(x, 0.3, 0.0))});
  }
  const EvaluationResult result = evaluateOk(reference, estimate);
  EXPECT_FALSE(result.aligned) << "对齐失败时应显式标为未对齐，而不是悄悄用单位阵冒充";
  EXPECT_NEAR(result.ateRmse, 0.3, 1e-9);
}

TEST(TrajectoryEvaluation, RejectsEmptyTrajectory) {
  const std::vector<TrajectorySample> trajectory = makeSpiralTrajectory(5);
  EXPECT_EQ(evaluateError({}, trajectory).code, EvaluationErrorCode::kEmptyTrajectory);
  EXPECT_EQ(evaluateError(trajectory, {}).code, EvaluationErrorCode::kEmptyTrajectory);
}

TEST(TrajectoryEvaluation, RejectsNonPositiveTimeWindow) {
  const std::vector<TrajectorySample> trajectory = makeSpiralTrajectory(5);
  EvaluationConfig config;
  config.maxTimeDifference = 0.0;
  EXPECT_EQ(evaluateError(trajectory, trajectory, config).code,
            EvaluationErrorCode::kNoMatchedPairs);
  config.maxTimeDifference = -0.1;
  EXPECT_EQ(evaluateError(trajectory, trajectory, config).code,
            EvaluationErrorCode::kNoMatchedPairs);
}

TEST(TrajectoryEvaluation, ReportsNoMatchedPairsWhenTimestampsDiffer) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(5);
  std::vector<TrajectorySample> estimate = reference;
  for (TrajectorySample& sample : estimate) {
    sample.timestamp += 10.0;
  }
  const EvaluationError error = evaluateError(reference, estimate);
  EXPECT_EQ(error.code, EvaluationErrorCode::kNoMatchedPairs);
  EXPECT_NE(error.describe().find("时间戳"), std::string::npos) << error.describe();
}

TEST(TrajectoryEvaluation, ReportsTooFewPairsWhenReferenceIsStatic) {
  // 只关联到 1 对：没有相邻步，也凑不够统计量。
  const std::vector<TrajectorySample> reference{{0.0, utils::identityTransform()}};
  const std::vector<TrajectorySample> estimate{{0.0, utils::identityTransform()}};
  const EvaluationError error = evaluateError(reference, estimate);
  EXPECT_EQ(error.code, EvaluationErrorCode::kTooFewPairs);
  EXPECT_NE(error.describe().find("RPE"), std::string::npos) << error.describe();
}

TEST(TrajectoryEvaluation, DescribeEvaluationListsBothMetrics) {
  const std::vector<TrajectorySample> reference = makeSpiralTrajectory(20);
  const EvaluationResult result = evaluateOk(reference, reference);
  const std::string text = describeEvaluation(result, "freiburg1_desk2");
  EXPECT_NE(text.find("freiburg1_desk2"), std::string::npos);
  EXPECT_NE(text.find("ATE  RMSE"), std::string::npos);
  EXPECT_NE(text.find("RPE 平移 RMSE"), std::string::npos);
  EXPECT_NE(text.find("RPE 旋转 RMSE"), std::string::npos) << "旋转分量必须单独给出";
  EXPECT_NE(text.find(" m"), std::string::npos);
  EXPECT_NE(text.find(" deg"), std::string::npos);
}

// 尺度诊断（similarityDiagnostic）的用例在 test_trajectory_evaluation_similarity.cpp，
// 见 CODE-RULES.md 的 R-035。

}  // namespace
}  // namespace sfc_slam
