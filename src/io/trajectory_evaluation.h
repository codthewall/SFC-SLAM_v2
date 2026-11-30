#pragma once

/**
 * @file trajectory_evaluation.h
 * @brief 轨迹精度评测：时间戳关联、SE(3) 对齐、ATE 与 RPE。
 *
 * 这一层实现的是 TUM RGB-D 官方基准的通行定义，无需外部脚本即可给出数字：
 * - **ATE**（absolute trajectory error）：对齐之后，每个关联时刻估计位姿与真值
 *   位姿的平移差，报 RMSE / 均值 / 中位数 / 最大值。它衡量整条轨迹的全局一致性。
 * - **RPE**（relative pose error）：第 i 与 i+1 个关联时刻之间，估计的相对位姿
 *   与真值的相对位姿之差，分别报平移分量与旋转分量（度）的 RMSE。它衡量局部
 *   漂移，不受全局对齐影响。
 *
 * ## 为什么对齐是 SE(3) 而不是 Sim(3)
 * RGB-D 有度量深度，尺度本来就知道，再放开尺度会让 ATE 凭空变小（把整条轨迹
 * 缩到真值大小），掩盖真实的尺度漂移。只在评测指标里关掉尺度，才能看出系统
 * 自己的问题。
 *
 * ## 为什么时间戳关联不能用「同序号配对」
 * 真值文件按 30Hz 采，估计轨迹只在处理过的帧上有一条，两边长度几乎从不相等。
 * 同序号配对等于把第 100 条估计对到第 100 条真值，而它们可能差好几秒——算出来
 * 的误差跟精度毫无关系。必须按时间戳最近邻关联，并设一个上限。
 */

#include <cstddef>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam::io {

/// 关联与评测参数。
struct EvaluationConfig {
  /// 时间戳配对的最大允许差（秒）。TUM 常用 0.02。
  double maxTimeDifference = 0.02;
  /// 是否在做 ATE 之前先估计 SE(3) 对齐；RPE 永远不做全局对齐。
  bool alignForAte = true;
  /// 单点误差超过该值（米）时单独计数，便于发现离群段。
  double outlierThresholdMeters = 0.5;
  /**
   * @brief 是否额外报一次「放开尺度」的相似对齐诊断。
   *
   * 默认关。它只回答一个问题：剩余 ATE 里有多少是整体尺度偏差造成的
   * （`similarityScale` 与真值的偏离量就是深度尺度的相对误差）。放开尺度后
   * ATE 必然变小，因此这个数字**不能**进验收口径——RGB-D 有度量深度，
   * 缩放到真值大小会把真实的尺度漂移掩盖掉（见文件头）。
   */
  bool similarityDiagnostic = false;
};

/// 配对结果：一条估计对应一条真值。
struct TrajectoryPair {
  double timestamp = 0.0;
  utils::Mat4 reference = utils::identityTransform();
  utils::Mat4 estimate = utils::identityTransform();
};

/// 评测失败的原因。
enum class EvaluationErrorCode {
  kEmptyTrajectory,  ///< 一侧为空，无从比较。
  kNoMatchedPairs,   ///< 时间戳全部错开。
  kTooFewPairs,      ///< 关联到的对数不足以给出统计量。
  kAlignmentFailed,  ///< 位姿分布退化（共线/重合），对齐解不出旋转。
};

/// 带上下文的评测错误。
struct EvaluationError {
  EvaluationErrorCode code = EvaluationErrorCode::kEmptyTrajectory;
  std::string message;

  [[nodiscard]] std::string describe() const;
};

/// 评测结果，字段名与 TUM 脚本输出对齐，便于对照。
struct EvaluationResult {
  /// 关联到的采样对数。
  std::size_t pairCount = 0;
  /// 参与 ATE 的有效点数（去掉零平移真值造成的退化点后）。
  std::size_t ateCount = 0;
  /// ATE（米，对齐后的平移误差）。
  double ateRmse = 0.0;
  double ateMean = 0.0;
  double ateMedian = 0.0;
  double ateMax = 0.0;
  double ateStd = 0.0;
  /// RPE（相邻关联对之间的相对位姿误差）。
  std::size_t rpeCount = 0;
  double rpeTranslationRmse = 0.0;
  double rpeTranslationMean = 0.0;
  double rpeRotationRmseDegrees = 0.0;
  double rpeRotationMeanDegrees = 0.0;
  /// 是否做过 SE(3) 对齐，以及对齐所用的变换（estimate → reference）。
  bool aligned = false;
  utils::Mat4 alignment = utils::identityTransform();
  /// ATE 超过 `outlierThresholdMeters` 的点数。
  std::size_t outlierCount = 0;
  /// 尺度诊断是否可用（`similarityDiagnostic` 打开且解得出）。
  bool similarityAvailable = false;
  /// 放开尺度后的最小二乘尺度比：真值 ≈ s·R·估计 + t。s<1 表示估计偏大。
  double similarityScale = 1.0;
  /// 放开尺度后的 ATE RMSE（米）。诊断用，不进验收。
  double ateRmseSimilarity = 0.0;
};

using EvaluationOutcome = std::variant<EvaluationResult, EvaluationError>;

/**
 * @brief 按时间戳最近邻关联两条轨迹。
 *
 * @param reference 真值轨迹（必须按时间戳升序）。
 * @param estimate 估计轨迹（必须按时间戳升序）。
 * @param maxDifference 允许的最大时间差（秒）。
 * @return 配对列表，按时间戳升序。
 */
[[nodiscard]] std::vector<TrajectoryPair> associateTrajectories(
    const std::vector<TrajectorySample>& reference, const std::vector<TrajectorySample>& estimate,
    double maxDifference);

/**
 * @brief 估计使 estimate 尽量贴合 reference 的 SE(3) 变换（Umeyama，不含尺度）。
 *
 * @param pairs 已关联的配对。
 * @return 成功时返回 T（满足 T * estimate ≈ reference）；点数不足或分布退化返回空。
 */
[[nodiscard]] std::optional<utils::Mat4> estimateAlignment(const std::vector<TrajectoryPair>& pairs);

/**
 * @brief 计算 ATE 与 RPE。
 *
 * @param reference 真值轨迹。
 * @param estimate 估计轨迹。
 * @param config 评测参数。
 * @return 成功时返回指标；失败时返回错误。
 */
[[nodiscard]] EvaluationOutcome evaluateTrajectory(const std::vector<TrajectorySample>& reference,
                                                   const std::vector<TrajectorySample>& estimate,
                                                   const EvaluationConfig& config = {});

/**
 * @brief 把评测结果渲染成可直接贴进报告的多行文本。
 * @param result 评测结果。
 * @param label 标题里使用的名字（通常是数据集名）。
 * @return 多行文本，末尾带换行。
 */
[[nodiscard]] std::string describeEvaluation(const EvaluationResult& result, const std::string& label);

}  // namespace sfc_slam::io
