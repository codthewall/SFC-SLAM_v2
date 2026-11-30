/**
 * @file test_optimization_pose_graph.cpp
 * @brief 位姿图后端验收：真值回捞、闭环边纠偏与异常输入。
 *
 * 位姿图是 P2 闭环的最后一步：闭环检测给出「当前帧 ↔ 历史关键帧」的相对位姿，
 * 位姿图要把它摊到整条链上，而不是只把末节点硬拽过去——否则相邻帧的相对位姿
 * 会全部被破坏，下一帧的 PnP 直接崩。所以这里的三个用例分别守住三件事：
 *
 *   1. 只有里程计边时，链条必须能被回捞到真值（求解器本身正确）；
 *   2. 加一条闭环边时，末节点的位移必须被摊薄到中间节点上（不是硬拽）；
 *   3. 下标越界的边必须报 kInvalidInput，而不是越界读内存。
 *
 * 场景用圆周轨迹：位置与朝向同时变化，不会退化成「只有平移」的简单配置。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include "optimization/optimizer.h"
#include "optimization/pose_graph.h"
#include "optimizer_scene.h"
#include "synthetic_geometry.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

constexpr std::size_t kNodeCount = 12;
constexpr double kCircleRadius = 2.0;
constexpr double kPi = 3.14159265358979323846;

/// 圆周上的真值位姿：每帧朝切线方向看，位置与朝向同时变化。
std::vector<utils::Mat4> truthPoses() {
  std::vector<utils::Mat4> poses;
  poses.reserve(kNodeCount);
  for (std::size_t index = 0; index < kNodeCount; ++index) {
    const double angle =
        2.0 * kPi * static_cast<double>(index) / static_cast<double>(kNodeCount);
    poses.push_back(makePose(0.0, 0.0, angle, Eigen::Vector3d(kCircleRadius * std::cos(angle), kCircleRadius * std::sin(angle), 1.0)));
  }
  return poses;
}

/// 里程计边：第 i-1 帧到第 i 帧的相对位姿，取真值（即理想里程计）。
std::vector<optimization::PoseGraphEdge> chainEdges(const std::vector<utils::Mat4>& poses) {
  std::vector<optimization::PoseGraphEdge> edges;
  for (std::size_t index = 1; index < poses.size(); ++index) {
    optimization::PoseGraphEdge edge;
    edge.from = index - 1;
    edge.to = index;
    edge.fromTo = utils::se3Relative(poses[index - 1], poses[index]);
    edge.weight = 1.0;
    edges.push_back(edge);
  }
  return edges;
}

/// 往边列表尾部追加一条链式边（第 index-1 → index 帧）。
void driftEdgesEmplace(std::vector<optimization::PoseGraphEdge>& edges, std::size_t index,
                       const utils::Mat4& measured) {
  optimization::PoseGraphEdge edge;
  edge.from = index - 1;
  edge.to = index;
  edge.fromTo = measured;
  edge.weight = 1.0;
  edges.push_back(edge);
}

/// 断言输出用的一行描述：平移差与旋转差。
std::string describeShift(const utils::Mat4& expected, const utils::Mat4& actual) {
  std::ostringstream text;
  text << "平移差 " << translationError(expected, actual) << " m，旋转差 "
       << rotationError(expected, actual) << " rad";
  return text.str();
}

/// 求解并取出结果；失败时把错误码写进断言。
optimization::PoseGraphResult solve(const std::vector<utils::Mat4>& initial,
                                    const std::vector<optimization::PoseGraphEdge>& edges) {
  const optimization::PoseGraphOutcome outcome =
      optimization::optimizePoseGraph(initial, edges, 0, optimization::OptimizerConfig{});
  const auto* result = std::get_if<optimization::PoseGraphResult>(&outcome);
  if (result == nullptr) {
    const auto& error = std::get<optimization::OptimizationError>(outcome);
    ADD_FAILURE() << "位姿图求解失败：" << error.describe();
    return optimization::PoseGraphResult{};
  }
  return *result;
}

/// 只在旋转上叠加一个偏航偏差，平移原样保留（用于模拟链式边的角度累积误差）。
utils::Mat4 withYawBias(const utils::Mat4& pose, double yaw) {
  utils::Mat4 biased = pose;
  const Eigen::Matrix3d rotation =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()).toRotationMatrix();
  biased.block<3, 3>(0, 0) = rotation * pose.block<3, 3>(0, 0);
  return biased;
}

}  // namespace
/// 仅有里程计边时，扰动的初值必须被回捞到真值。
TEST(PoseGraph, RecoversTruthFromOdometryChain) {
  const std::vector<utils::Mat4> truth = truthPoses();
  const std::vector<optimization::PoseGraphEdge> edges = chainEdges(truth);

  DeterministicRandom random(20261129);
  std::vector<utils::Mat4> initial;
  initial.reserve(truth.size());
  initial.push_back(truth.front());
  for (std::size_t index = 1; index < truth.size(); ++index) {
    initial.push_back(perturbPose(truth[index], 0.05, 0.02, random));
  }

  const optimization::PoseGraphResult result = solve(initial, edges);
  ASSERT_EQ(result.poses.size(), truth.size());
  EXPECT_LT(result.finalChi2, result.initialChi2);
  EXPECT_TRUE(result.converged);
  for (std::size_t index = 1; index < truth.size(); ++index) {
    EXPECT_LT(translationError(truth[index], result.poses[index]), 1e-3)
        << "第 " << index << " 帧平移没回捞：" << describeShift(truth[index], result.poses[index]);
    EXPECT_LT(rotationError(truth[index], result.poses[index]), 1e-3)
        << "第 " << index << " 帧旋转没回捞";
  }
}

/// 里程计漂移累积后，闭环边要把修正摊到整条链上，而不是只把末节点硬拽过去。
TEST(PoseGraph, LoopEdgeSpreadsCorrectionAlongChain) {
  const std::vector<utils::Mat4> truth = truthPoses();

  // 里程计每步多走 1 cm（世界 x 方向），末帧累积 11 cm；链条边与这些漂移位姿自洽。
  // 偏置写在**世界系**里：若写在相机系，绕圆周一圈时方向会互相抵消，反而漂不起来。
  constexpr double kBiasMeters = 0.01;
  std::vector<utils::Mat4> drifted;
  std::vector<optimization::PoseGraphEdge> edges;
  for (std::size_t index = 0; index < truth.size(); ++index) {
    drifted.push_back(utils::makeTransform(
        utils::rotationOf(truth[index]),
        utils::translationOf(truth[index]) +
            Eigen::Vector3d(kBiasMeters * static_cast<double>(index), 0.0, 0.0)));
    if (index > 0) {
      driftEdgesEmplace(edges, index, utils::se3Relative(drifted[index - 1], drifted[index]));
    }
  }

  // 闭环边给真值：它与偏移过的链条冲突，冲突量必须被摊薄。
  optimization::PoseGraphEdge loopEdge;
  loopEdge.from = 0;
  loopEdge.to = kNodeCount - 1;
  loopEdge.fromTo = utils::se3Relative(truth.front(), truth.back());
  loopEdge.weight = 4.0;
  edges.push_back(loopEdge);

  const optimization::PoseGraphResult result = solve(drifted, edges);
  ASSERT_EQ(result.poses.size(), truth.size());
  EXPECT_LT(result.finalChi2, result.initialChi2);

  const double lastBefore = translationError(truth.back(), drifted.back());
  const double lastAfter = translationError(truth.back(), result.poses.back());
  EXPECT_GT(lastBefore, 0.05);
  EXPECT_LT(lastAfter, lastBefore * 0.5)
      << "末节点没被闭环拉回：修正前 " << lastBefore << " m，修正后 " << lastAfter << " m";

  // 漂移是被摊到整条链上，而不是只把末节点单独挪过去：
  // 逐节点平均误差必须显著下降，且单个节点的修正不得大到把链条折断。
  double sumBefore = 0.0;
  double sumAfter = 0.0;
  for (std::size_t index = 1; index < kNodeCount; ++index) {
    sumBefore += translationError(truth[index], drifted[index]);
    sumAfter += translationError(truth[index], result.poses[index]);
  }
  // 一条闭环边对 11 条链式边做最小二乘时，链条会顶回来一部分（实测约降 40%），
  // 所以这里只要求「显著下降」，不要求把漂移归零——归零要靠多条闭环边。
  EXPECT_LT(sumAfter, sumBefore * 0.6)
      << "整链漂移没有显著下降：修正前 " << sumBefore << " m，修正后 " << sumAfter << " m";

  const double middleShift = translationError(drifted[kNodeCount / 2], result.poses[kNodeCount / 2]);
  EXPECT_GT(middleShift, 1e-3) << "中间节点一步没动，说明闭环只拽了末节点";
  EXPECT_LT(middleShift, 0.1) << "中间节点被拽动过大，位姿图把链条扭断了";
}

/// 边下标越界必须报 kInvalidInput，而不是越界读。
TEST(PoseGraph, RejectsOutOfRangeEdge) {
  const std::vector<utils::Mat4> poses = truthPoses();
  std::vector<optimization::PoseGraphEdge> edges = chainEdges(poses);
  edges.push_back(optimization::PoseGraphEdge{
      0, poses.size() + 3, utils::identityTransform(), 1.0});

  const optimization::PoseGraphOutcome outcome =
      optimization::optimizePoseGraph(poses, edges, 0, optimization::OptimizerConfig{});
  const auto* error = std::get_if<optimization::OptimizationError>(&outcome);
  ASSERT_NE(error, nullptr) << "越界边没有被拒绝";
  EXPECT_EQ(error->code, optimization::OptimizationErrorCode::kInvalidInput);
}

/**
 * @brief 闭环边的旋转权重必须真的只管旋转，不能顺手把平移一起放开。
 *
 * 构造：链式边统一带 0.5° 的偏航偏差，积分到末节点约 5.5°；再给一条闭环边，
 * 它的平移是准的、旋转也是准的。三组解对比——不加闭环、加闭环且旋转权重 1.0、
 * 加闭环但旋转权重 0——第一组的旋转误差就是「只靠链式边」的基线。
 *
 * 期望：旋转权重为 0 时，闭环只把平移拉回来，末节点的旋转仍贴着链式边的结果；
 * 权重为 1 时旋转也被修回来。这就是「只信闭环的平移、不信它的转角」的语义。
 */
TEST(PoseGraph, RotationWeightKeepsBadLoopRotationOutOfTheChain) {
  const std::vector<utils::Mat4> truth = truthPoses();
  constexpr double kYawBias = 3.0 * kPi / 180.0;

  std::vector<optimization::PoseGraphEdge> edges;
  for (std::size_t index = 1; index < truth.size(); ++index) {
    optimization::PoseGraphEdge edge;
    edge.from = index - 1;
    edge.to = index;
    edge.fromTo = withYawBias(utils::se3Relative(truth[index - 1], truth[index]), kYawBias);
    edge.weight = 1.0;
    edges.push_back(edge);
  }

  optimization::PoseGraphEdge loop;
  loop.from = 0;
  loop.to = truth.size() - 1;
  loop.fromTo = utils::se3Relative(truth.front(), truth.back());
  loop.weight = 4.0;

  std::vector<optimization::PoseGraphEdge> trusted = edges;
  trusted.push_back(loop);

  std::vector<optimization::PoseGraphEdge> translationOnly = edges;
  optimization::PoseGraphEdge translationOnlyLoop = loop;
  translationOnlyLoop.rotationWeight = 0.0;
  translationOnly.push_back(translationOnlyLoop);

  const optimization::PoseGraphResult baseline = solve(truth, edges);
  const optimization::PoseGraphResult withRotation = solve(truth, trusted);
  const optimization::PoseGraphResult withoutRotation = solve(truth, translationOnly);

  const std::size_t last = truth.size() - 1;
  const double rotationBaseline = rotationError(truth[last], baseline.poses[last]);
  const double rotationTrusted = rotationError(truth[last], withRotation.poses[last]);
  const double rotationIgnored = rotationError(truth[last], withoutRotation.poses[last]);
  const double translationBaseline = translationError(truth[last], baseline.poses[last]);
  const double translationTrusted = translationError(truth[last], withRotation.poses[last]);
  const double translationIgnored = translationError(truth[last], withoutRotation.poses[last]);

  EXPECT_GT(rotationBaseline, 0.05) << "链式偏差没积起来，场景不成立";
  EXPECT_GT(translationBaseline, 0.05) << "链式平移偏差没积起来，场景不成立";

  // 两种权重都该把平移拉回来。
  EXPECT_LT(translationTrusted, translationBaseline * 0.7)
      << "旋转权重 1.0 时平移没被修好：" << translationTrusted << " m";
  EXPECT_LT(translationIgnored, translationBaseline * 0.7)
      << "旋转权重 0 时平移没被修好：" << translationIgnored << " m";

  // 旋转权重 1.0：闭环的转角被采信，末节点旋转明显修正。
  EXPECT_LT(rotationTrusted, rotationBaseline * 0.7)
      << "旋转权重 1.0 时转角没被拉回：" << rotationTrusted << " rad";

  // 旋转权重 0：闭环的转角被忽略，末节点旋转停在链式结果附近。
  EXPECT_GT(rotationIgnored, rotationTrusted + 0.01)
      << "旋转权重 0 与 1.0 的结果几乎一样，权重没生效：" << rotationIgnored << " rad";
  EXPECT_GT(rotationIgnored, rotationBaseline * 0.85)
      << "旋转权重 0 时转角被意外修好了：" << rotationIgnored << " rad";
}
}  // namespace sfc_slam::test
