/**
 * @file test_trajectory_smoother.cpp
 * @brief 轨迹级常速 RTS 平滑的验收：抖动变小、真运动保留、端点与旋转不动。
 *
 * 为什么单独开文件：平滑是 io 层的一块独立行为（和「读写轨迹」「评测」无关），
 * 而且它的判据是统计性的（噪声谱被压低多少），需要自己的合成序列构造器。
 */

#include <gtest/gtest.h>

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <vector>

#include "io/trajectory_smoother.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam::test {
namespace {

/// 确定性噪声：固定的伪随机序列，避免测试依赖随机种子。
double deterministicNoise(std::size_t index, std::size_t salt) {
  const double raw = static_cast<double>((index * 2654435761u + salt * 40503u) % 2001u);
  return (raw / 1000.0) - 1.0;  // [-1, 1]
}

/// 在一条直线匀速轨迹上叠加逐帧噪声（只动 x）。
std::vector<io::TrajectorySample> noisyLine(std::size_t count, double speed, double jitter) {
  std::vector<io::TrajectorySample> samples;
  samples.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    io::TrajectorySample sample;
    sample.timestamp = static_cast<double>(index) * 0.03;
    const double x = speed * static_cast<double>(index) + jitter * deterministicNoise(index, 7);
    sample.pose = utils::makeTransform(Eigen::Matrix3d::Identity(), Eigen::Vector3d(x, 0.0, 0.0));
    samples.push_back(sample);
  }
  return samples;
}

/// 相邻差分的 RMS（等价于 TUM 的逐帧增量误差，但对着已知真值）。
double stepErrorRms(const std::vector<io::TrajectorySample>& samples, double trueStep) {
  if (samples.size() < 2) {
    return 0.0;
  }
  double sum = 0.0;
  for (std::size_t index = 1; index < samples.size(); ++index) {
    const double step = samples[index].pose(0, 3) - samples[index - 1].pose(0, 3);
    const double error = step - trueStep;
    sum += error * error;
  }
  return std::sqrt(sum / static_cast<double>(samples.size() - 1));
}

}  // namespace

TEST(TrajectorySmoother, ReducesStepErrorOnConstantVelocityMotion) {
  const std::vector<io::TrajectorySample> raw = noisyLine(400, 0.01, 0.008);
  const std::vector<io::TrajectorySample> smoothed = io::smoothTrajectory(raw);
  ASSERT_EQ(smoothed.size(), raw.size());

  const double before = stepErrorRms(raw, 0.01);
  const double after = stepErrorRms(smoothed, 0.01);
  EXPECT_GT(before, 0.005);    // 前提：原始序列确实抖
  EXPECT_LT(after, before * 0.6);  // 至少压掉 40%
}

TEST(TrajectorySmoother, KeepsTheOverallTrendInsteadOfFlattening) {
  const std::vector<io::TrajectorySample> raw = noisyLine(300, 0.01, 0.008);
  const std::vector<io::TrajectorySample> smoothed = io::smoothTrajectory(raw);

  // 终点必须跟着走：3 m 的直线走完还得在 3 m 附近，不能被平滑成一条平线。
  const double endRaw = raw.back().pose(0, 3);
  const double endSmoothed = smoothed.back().pose(0, 3);
  EXPECT_NEAR(endSmoothed, endRaw, 0.05);
  EXPECT_GT(endSmoothed, 2.5);
}

TEST(TrajectorySmoother, LeavesRotationAndTimestampsUntouched) {
  std::vector<io::TrajectorySample> raw = noisyLine(120, 0.005, 0.006);
  for (std::size_t index = 0; index < raw.size(); ++index) {
    const Eigen::AngleAxisd turn(0.02 * static_cast<double>(index), Eigen::Vector3d::UnitY());
    raw[index].pose = utils::makeTransform(turn.toRotationMatrix(),
                                           Eigen::Vector3d(0.005 * static_cast<double>(index), 0.0, 0.0));
  }
  const std::vector<io::TrajectorySample> smoothed = io::smoothTrajectory(raw);
  ASSERT_EQ(smoothed.size(), raw.size());
  for (std::size_t index = 0; index < raw.size(); ++index) {
    EXPECT_DOUBLE_EQ(smoothed[index].timestamp, raw[index].timestamp);
    const double rotationDelta = (smoothed[index].pose.block<3, 3>(0, 0) -
                                  raw[index].pose.block<3, 3>(0, 0))
                                     .norm();
    EXPECT_LT(rotationDelta, 1e-12);
  }
}

TEST(TrajectorySmoother, SortingIsByTimestampAndOutputIsStable) {
  std::vector<io::TrajectorySample> raw = noisyLine(60, 0.01, 0.004);
  std::vector<io::TrajectorySample> shuffled;
  for (std::size_t index = 0; index < raw.size(); ++index) {
    shuffled.push_back(raw[(index * 7) % raw.size()]);
  }
  const std::vector<io::TrajectorySample> smoothed = io::smoothTrajectory(shuffled);
  ASSERT_EQ(smoothed.size(), shuffled.size());
  for (std::size_t index = 1; index < smoothed.size(); ++index) {
    EXPECT_LE(smoothed[index - 1].timestamp, smoothed[index].timestamp);
  }
  // 同样的输入应当给出同样的输出（无隐藏状态）。
  const std::vector<io::TrajectorySample> again = io::smoothTrajectory(shuffled);
  for (std::size_t index = 0; index < smoothed.size(); ++index) {
    EXPECT_DOUBLE_EQ(smoothed[index].pose(0, 3), again[index].pose(0, 3));
  }
}

TEST(TrajectorySmoother, PassesThroughShortOrInvalidInput) {
  const std::vector<io::TrajectorySample> two = noisyLine(2, 0.01, 0.005);
  EXPECT_EQ(io::smoothTrajectory(two).size(), two.size());

  std::vector<io::TrajectorySample> raw = noisyLine(50, 0.01, 0.005);
  io::TrajectorySmootherConfig invalid;
  invalid.positionSigmaMeters = 0.0;
  const std::vector<io::TrajectorySample> untouched = io::smoothTrajectory(raw, invalid);
  for (std::size_t index = 0; index < raw.size(); ++index) {
    EXPECT_DOUBLE_EQ(untouched[index].pose(0, 3), raw[index].pose(0, 3));
  }
}

TEST(TrajectorySmoother, BiggerPositionSigmaFollowsObservationsMoreClosely) {
  const std::vector<io::TrajectorySample> raw = noisyLine(200, 0.01, 0.01);
  io::TrajectorySmootherConfig tight;
  tight.positionSigmaMeters = 0.002;  // 更信观测 → 更贴原始噪声
  const std::vector<io::TrajectorySample> tightResult = io::smoothTrajectory(raw, tight);
  const std::vector<io::TrajectorySample> looseResult = io::smoothTrajectory(raw);

  double tightShift = 0.0;
  double looseShift = 0.0;
  for (std::size_t index = 0; index < raw.size(); ++index) {
    tightShift += std::abs(tightResult[index].pose(0, 3) - raw[index].pose(0, 3));
    looseShift += std::abs(looseResult[index].pose(0, 3) - raw[index].pose(0, 3));
  }
  EXPECT_LT(tightShift, looseShift);
}

}  // namespace sfc_slam::test
