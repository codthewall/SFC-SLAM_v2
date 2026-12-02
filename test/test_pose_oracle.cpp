/**
 * @file test_pose_oracle.cpp
 * @brief 真值轨迹的时间戳插值（oracle 位姿注入的取数层）。
 *
 * oracle 注入的全部结论都建立在「插值出来的真值位姿确实等于该时刻的真值」上：
 * 平移错一厘米、旋转错半度，都会直接变成被测端的误差，看起来像是估计变差了。
 * 所以这里逐项钉住平移线性、旋转球面、范围外不插值。
 */

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <vector>

#include "io/pose_oracle.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

/// 造一条采样：世界原点沿 x 轴匀速前进，姿态绕 z 轴匀速转。
io::TrajectorySample makeSample(double timestamp, double x, double yawRadians) {
  io::TrajectorySample sample;
  sample.timestamp = timestamp;
  sample.pose = utils::identityTransform();
  sample.pose.block<3, 1>(0, 3) = Eigen::Vector3d(x, 0.0, 0.0);
  const Eigen::AngleAxisd rotation(yawRadians, Eigen::Vector3d::UnitZ());
  sample.pose.block<3, 3>(0, 0) = rotation.toRotationMatrix();
  return sample;
}

TEST(IOposeOracle, 空采样返回空) {
  const std::vector<io::TrajectorySample> samples;
  EXPECT_FALSE(io::interpolatePose(samples, 1.0).has_value());
}

TEST(IOposeOracle, 范围之外不外插) {
  const std::vector<io::TrajectorySample> samples{makeSample(1.0, 0.0, 0.0), makeSample(2.0, 1.0, 0.0)};
  EXPECT_FALSE(io::interpolatePose(samples, 0.9).has_value());
  EXPECT_FALSE(io::interpolatePose(samples, 2.1).has_value());
}

TEST(IOposeOracle, 采样点上返回原采样) {
  const std::vector<io::TrajectorySample> samples{makeSample(1.0, 0.0, 0.0), makeSample(2.0, 1.0, 0.5)};
  const auto pose = io::interpolatePose(samples, 2.0);
  ASSERT_TRUE(pose.has_value());
  EXPECT_NEAR((*pose)(0, 3), 1.0, 1e-12);
  EXPECT_NEAR(Eigen::AngleAxisd(pose->block<3, 3>(0, 0)).angle(), 0.5, 1e-9);
}

TEST(IOposeOracle, 平移按时间线性插值) {
  const std::vector<io::TrajectorySample> samples{makeSample(1.0, 0.0, 0.0), makeSample(2.0, 1.0, 0.0)};
  const auto pose = io::interpolatePose(samples, 1.25);
  ASSERT_TRUE(pose.has_value());
  EXPECT_NEAR((*pose)(0, 3), 0.25, 1e-12);
}

TEST(IOposeOracle, 旋转走球面插值而不是矩阵线性插值) {
  const double quarter = 0.5 * std::acos(-1.0);
  const std::vector<io::TrajectorySample> samples{makeSample(1.0, 0.0, 0.0), makeSample(2.0, 0.0, quarter)};
  const auto pose = io::interpolatePose(samples, 1.5);
  ASSERT_TRUE(pose.has_value());
  // 球面插值一半角度恰为 45°；矩阵线性插值只会得到 41.4°。
  const double angle = Eigen::AngleAxisd(pose->block<3, 3>(0, 0)).angle();
  EXPECT_NEAR(angle, 0.25 * std::acos(-1.0), 1e-9);
  // 旋转矩阵仍然正交归一：slerp 之后必须重新归一，否则后续投影会带尺度。
  const Eigen::Matrix3d rotation = pose->block<3, 3>(0, 0);
  EXPECT_NEAR((rotation * rotation.transpose() - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-12);
  EXPECT_NEAR(rotation.determinant(), 1.0, 1e-12);
}

}  // namespace
}  // namespace sfc_slam
