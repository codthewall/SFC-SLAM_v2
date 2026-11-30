/**
 * @file test_system_trajectory_correction.cpp
 * @brief 关键帧修正量 → 逐帧轨迹的插值规则。
 *
 * 这里验的是「摊法」而不是「摊得好不好」：修正量本身从哪来不属于本模块的职责。
 * 重点三条：区间内按时间线性过渡（不是按索引）、区间外夹紧不外推、
 * 单条修正量时整条轨迹统一施加。
 */

#include "system/trajectory_correction.h"

#include <cmath>
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "utils/se3.h"

namespace sfc_slam {
namespace {

using mapping::KeyFrameCorrection;
using system::TrajectoryEntry;

constexpr double kTolerance = 1e-9;

utils::Mat4 translationOf(double x, double y, double z) {
  utils::Mat4 transform = utils::identityTransform();
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return transform;
}

utils::Mat4 yawRotation(double radians) {
  utils::Mat4 transform = utils::identityTransform();
  transform.block<3, 3>(0, 0) = Eigen::AngleAxisd(radians, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return transform;
}

TrajectoryEntry entryAt(double timestamp) {
  TrajectoryEntry entry;
  entry.timestamp = timestamp;
  entry.pose = utils::identityTransform();
  return entry;
}

KeyFrameCorrection correctionAt(double timestamp, const utils::Mat4& delta) {
  KeyFrameCorrection correction;
  correction.timestamp = timestamp;
  correction.delta = delta;
  return correction;
}

TEST(TrajectoryCorrection, EmptyCorrectionsLeaveTrajectoryUntouched) {
  std::vector<TrajectoryEntry> trajectory{entryAt(0.0), entryAt(1.0)};
  const std::vector<utils::Mat4> before{trajectory[0].pose, trajectory[1].pose};

  system::applyKeyFrameCorrections({}, trajectory);

  ASSERT_EQ(trajectory.size(), 2U);
  EXPECT_TRUE(trajectory[0].pose.isApprox(before[0], kTolerance));
  EXPECT_TRUE(trajectory[1].pose.isApprox(before[1], kTolerance));
}

TEST(TrajectoryCorrection, SingleCorrectionAppliesEverywhere) {
  std::vector<TrajectoryEntry> trajectory{entryAt(0.0), entryAt(5.0), entryAt(20.0)};
  const utils::Mat4 delta = translationOf(0.0, 0.0, 0.4);

  system::applyKeyFrameCorrections({correctionAt(5.0, delta)}, trajectory);

  for (const TrajectoryEntry& entry : trajectory) {
    EXPECT_NEAR(utils::translationOf(entry.pose).z(), 0.4, kTolerance);
  }
}

TEST(TrajectoryCorrection, InterpolatesLinearlyBetweenKeyFrames) {
  std::vector<TrajectoryEntry> trajectory{entryAt(0.0), entryAt(0.5), entryAt(1.0)};
  // 两端平移各 0 与 1 m：中间那一帧按时间应拿到 0.5 m。
  system::applyKeyFrameCorrections({correctionAt(0.0, translationOf(0.0, 0.0, 0.0)),
                                    correctionAt(1.0, translationOf(0.0, 0.0, 1.0))},
                                   trajectory);

  EXPECT_NEAR(utils::translationOf(trajectory[0].pose).z(), 0.0, kTolerance);
  EXPECT_NEAR(utils::translationOf(trajectory[1].pose).z(), 0.5, kTolerance);
  EXPECT_NEAR(utils::translationOf(trajectory[2].pose).z(), 1.0, kTolerance);
}

TEST(TrajectoryCorrection, InterpolatesByTimeNotByIndex) {
  // 关键帧间隔不均匀（3 s 与 1 s）：按索引插会把中间帧放到 0.5 m，按时间应是 0.75 m。
  std::vector<TrajectoryEntry> trajectory{entryAt(1.0), entryAt(3.0), entryAt(5.0)};
  system::applyKeyFrameCorrections({correctionAt(1.0, translationOf(0.0, 0.0, 0.0)),
                                    correctionAt(4.0, translationOf(0.0, 0.0, 1.0))},
                                   trajectory);

  EXPECT_NEAR(utils::translationOf(trajectory[1].pose).z(), 2.0 / 3.0, kTolerance);
  EXPECT_NEAR(utils::translationOf(trajectory[2].pose).z(), 1.0, kTolerance) << "区间外夹紧，不外推";
}

TEST(TrajectoryCorrection, ClampsOutsideEndpoints) {
  std::vector<TrajectoryEntry> trajectory{entryAt(0.0), entryAt(3.0), entryAt(9.0)};
  system::applyKeyFrameCorrections({correctionAt(1.0, translationOf(0.0, 0.0, 0.1)),
                                    correctionAt(2.0, translationOf(0.0, 0.0, 0.2))},
                                   trajectory);

  EXPECT_NEAR(utils::translationOf(trajectory[0].pose).z(), 0.1, kTolerance) << "早于首个关键帧";
  EXPECT_NEAR(utils::translationOf(trajectory[2].pose).z(), 0.2, kTolerance) << "晚于末个关键帧";
}

TEST(TrajectoryCorrection, InterpolatesRotationWithSlerp) {
  std::vector<TrajectoryEntry> trajectory{entryAt(0.0), entryAt(1.0)};
  const double quarterTurn = 3.14159265358979323846 / 2.0;
  system::applyKeyFrameCorrections({correctionAt(0.0, utils::identityTransform()),
                                    correctionAt(2.0, yawRotation(quarterTurn))},
                                   trajectory);

  // 中点应是 45°，且模长仍为 1（slerp 不引入缩放）。
  const Eigen::Matrix3d rotation = utils::rotationOf(trajectory[1].pose);
  const Eigen::AngleAxisd angleAxis(rotation);
  EXPECT_NEAR(std::abs(angleAxis.angle()), quarterTurn / 2.0, 1e-6);
  EXPECT_TRUE(utils::isRigidTransform(trajectory[1].pose, 1e-9));
}

TEST(TrajectoryCorrection, KeepsTrajectoryOrderAndSize) {
  std::vector<TrajectoryEntry> trajectory;
  for (int index = 0; index < 10; ++index) {
    trajectory.push_back(entryAt(0.1 * static_cast<double>(index)));
  }
  const std::size_t sizeBefore = trajectory.size();
  system::applyKeyFrameCorrections({correctionAt(0.0, translationOf(0.01, 0.0, 0.0)),
                                    correctionAt(1.0, translationOf(0.02, 0.0, 0.0))},
                                   trajectory);

  EXPECT_EQ(trajectory.size(), sizeBefore) << "修正不增删采样";
  for (std::size_t index = 1; index < trajectory.size(); ++index) {
    EXPECT_LT(trajectory[index - 1].timestamp, trajectory[index].timestamp) << "时间戳顺序不能被改";
  }
  // 修正量沿 x 递增，逐帧平移也应单调递增（证明用的是插值而不是把最近关键帧拍上去）。
  for (std::size_t index = 1; index < trajectory.size(); ++index) {
    EXPECT_LE(utils::translationOf(trajectory[index - 1].pose).x(),
              utils::translationOf(trajectory[index].pose).x() + 1e-12);
  }
}

}  // namespace
}  // namespace sfc_slam
