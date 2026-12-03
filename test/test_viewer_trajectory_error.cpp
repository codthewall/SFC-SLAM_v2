#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include "system/system_observation.h"
#include "utils/se3.h"
#include "viewer/trajectory_error.h"

namespace sfc_slam::viewer {
namespace {

/// 25°，转成弧度。不用 M_PI：MSVC 的 <cmath> 默认不导出它。
constexpr double kOffsetYawRadians = 25.0 * 3.14159265358979323846 / 180.0;

/// 测试里用的刚性偏移：绕 z 转 25°、再平移 (1.5, -0.8, 0.35)。
/// 首帧单点对齐能把这个「凑巧」消掉，但只有最小二乘才能在整条轨迹上成立——
/// 所以下面有一层噪声用例专门区分两者。
utils::Mat4 rigidOffset() {
  utils::Mat4 offset = utils::identityTransform();
  offset.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(kOffsetYawRadians, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  offset.block<3, 1>(0, 3) = Eigen::Vector3d(1.5, -0.8, 0.35);
  return offset;
}

/// 造一条真值轨迹：沿 x 前进、绕 z 缓慢摆动，20 个采样、间隔 0.1 s。
std::vector<utils::Mat4> makeTruth(int count) {
  std::vector<utils::Mat4> truth;
  truth.reserve(static_cast<std::size_t>(count));
  for (int index = 0; index < count; ++index) {
    const double travel = 0.05 * static_cast<double>(index);
    const double yaw = 0.3 * std::sin(0.2 * static_cast<double>(index));
    utils::Mat4 pose = utils::identityTransform();
    pose.block<3, 3>(0, 0) =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pose.block<3, 1>(0, 3) = Eigen::Vector3d(travel, 0.4 * travel, 0.0);
    truth.push_back(pose);
  }
  return truth;
}

/// 把真值写成 TUM 的 groundtruth.txt（八列）。
void writeGroundTruth(const std::filesystem::path& directory,
                      const std::vector<utils::Mat4>& truth) {
  std::ofstream stream(directory / "groundtruth.txt");
  stream.setf(std::ios::fixed);
  stream.precision(9);
  for (std::size_t index = 0; index < truth.size(); ++index) {
    const Eigen::Quaterniond quaternion(truth[index].block<3, 3>(0, 0));
    const Eigen::Vector3d translation = truth[index].block<3, 1>(0, 3);
    stream << 0.1 * static_cast<double>(index) << ' ' << translation.x() << ' '
           << translation.y() << ' ' << translation.z() << ' ' << quaternion.x() << ' '
           << quaternion.y() << ' ' << quaternion.z() << ' ' << quaternion.w() << '\n';
  }
}

/// 估计位姿：真值左乘偏移的逆（即 X_est = T⁻¹ · X_gt），可选叠一点噪声。
system::FrameObservation makeObservation(std::size_t index, const utils::Mat4& truth,
                                         const utils::Mat4& offset, double noiseMeters) {
  system::FrameObservation observation;
  observation.frameIndex = index;
  observation.timestamp = 0.1 * static_cast<double>(index);
  observation.hasPose = true;
  observation.poseWorldToCamera = offset.inverse() * truth;
  if (noiseMeters != 0.0) {
    // 固定方向的偏移：模拟「位姿整体偏了一点」，而不是随机抖动。
    // 随机抖动会在最小二乘里被平均掉，测不出对齐有没有把系统偏差吃掉。
    const double phase = static_cast<double>(index) * 0.7;
    observation.poseWorldToCamera.block<3, 1>(0, 3) +=
        Eigen::Vector3d(noiseMeters * std::sin(phase), noiseMeters * std::cos(phase), 0.0);
  }
  return observation;
}

class TrajectoryErrorMeterTest : public ::testing::Test {
 protected:
  void SetUp() override {
    mDirectory = std::filesystem::temp_directory_path() / "sfc_slam_viewer_error_test";
    std::filesystem::remove_all(mDirectory);
    std::filesystem::create_directories(mDirectory);
  }
  void TearDown() override { std::filesystem::remove_all(mDirectory); }

  std::filesystem::path mDirectory;
};

}  // namespace

TEST_F(TrajectoryErrorMeterTest, LoadsGroundTruthFromDatasetDirectory) {
  writeGroundTruth(mDirectory, makeTruth(20));
  TrajectoryErrorMeter meter;
  EXPECT_TRUE(meter.load(QString::fromStdString(mDirectory.string())));
  EXPECT_TRUE(meter.hasGroundTruth());
  EXPECT_FALSE(meter.hasError());
}

TEST_F(TrajectoryErrorMeterTest, MissingGroundTruthIsReportedNotFatal) {
  TrajectoryErrorMeter meter;
  EXPECT_FALSE(meter.load(QString::fromStdString(mDirectory.string())));
  EXPECT_FALSE(meter.hasGroundTruth());
}

/// 无噪声的理想情形：对齐正确时每帧误差都应当接近 0。
TEST_F(TrajectoryErrorMeterTest, LeastSquaresAlignmentDrivesErrorToZero) {
  const std::vector<utils::Mat4> truth = makeTruth(20);
  writeGroundTruth(mDirectory, truth);
  const utils::Mat4 offset = rigidOffset();

  TrajectoryErrorMeter meter;
  ASSERT_TRUE(meter.load(QString::fromStdString(mDirectory.string())));
  for (std::size_t index = 0; index < truth.size(); ++index) {
    meter.observe(makeObservation(index, truth[index], offset, 0.0));
  }

  EXPECT_TRUE(meter.hasError());
  EXPECT_LT(meter.currentErrorMeters(), 1.0e-6);
  EXPECT_LT(meter.maxErrorMeters(), 1.0e-6);
  // 灰线应当覆盖已走过的时间，而不是整条真值提前画出来。
  EXPECT_GT(meter.groundTruthPoints().size(), std::size_t(1));
}

/**
 * 首帧对齐 vs 最小二乘的判据：给一条「首帧凑巧对齐、之后逐渐偏离」的轨迹。
 *
 * 这里让噪声随帧号线性增长，等价于轨迹漂移。首帧对齐会把这个漂移整个吃进误差，
 * 最小二乘会把对齐放在整段的中点，误差峰值被压到一半左右。旧实现（首帧固定）
 * 在 fr1_desk2 上就是这样把峰值从 114 mm 放大到 165 mm 的。
 */
TEST_F(TrajectoryErrorMeterTest, LeastSquaresBeatsFirstFrameAlignmentOnDrift) {
  const int count = 120;
  const std::vector<utils::Mat4> truth = makeTruth(count);
  writeGroundTruth(mDirectory, truth);
  const utils::Mat4 offset = rigidOffset();

  TrajectoryErrorMeter meter;
  ASSERT_TRUE(meter.load(QString::fromStdString(mDirectory.string())));
  for (int index = 0; index < count; ++index) {
    // 漂移：每帧在 y 方向多偏 0.3 mm，120 帧累计 36 mm。
    const double drift = 0.0003 * static_cast<double>(index);
    system::FrameObservation observation =
        makeObservation(static_cast<std::size_t>(index), truth[static_cast<std::size_t>(index)],
                        offset, 0.0);
    observation.poseWorldToCamera.block<3, 1>(0, 3).y() += drift;
    meter.observe(observation);
  }

  // 线性漂移下，最小二乘把常量偏移放在中点，末帧残差约为总漂移的一半。
  const double totalDrift = 0.0003 * static_cast<double>(count - 1);
  EXPECT_LT(meter.maxErrorMeters(), totalDrift);
  EXPECT_GT(meter.maxErrorMeters(), 0.4 * totalDrift);
}

/**
 * 退化保护：真值几乎是一条直线时旋转不可辨识，SVD 会给任意转角。
 * 这一条要求实现keep住上一次的解（初值 = 首帧对齐），而不是被 SVD 转飞。
 */
TEST_F(TrajectoryErrorMeterTest, DegenerateGeometryKeepsPreviousAlignment) {
  // 全部采样点完全相同 → 协方差为零，第二奇异值也是零。
  std::vector<utils::Mat4> truth(20, utils::identityTransform());
  writeGroundTruth(mDirectory, truth);
  const utils::Mat4 offset = rigidOffset();

  TrajectoryErrorMeter meter;
  ASSERT_TRUE(meter.load(QString::fromStdString(mDirectory.string())));
  for (std::size_t index = 0; index < truth.size(); ++index) {
    meter.observe(makeObservation(index, truth[index], offset, 0.0));
  }

  // 没有真实几何信息，但对齐保持首帧解，误差仍应为 0（估计就是真值的刚体变换）。
  EXPECT_TRUE(meter.hasError());
  EXPECT_LT(meter.currentErrorMeters(), 1.0e-6);
}

/// 容忍时间戳关联窗口之外的帧：配不上就不参与统计，不能拿最近的一帧硬凑。
TEST_F(TrajectoryErrorMeterTest, FramesOutsideAssociationWindowAreIgnored) {
  const std::vector<utils::Mat4> truth = makeTruth(20);
  writeGroundTruth(mDirectory, truth);
  const utils::Mat4 offset = rigidOffset();

  TrajectoryErrorMeter meter;
  ASSERT_TRUE(meter.load(QString::fromStdString(mDirectory.string())));
  meter.observe(makeObservation(0, truth[0], offset, 0.0));
  EXPECT_TRUE(meter.hasError());
  const double errorBefore = meter.currentErrorMeters();

  system::FrameObservation stray = makeObservation(5, truth[5], offset, 0.0);
  // 落在 1.0 s 与 1.1 s 两个采样正中间（各差 50 ms），远超 20 ms 容差。
  stray.timestamp = 1.05;
  meter.observe(stray);

  EXPECT_DOUBLE_EQ(meter.currentErrorMeters(), errorBefore);
}

}  // namespace sfc_slam::viewer
