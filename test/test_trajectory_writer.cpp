/**
 * @file test_trajectory_writer.cpp
 * @brief TUM 八列轨迹的格式化、落盘与读取。
 *
 * 重点在「写得出去、读得回来、含义不变」这条闭环：轨迹文件是全系统唯一对外
 * 的输出契约，格式一旦分叉，评测数字会静默地错，而不是报错。
 */

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace sfc_slam {
namespace {

using io::formatTrajectoryLine;
using io::parseTrajectoryFile;
using io::TrajectoryErrorCode;
using io::TrajectoryErrors;
using io::TrajectorySample;
using io::writeTrajectoryFile;

/// 六位小数带来的量化误差上限：位置按 1e-6 截断，往返比较留一个量级余量。
constexpr double kRoundTripToleranceMeters = 1e-5;
constexpr double kRoundTripToleranceRadians = 1e-6;

/// 临时文件：析构即删，避免测试之间互相污染。
class TempFile {
 public:
  explicit TempFile(std::string name)
      : mPath(std::filesystem::temp_directory_path() / ("sfc_slam_traj_" + name)) {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  ~TempFile() {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  TempFile(const TempFile&) = delete;
  TempFile& operator=(const TempFile&) = delete;

  [[nodiscard]] std::string path() const { return mPath.string(); }

  void writeText(const std::string& text) const {
    std::ofstream stream(mPath, std::ios::binary | std::ios::trunc);
    stream << text;
  }

 private:
  std::filesystem::path mPath;
};

/// 从一行文本里按空白切出字段。
std::vector<std::string> fieldsOf(const std::string& line) {
  std::vector<std::string> fields;
  std::istringstream stream(line);
  std::string field;
  while (stream >> field) {
    fields.push_back(field);
  }
  return fields;
}

/// 一条绕 Z 轴旋转 90°、平移 (1, 2, 3) 的位姿，四元数分量互不相同，便于查列序。
utils::Mat4 knownPose() {
  const Eigen::Matrix3d rotation(Eigen::AngleAxisd(0.5 * 3.14159265358979323846,
                                                  Eigen::Vector3d::UnitZ()));
  return utils::makeTransform(rotation, Eigen::Vector3d(1.0, 2.0, 3.0));
}

/// 取解析结果里的采样列表；失败时直接让测试失败并打印原因。
std::vector<TrajectorySample> parseOk(const std::string& path) {
  const auto outcome = parseTrajectoryFile(path);
  if (const auto* errors = std::get_if<TrajectoryErrors>(&outcome)) {
    ADD_FAILURE() << "解析失败：" << (errors->empty() ? "空错误列表" : errors->front().describe());
    return {};
  }
  return std::get<std::vector<TrajectorySample>>(outcome);
}

/// 取解析结果里的错误列表；意外成功时让测试失败。
TrajectoryErrors parseErrors(const std::string& path) {
  const auto outcome = parseTrajectoryFile(path);
  if (const auto* samples = std::get_if<std::vector<TrajectorySample>>(&outcome)) {
    ADD_FAILURE() << "本应解析失败，却读出了 " << samples->size() << " 条采样";
    return {};
  }
  return std::get<TrajectoryErrors>(outcome);
}

TEST(TrajectoryWriter, FormatsEightTumColumns) {
  const std::string line = formatTrajectoryLine(TrajectorySample{12.5, knownPose()});
  const std::vector<std::string> fields = fieldsOf(line);
  ASSERT_EQ(fields.size(), 8u) << "TUM 轨迹每行必须是 8 列：" << line;
  EXPECT_EQ(fields[0], "12.500000");
  EXPECT_EQ(fields[1], "1.000000");
  EXPECT_EQ(fields[2], "2.000000");
  EXPECT_EQ(fields[3], "3.000000");
}

TEST(TrajectoryWriter, WritesQuaternionInTumColumnOrder) {
  // 绕 Z 轴 90°：qx=0、qy=0、qz=0.707107、qw=0.707107。顺序写反仍是一个模为 1
  // 的四元数，PCA 上看不出异常，只有列序断言能钉住。
  const Eigen::Matrix3d rotation(
      Eigen::AngleAxisd(0.5 * 3.14159265358979323846, Eigen::Vector3d::UnitZ()));
  const utils::Mat4 pose = utils::makeTransform(rotation, Eigen::Vector3d::Zero());
  const std::vector<std::string> fields = fieldsOf(formatTrajectoryLine(TrajectorySample{0.0, pose}));
  ASSERT_EQ(fields.size(), 8u);
  EXPECT_EQ(fields[4], "0.000000") << "第 5 列应是 qx";
  EXPECT_EQ(fields[5], "0.000000") << "第 6 列应是 qy";
  EXPECT_EQ(fields[6], "0.707107") << "第 7 列应是 qz";
  EXPECT_EQ(fields[7], "0.707107") << "第 8 列应是 qw";
}

TEST(TrajectoryWriter, RoundTripPreservesPose) {
  TempFile file("round_trip.txt");
  const std::vector<TrajectorySample> samples{{0.0, utils::identityTransform()},
                                              {0.1, knownPose()}};
  ASSERT_EQ(writeTrajectoryFile(file.path(), samples), 2u);

  const std::vector<TrajectorySample> parsed = parseOk(file.path());
  ASSERT_EQ(parsed.size(), 2u);
  EXPECT_NEAR(parsed[1].timestamp, 0.1, kRoundTripToleranceRadians);
  const Eigen::Vector3d expected = utils::translationOf(knownPose());
  const Eigen::Vector3d actual = utils::translationOf(parsed[1].pose);
  EXPECT_LT((expected - actual).norm(), kRoundTripToleranceMeters);
  const Eigen::AngleAxisd delta(utils::rotationOf(knownPose()).transpose() *
                                utils::rotationOf(parsed[1].pose));
  EXPECT_LT(std::abs(delta.angle()), kRoundTripToleranceRadians);
}

TEST(TrajectoryWriter, WriteCreatesMissingParentDirectories) {
  const std::filesystem::path directory =
      std::filesystem::temp_directory_path() / "sfc_slam_traj_nested" / "inner";
  std::error_code ignored;
  std::filesystem::remove_all(directory, ignored);
  const std::string path = (directory / "trajectory.txt").string();

  const std::vector<TrajectorySample> samples{{0.0, utils::identityTransform()}};
  EXPECT_EQ(writeTrajectoryFile(path, samples), 1u);
  EXPECT_TRUE(std::filesystem::exists(path));
  std::filesystem::remove_all(std::filesystem::temp_directory_path() / "sfc_slam_traj_nested",
                              ignored);
}

TEST(TrajectoryWriter, EmptyPathWritesNothing) {
  const std::vector<TrajectorySample> samples{{0.0, utils::identityTransform()}};
  EXPECT_EQ(writeTrajectoryFile("", samples), 0u);
}

TEST(TrajectoryWriter, ParseSkipsCommentsAndBlankLines) {
  TempFile file("comments.txt");
  file.writeText("# 这是注释\n\n0.0 0 0 0 0 0 0 1\n\n   \n0.1 1 0 0 0 0 0 1\n");
  const std::vector<TrajectorySample> parsed = parseOk(file.path());
  ASSERT_EQ(parsed.size(), 2u);
  EXPECT_NEAR(parsed[0].timestamp, 0.0, 1e-12);
  EXPECT_NEAR(parsed[1].timestamp, 0.1, 1e-12);
}

TEST(TrajectoryWriter, ParseIgnoresExtraColumns) {
  // 有些工具会在八列后追加速度或协方差，多出来的列不该让解析失败。
  TempFile file("extra.txt");
  file.writeText("0.5 1 2 3 0 0 0 1 9.9 8.8\n");
  const std::vector<TrajectorySample> parsed = parseOk(file.path());
  ASSERT_EQ(parsed.size(), 1u);
  EXPECT_LT((utils::translationOf(parsed[0].pose) - Eigen::Vector3d(1, 2, 3)).norm(), 1e-9);
}

TEST(TrajectoryWriter, ParseRejectsTooFewFields) {
  TempFile file("short.txt");
  file.writeText("0.0 1 2 3\n");
  const TrajectoryErrors errors = parseErrors(file.path());
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, TrajectoryErrorCode::kParseError);
  EXPECT_NE(errors[0].describe().find("少于 8"), std::string::npos) << errors[0].describe();
}

TEST(TrajectoryWriter, ParseRejectsNonFiniteValue) {
  TempFile file("nan.txt");
  file.writeText("0.0 1 2 3 0 0 0 nan\n");
  const TrajectoryErrors errors = parseErrors(file.path());
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, TrajectoryErrorCode::kParseError);
  EXPECT_NE(errors[0].describe().find("不是有限数值"), std::string::npos) << errors[0].describe();
}

TEST(TrajectoryWriter, ParseRejectsDegenerateQuaternion) {
  // 全零四元数模为 0，归一化会得到 NaN。
  TempFile file("degenerate.txt");
  file.writeText("0.0 0 0 0 0 0 0 0\n");
  const TrajectoryErrors errors = parseErrors(file.path());
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, TrajectoryErrorCode::kInvalidPose);
  EXPECT_NE(errors[0].describe().find("偏离 1"), std::string::npos) << errors[0].describe();
}

TEST(TrajectoryWriter, ParseReportsEveryBadLine) {
  TempFile file("multi_bad.txt");
  file.writeText("bad line\n0.5 0 0 0 0 0 0 1\n0.6 1 2 3\n");
  const TrajectoryErrors errors = parseErrors(file.path());
  ASSERT_EQ(errors.size(), 2u) << "两行坏数据都应报出，而不是只报第一行";
  EXPECT_NE(errors[0].describe().find("第 1 行"), std::string::npos);
  EXPECT_NE(errors[1].describe().find("第 3 行"), std::string::npos);
}

TEST(TrajectoryWriter, ParseRejectsMissingFile) {
  const TrajectoryErrors errors = parseErrors("不存在的目录/trajectory.txt");
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, TrajectoryErrorCode::kFileNotFound);
}

TEST(TrajectoryWriter, ParseRejectsEmptyPath) {
  const TrajectoryErrors errors = parseErrors("");
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].code, TrajectoryErrorCode::kFileNotFound);
}

}  // namespace
}  // namespace sfc_slam
