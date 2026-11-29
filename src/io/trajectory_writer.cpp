/**
 * @file trajectory_writer.cpp
 * @brief TUM 八列轨迹的格式化、落盘与读取。
 */

#include "io/trajectory_writer.h"

#include <spdlog/spdlog.h>

#include <Eigen/Geometry>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace sfc_slam::io {

namespace {

/// TUM 轨迹每行的字段数：时间戳 + 平移三 + 四元数四。
constexpr std::size_t kTrajectoryFieldCount = 8;

/// 四元数的模与 1 的允许偏差。超过它说明这一行不是合法的旋转表示。
constexpr double kQuaternionNormTolerance = 1e-3;

/// 按空白切分；连续空白不产生空字段。
std::vector<std::string> splitFields(const std::string& line) {
  std::vector<std::string> fields;
  std::istringstream stream(line);
  std::string field;
  while (stream >> field) {
    fields.push_back(field);
  }
  return fields;
}

/// 空行与 `#` 注释行不参与解析。
bool isSkippable(const std::string& line) {
  if (line.empty()) {
    return true;
  }
  const std::size_t first = line.find_first_not_of(" \t\r\n");
  return first == std::string::npos || line[first] == '#';
}

/// 解析单个数值；失败返回 false，不抛异常（解析错误走返回值）。
bool parseDouble(const std::string& text, double& value) {
  try {
    std::size_t consumed = 0;
    value = std::stod(text, &consumed);
  } catch (const std::exception&) {
    return false;
  }
  return std::isfinite(value);
}

/// 把 8 个字段解成一条采样；成功返回空，失败返回带行号的错误。
std::optional<TrajectoryError> parseSample(const std::vector<std::string>& fields,
                                           std::size_t lineNumber, TrajectorySample& sample) {
  std::vector<double> values(kTrajectoryFieldCount, 0.0);
  for (std::size_t index = 0; index < kTrajectoryFieldCount; ++index) {
    if (!parseDouble(fields[index], values[index])) {
      return TrajectoryError{TrajectoryErrorCode::kParseError,
                             "第 " + std::to_string(lineNumber) + " 行",
                             "字段 " + std::to_string(index + 1) + " 不是有限数值：" + fields[index]};
    }
  }

  // TUM 列序是 qx qy qz qw，Eigen 构造是 (w, x, y, z)——顺序写反的位姿看起来
  // 还挺像回事（模仍接近 1），但旋转完全不对，所以这里逐个具名。
  const Eigen::Quaterniond quaternion(values[7], values[4], values[5], values[6]);
  if (!std::isfinite(quaternion.squaredNorm()) ||
      std::abs(quaternion.squaredNorm() - 1.0) > kQuaternionNormTolerance) {
    return TrajectoryError{TrajectoryErrorCode::kInvalidPose,
                           "第 " + std::to_string(lineNumber) + " 行",
                           "四元数模偏离 1 过多，无法拼出旋转"};
  }

  const Eigen::Vector3d translation(values[1], values[2], values[3]);
  const utils::Mat4 pose = utils::makeTransform(quaternion.normalized().toRotationMatrix(), translation);
  if (!utils::isRigidTransform(pose)) {
    return TrajectoryError{TrajectoryErrorCode::kInvalidPose,
                           "第 " + std::to_string(lineNumber) + " 行", "拼出的位姿不是刚体变换"};
  }

  sample.timestamp = values[0];
  sample.pose = pose;
  return std::nullopt;
}

}  // namespace

std::string TrajectoryError::describe() const {
  if (field.empty()) {
    return message;
  }
  return field + "：" + message;
}

std::string formatTrajectoryLine(const TrajectorySample& sample) {
  const Eigen::Quaterniond quaternion(utils::rotationOf(sample.pose));
  const Eigen::Vector3d translation = utils::translationOf(sample.pose);
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << sample.timestamp << ' ' << translation.x() << ' '
         << translation.y() << ' ' << translation.z() << ' ' << quaternion.x() << ' '
         << quaternion.y() << ' ' << quaternion.z() << ' ' << quaternion.w();
  return stream.str();
}

std::size_t writeTrajectoryFile(const std::string& path,
                                const std::vector<TrajectorySample>& samples) {
  if (path.empty()) {
    spdlog::warn("Trajectory: 未配置轨迹输出路径，跳过写出");
    return 0;
  }
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::error_code ignored;
    std::filesystem::create_directories(target.parent_path(), ignored);
  }
  std::ofstream stream(target, std::ios::binary | std::ios::trunc);
  if (!stream) {
    spdlog::error("Trajectory: 轨迹文件无法写入：{}", path);
    return 0;
  }
  for (const TrajectorySample& sample : samples) {
    stream << formatTrajectoryLine(sample) << '\n';
  }
  return samples.size();
}

std::variant<std::vector<TrajectorySample>, TrajectoryErrors> parseTrajectoryFile(
    const std::string& path) {
  if (path.empty()) {
    return TrajectoryErrors{TrajectoryError{TrajectoryErrorCode::kFileNotFound, "path",
                                            "轨迹文件路径为空"}};
  }
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    return TrajectoryErrors{
        TrajectoryError{TrajectoryErrorCode::kFileNotFound, "path", "无法打开轨迹文件：" + path}};
  }

  std::vector<TrajectorySample> samples;
  TrajectoryErrors errors;
  std::string line;
  std::size_t lineNumber = 0;
  while (std::getline(stream, line)) {
    ++lineNumber;
    if (isSkippable(line)) {
      continue;
    }
    const std::vector<std::string> fields = splitFields(line);
    if (fields.size() < kTrajectoryFieldCount) {
      errors.push_back(TrajectoryError{TrajectoryErrorCode::kParseError,
                                       "第 " + std::to_string(lineNumber) + " 行",
                                       "字段数 " + std::to_string(fields.size()) + " 少于 8"});
      continue;
    }
    TrajectorySample sample;
    if (const std::optional<TrajectoryError> error = parseSample(fields, lineNumber, sample)) {
      errors.push_back(*error);
      continue;
    }
    samples.push_back(sample);
  }

  // 不因一行坏数据丢掉整条轨迹：把坏行全列出来，让调用方自己决定是否采用。
  if (!errors.empty()) {
    spdlog::warn("Trajectory: {} 有 {} 行无法解析", path, errors.size());
    return errors;
  }
  return samples;
}

}  // namespace sfc_slam::io
