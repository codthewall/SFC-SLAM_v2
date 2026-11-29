/**
 * @file trajectory_sink.cpp
 * @brief 轨迹行格式化与落盘。
 */

#include "system/trajectory_sink.h"

#include <spdlog/spdlog.h>

#include <Eigen/Geometry>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "utils/se3.h"

namespace sfc_slam::system {

std::string formatTrajectoryLine(const TrajectoryEntry& entry) {
  const Eigen::Quaterniond quaternion(utils::rotationOf(entry.pose));
  const Eigen::Vector3d translation = utils::translationOf(entry.pose);
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(6) << entry.timestamp << ' ' << translation.x() << ' '
         << translation.y() << ' ' << translation.z() << ' ' << quaternion.x() << ' '
         << quaternion.y() << ' ' << quaternion.z() << ' ' << quaternion.w();
  return stream.str();
}

std::size_t writeTrajectoryFile(const std::string& path,
                                const std::vector<TrajectoryEntry>& entries) {
  if (path.empty()) {
    spdlog::warn("System: 未配置轨迹输出路径，跳过写出");
    return 0;
  }
  const std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::error_code ignored;
    std::filesystem::create_directories(target.parent_path(), ignored);
  }
  std::ofstream stream(target, std::ios::binary | std::ios::trunc);
  if (!stream) {
    spdlog::error("System: 轨迹文件无法写入：{}", path);
    return 0;
  }
  // TUM 官方格式（供 evo / evaluate_ate.py 直接读）：每行 8 个数，无表头。
  for (const TrajectoryEntry& entry : entries) {
    stream << formatTrajectoryLine(entry) << '\n';
  }
  return entries.size();
}

}  // namespace sfc_slam::system
