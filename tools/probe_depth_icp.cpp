// 纯深度点云 ICP 的尺度探针：只吃深度图，不做特征匹配、不做 PnP、不做 BA。
//
// 用途：把「估计轨迹相对真值短 4.4%」这件事归因到数据或代码。做法是取相隔若干帧的
// 两张深度图，用真值相对位姿当初值跑点到面 ICP，看 ICP 把平移推向哪里：
//
//   k_pair = (t_gt + Δt_icp) · t̂_gt / |t_gt|
//
// k_pair ≈ 1.044 表示「按深度数据量出来的位移本来就比真值大 4.4%」——深度与 MoCap
// 的真值之间存在尺度差，代码侧无杠杆。k_pair ≈ 1.00 表示深度与真值一致，那 4.4% 是
// 我们自己的几何流程（三角化/PnP/BA）引入的偏差，必须回去查。
//
// 判据设计（为什么必须给真值当初值）：
//   * 从单位阵起跑时 2–3 cm 的运动里，点到面法方程的条件数很差，ICP 会停在半路，
//     得到的 Δt 主要反映迭代次数而不是尺度；
//   * 用真值当初值后，残差只剩「深度尺度差」这一项几千点平摊，噪声被压到毫米级；
//   * 因此每个 pair 的 k 都有明确含义，且不需要拼接轨迹、不累积误差。
//
// 用法：
//   sfc_probe_depth_icp <settings.yaml> --gt <groundtruth.txt> [--stride 10]
//                       [--max-pairs 300] [--min-translation 0.01] [--out csv]
//
// 输出：逐 pair 一行 CSV（时间戳、|t_gt|、|t_icp|、k、内点数、残差中位数），
// 末尾在终端打印加权 k（Σ(t_icp·t̂_gt·|t_gt|) / Σ|t_gt|²）、中位 k 与分位数。

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <spdlog/spdlog.h>

#include "camera/pinhole_rgbd_camera.h"
#include "io/frame.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

using sfc_slam::camera::CameraIntrinsics;
using sfc_slam::io::Frame;
using sfc_slam::io::loadSettings;
using sfc_slam::io::parseTrajectoryFile;
using sfc_slam::io::TrajectorySample;
using sfc_slam::io::TumRgbdSource;
using sfc_slam::io::TumRgbdSourceConfig;
using sfc_slam::utils::Mat4;
using sfc_slam::utils::Vec3;

constexpr double kAssociationToleranceSeconds = 0.02;

struct Options {
  std::string settingsPath;
  std::string truthPath;
  std::string outputPath;
  int stride = 10;
  int maxPairs = 300;
  double minTranslationMeters = 0.01;
};

void printUsage() {
  spdlog::info("用法: sfc_probe_depth_icp <settings.yaml> --gt <groundtruth.txt> [--stride 10]");
  spdlog::info("       [--max-pairs 300] [--min-translation 0.01] [--out results/depth_icp.csv]");
}

std::optional<Options> parseOptions(int argc, char** argv) {
  if (argc < 3) return std::nullopt;
  Options options;
  options.settingsPath = argv[1];
  for (int index = 2; index < argc; ++index) {
    const std::string argument = argv[index];
    const auto value = [&](const char* name) -> std::optional<std::string> {
      if (index + 1 >= argc) {
        spdlog::error("{} 需要一个参数", name);
        return std::nullopt;
      }
      return std::string(argv[++index]);
    };
    if (argument == "--gt") {
      const auto text = value("--gt");
      if (!text) return std::nullopt;
      options.truthPath = *text;
    } else if (argument == "--stride") {
      const auto text = value("--stride");
      if (!text) return std::nullopt;
      options.stride = std::max(1, std::atoi(text->c_str()));
    } else if (argument == "--max-pairs") {
      const auto text = value("--max-pairs");
      if (!text) return std::nullopt;
      options.maxPairs = std::max(1, std::atoi(text->c_str()));
    } else if (argument == "--min-translation") {
      const auto text = value("--min-translation");
      if (!text) return std::nullopt;
      options.minTranslationMeters = std::atof(text->c_str());
    } else if (argument == "--out") {
      const auto text = value("--out");
      if (!text) return std::nullopt;
      options.outputPath = *text;
    } else if (argument == "-h" || argument == "--help") {
      printUsage();
      return std::nullopt;
    } else {
      spdlog::error("未知参数 {}", argument);
      printUsage();
      return std::nullopt;
    }
  }
  if (options.truthPath.empty()) {
    spdlog::error("缺少 --gt");
    return std::nullopt;
  }
  return options;
}

std::string joinErrors(const std::vector<std::string>& messages) {
  std::string text;
  for (const std::string& message : messages) {
    if (!text.empty()) text += "；";
    text += message;
  }
  return text;
}

std::optional<TrajectorySample> nearestSample(const std::vector<TrajectorySample>& samples,
                                              double timestamp) {
  const auto iterator = std::lower_bound(
      samples.begin(), samples.end(), timestamp,
      [](const TrajectorySample& sample, double value) { return sample.timestamp < value; });
  std::optional<TrajectorySample> best;
  double bestDistance = std::numeric_limits<double>::infinity();
  for (auto cursor = (iterator == samples.begin() ? iterator : iterator - 1);
       cursor != samples.end() && cursor != iterator + 1; ++cursor) {
    const double distance = std::abs(cursor->timestamp - timestamp);
    if (distance < bestDistance) {
      bestDistance = distance;
      best = *cursor;
    }
  }
  if (!best.has_value() || bestDistance > kAssociationToleranceSeconds) return std::nullopt;
  return best;
}

/// 由深度图生成带法向的点云。法向用左右/上下邻域的叉积，深度不连续处直接丢弃。
struct Cloud {
  std::vector<Vec3> points;
  std::vector<Vec3> normals;
};

Cloud makeCloud(const cv::Mat& depthMeters, const CameraIntrinsics& intrinsics, int step) {
  Cloud cloud;
  const int rows = depthMeters.rows;
  const int columns = depthMeters.cols;
  const auto depthAt = [&](int row, int column) -> double {
    if (row < 0 || row >= rows || column < 0 || column >= columns) return 0.0;
    return depthMeters.at<float>(row, column);
  };
  const auto pointAt = [&](int row, int column) -> Vec3 {
    const double depth = depthAt(row, column);
    return Vec3((column - intrinsics.cx) / intrinsics.fx * depth,
                (row - intrinsics.cy) / intrinsics.fy * depth, depth);
  };
  cloud.points.reserve(static_cast<std::size_t>(rows * columns) / static_cast<std::size_t>(step * step));
  cloud.normals.reserve(cloud.points.capacity());
  for (int row = step; row + step < rows; row += step) {
    for (int column = step; column + step < columns; column += step) {
      const double depth = depthAt(row, column);
      if (!(depth > 0.3) || depth > 6.0) continue;
      const double depthRight = depthAt(row, column + step);
      const double depthDown = depthAt(row + step, column);
      // 深度跳变（遮挡边界）处的法向不可信，直接跳过。
      if (std::abs(depthRight - depth) > 0.05 || std::abs(depthDown - depth) > 0.05) continue;
      if (!(depthRight > 0.0) || !(depthDown > 0.0)) continue;
      const Vec3 point = pointAt(row, column);
      const Vec3 right = pointAt(row, column + step);
      const Vec3 down = pointAt(row + step, column);
      const Vec3 normal = (right - point).cross(down - point);
      const double length = normal.norm();
      if (!(length > 1e-9)) continue;
      cloud.points.push_back(point);
      cloud.normals.push_back(normal / length);
    }
  }
  return cloud;
}

struct IcpResult {
  Mat4 pose = Mat4::Identity();
  std::size_t inliers = 0;
  double medianResidualMeters = 0.0;
  bool converged = false;
};

/// 点到面 ICP：source 点云对齐到 target 深度图（投影关联）。
///
/// 每次迭代：source 点按当前位姿变换到 target 坐标系 → 投影取 target 的 3D 点与法向 →
/// 残差 r = n_t·(p_t − q_t) → Huber 加权 → 解 6×6 → 左乘更新。
IcpResult runIcp(const Cloud& source, const cv::Mat& targetDepth,
                 const CameraIntrinsics& intrinsics, const Mat4& initial, int targetStep) {
  const Cloud target = makeCloud(targetDepth, intrinsics, targetStep);
  IcpResult result;
  result.pose = initial;
  constexpr int kIterations = 24;
  constexpr double kHuberDelta = 0.02;

  for (int iteration = 0; iteration < kIterations; ++iteration) {
    Eigen::Matrix<double, 6, 6> system = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> rhs = Eigen::Matrix<double, 6, 1>::Zero();
    std::vector<double> residuals;
    residuals.reserve(source.points.size());

    const Eigen::Matrix3d rotation = result.pose.block<3, 3>(0, 0);
    const Vec3 translation = result.pose.block<3, 1>(0, 3);

    // 投影关联：target 用稠密网格建索引，避免对每个点做最近邻搜索。
    const int rows = targetDepth.rows;
    const int columns = targetDepth.cols;
    const auto targetDepthAt = [&](int row, int column) -> double {
      if (row < 0 || row >= rows || column < 0 || column >= columns) return 0.0;
      return targetDepth.at<float>(row, column);
    };

    for (std::size_t index = 0; index < source.points.size(); ++index) {
      const Vec3 point = rotation * source.points[index] + translation;
      if (!(point.z() > 0.3) || point.z() > 6.0) continue;
      const double u = intrinsics.fx * point.x() / point.z() + intrinsics.cx;
      const double v = intrinsics.fy * point.y() / point.z() + intrinsics.cy;
      if (u < 0.0 || v < 0.0) continue;
      const int column = static_cast<int>(std::lround(u));
      const int row = static_cast<int>(std::lround(v));
      if (row < 0 || row >= rows || column < 0 || column >= columns) continue;
      const double depth = targetDepthAt(row, column);
      if (!(depth > 0.3) || depth > 6.0) continue;
      const double depthRight = targetDepthAt(row, column + 1);
      const double depthDown = targetDepthAt(row + 1, column);
      if (std::abs(depthRight - depth) > 0.05 || std::abs(depthDown - depth) > 0.05) continue;
      const Vec3 targetPoint((column - intrinsics.cx) / intrinsics.fx * depth,
                             (row - intrinsics.cy) / intrinsics.fy * depth, depth);
      // 点到点残差（不是点到面）：桌面上「沿平面滑动」在点到面里是零代价的自由度，
      // 单靠主平面约束会把这个方向的平移压成任意值（实测 k 直接掉到 0.53）。投影关联
      // 已经给出成对的 3D 点，点到点残差三个方向都被约束住，条件数好得多。
      const Vec3 residualVector = point - targetPoint;
      const double residual = residualVector.norm();
      residuals.push_back(residual);
      // Huber 权重：|r| ≤ δ 时线性，否则按 1/|r| 衰减，避免动态物体与遮挡边界主导解。
      const double weight = residual <= kHuberDelta ? 1.0 : kHuberDelta / residual;
      // ∂p/∂ξ = [−[p]× , I]，对残差 r = p − q 有 J = [−[p]× , I]。
      Eigen::Matrix<double, 3, 6> jacobian;
      jacobian << 0.0, point.z(), -point.y(), 1.0, 0.0, 0.0,
          -point.z(), 0.0, point.x(), 0.0, 1.0, 0.0,
          point.y(), -point.x(), 0.0, 0.0, 0.0, 1.0;
      system += weight * jacobian.transpose() * jacobian;
      rhs -= weight * jacobian.transpose() * residualVector;
    }

    if (system.norm() < 1e-12) break;
    Eigen::Matrix<double, 6, 6> damped = system;
    for (int diagonal = 0; diagonal < 6; ++diagonal) damped(diagonal, diagonal) += 1e-6 * damped(diagonal, diagonal) + 1e-9;
    const Eigen::Matrix<double, 6, 1> update = damped.ldlt().solve(rhs);
    if (!update.allFinite()) break;

    const Eigen::Matrix3d deltaRotation =
        Eigen::AngleAxisd(update(0), Eigen::Vector3d::UnitX()).toRotationMatrix() *
        Eigen::AngleAxisd(update(1), Eigen::Vector3d::UnitY()).toRotationMatrix() *
        Eigen::AngleAxisd(update(2), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Mat4 delta = Mat4::Identity();
    delta.block<3, 3>(0, 0) = deltaRotation;
    delta.block<3, 1>(0, 3) = update.tail<3>();
    result.pose = delta * result.pose;
    result.inliers = residuals.size();

    if (!residuals.empty()) {
      std::sort(residuals.begin(), residuals.end());
      result.medianResidualMeters = residuals[residuals.size() / 2];
    }
    const double step = update.head<3>().norm() + update.tail<3>().norm();
    if (step < 1e-4) {
      result.converged = true;
      break;
    }
  }
  static_cast<void>(target);
  return result;
}

/// 直接评估「把真值平移乘上 s 倍」时的鲁棒残差，返回最小残差对应的 s。
///
/// 这一步不迭代、不受 ICP 收敛路径影响：如果 ICP 收敛到 0.96 而剖面最小值在 1.04，
/// 说明是 ICP 被投影关联的偏差拉偏了；两者一致才说明深度数据本身就偏好这个尺度。
double profileScale(const Cloud& source, const cv::Mat& targetDepth, const CameraIntrinsics& intrinsics,
                    const Mat4& truthDelta) {
  const Eigen::Matrix3d rotation = truthDelta.block<3, 3>(0, 0);
  const Vec3 translation = truthDelta.block<3, 1>(0, 3);
  const int rows = targetDepth.rows;
  const int columns = targetDepth.cols;
  double bestScale = 1.0;
  double bestCost = std::numeric_limits<double>::infinity();
  for (int step = -24; step <= 24; ++step) {
    const double scale = 1.0 + 0.005 * static_cast<double>(step);
    double cost = 0.0;
    std::size_t used = 0;
    for (const Vec3& sourcePoint : source.points) {
      const Vec3 point = rotation * sourcePoint + translation * scale;
      if (!(point.z() > 0.3) || point.z() > 6.0) continue;
      const double u = intrinsics.fx * point.x() / point.z() + intrinsics.cx;
      const double v = intrinsics.fy * point.y() / point.z() + intrinsics.cy;
      if (u < 0.0 || v < 0.0) continue;
      const int column = static_cast<int>(std::lround(u));
      const int row = static_cast<int>(std::lround(v));
      if (row < 0 || row >= rows || column < 0 || column >= columns) continue;
      const double depth = targetDepth.at<float>(row, column);
      if (!(depth > 0.3) || depth > 6.0) continue;
      const Vec3 targetPoint((column - intrinsics.cx) / intrinsics.fx * depth,
                             (row - intrinsics.cy) / intrinsics.fy * depth, depth);
      const double residual = (point - targetPoint).norm();
      // Huber：与大残差（遮挡、动态物体）相比，小残差才携带尺度信息。
      cost += residual <= 0.02 ? residual * residual : 0.02 * (2.0 * residual - 0.02);
      ++used;
    }
    if (used < 500) continue;
    const double normalized = cost / static_cast<double>(used);
    if (normalized < bestCost) {
      bestCost = normalized;
      bestScale = scale;
    }
  }
  return bestScale;
}

double quantile(std::vector<double> values, double fraction) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const std::size_t index = static_cast<std::size_t>(
      std::min(values.size() - 1, static_cast<std::size_t>(fraction * static_cast<double>(values.size()))));
  return values[index];
}

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> options = parseOptions(argc, argv);
  if (!options.has_value()) return 1;

  const auto settingsResult = loadSettings(options->settingsPath);
  if (const auto* errors = std::get_if<sfc_slam::io::SettingsErrors>(&settingsResult)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.field + ": " + error.message);
    spdlog::error("配置读取失败：{}", joinErrors(messages));
    return 1;
  }
  const sfc_slam::io::Settings settings = std::get<sfc_slam::io::Settings>(settingsResult);
  const CameraIntrinsics intrinsics = settings.camera.intrinsics;

  const auto truthResult = parseTrajectoryFile(options->truthPath);
  if (const auto* errors = std::get_if<sfc_slam::io::TrajectoryErrors>(&truthResult)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.message);
    spdlog::error("真值读取失败：{}", joinErrors(messages));
    return 1;
  }
  const std::vector<TrajectorySample> truth = std::get<std::vector<TrajectorySample>>(truthResult);
  if (truth.empty()) {
    spdlog::error("真值为空");
    return 1;
  }

  TumRgbdSourceConfig sourceConfig;
  sourceConfig.datasetPath = settings.dataSource.datasetPath;
  sourceConfig.associationsFile = settings.dataSource.associationsFile;
  sourceConfig.depthScale = settings.camera.depthScale;
  sourceConfig.depthMin = settings.camera.depthMin;
  sourceConfig.depthMax = settings.camera.depthMax;
  auto opened = TumRgbdSource::open(sourceConfig);
  if (const auto* errors = std::get_if<sfc_slam::io::FrameSourceErrors>(&opened)) {
    std::vector<std::string> messages;
    for (const auto& error : *errors) messages.push_back(error.message);
    spdlog::error("数据集打开失败：{}", joinErrors(messages));
    return 1;
  }
  std::unique_ptr<TumRgbdSource> source =
      std::get<std::unique_ptr<TumRgbdSource>>(std::move(opened));

  std::ofstream csv;
  if (!options->outputPath.empty()) {
    csv.open(options->outputPath);
    csv << "timestamp,truth_translation,icp_translation,scale,profile,inliers,median_residual\n";
  }

  struct Pair {
    double timestamp = 0.0;
    double truthMeters = 0.0;
    double icpMeters = 0.0;
    double scale = 0.0;
    std::size_t inliers = 0;
    double residual = 0.0;
    double profile = 1.0;
  };
  std::vector<Pair> pairs;

  std::optional<Frame> previous;
  int index = 0;
  while (!source->isDone() && static_cast<int>(pairs.size()) < options->maxPairs) {
    const std::optional<Frame> next = source->next();
    if (!next.has_value()) break;
    const Frame frame = *next;
    const bool keep = index % options->stride == 0;
    ++index;
    if (!keep) continue;
    if (!previous.has_value()) {
      previous = frame;
      continue;
    }
    const std::optional<TrajectorySample> currentTruth = nearestSample(truth, frame.timestamp);
    const std::optional<TrajectorySample> previousTruth = nearestSample(truth, previous->timestamp);
    if (!currentTruth.has_value() || !previousTruth.has_value()) {
      previous = frame;
      continue;
    }
    // 真值相对位姿：previous → current（T_wc 的逆乘）。
    const Mat4 currentInverse = currentTruth->pose.inverse();
    // 初值必须把「上一帧相机坐标」映射到「当前帧相机坐标」：T_cur^{-1} T_prev。
    // 写成 T_prev^{-1} T_cur 是反方向，ICP 会从一个差 180° 的位姿起跑。
    const Mat4 truthDelta = currentInverse * previousTruth->pose;
    const double truthMeters = truthDelta.block<3, 1>(0, 3).norm();
    if (truthMeters < options->minTranslationMeters) {
      previous = frame;
      continue;
    }

    const Cloud sourceCloud = makeCloud(previous->depthMeters, intrinsics, 3);
    if (sourceCloud.points.size() < 500) {
      previous = frame;
      continue;
    }
    const IcpResult icp = runIcp(sourceCloud, frame.depthMeters, intrinsics, truthDelta, 2);
    const Vec3 delta = icp.pose.block<3, 1>(0, 3);
    const Vec3 truthDeltaTranslation = truthDelta.block<3, 1>(0, 3);
    const double projection = delta.dot(truthDeltaTranslation) / truthMeters;
    Pair pair;
    pair.timestamp = frame.timestamp;
    pair.truthMeters = truthMeters;
    pair.icpMeters = delta.norm();
    pair.scale = projection / truthMeters;
    pair.inliers = icp.inliers;
    pair.residual = icp.medianResidualMeters;
    pair.profile = profileScale(sourceCloud, frame.depthMeters, intrinsics, truthDelta);
    pairs.push_back(pair);
    if (csv.is_open()) {
      csv << pair.timestamp << ',' << pair.truthMeters << ',' << pair.icpMeters << ',' << pair.scale
          << ',' << pair.profile << ',' << pair.inliers << ',' << pair.residual << '\n';
    }
    if (pairs.size() % 20 == 0) {
      spdlog::info("已处理 {} 对（最新 k={:.4f}，真值 {:.3f} m，ICP {:.3f} m，残差 {:.4f} m）",
                   pairs.size(), pair.scale, pair.truthMeters, pair.icpMeters, pair.residual);
    }
    previous = frame;
  }

  if (pairs.empty()) {
    spdlog::error("没有得到任何有效 pair（检查 --stride 与真值覆盖）");
    return 1;
  }

  // 加权尺度：Σ(t_icp·t̂_gt)·|t_gt| / Σ|t_gt|²，等价于以 |t_gt| 为权重的比值平均。
  double numerator = 0.0;
  double denominator = 0.0;
  std::vector<double> scales;
  std::vector<double> residuals;
  for (const Pair& pair : pairs) {
    numerator += pair.scale * pair.truthMeters * pair.truthMeters;
    denominator += pair.truthMeters * pair.truthMeters;
    scales.push_back(pair.scale);
    residuals.push_back(pair.residual);
  }
  const double weightedScale = numerator / denominator;
  std::vector<double> profiles;
  for (const Pair& pair : pairs) profiles.push_back(pair.profile);
  spdlog::info("pair {} 个（stride {}，真值位移 ≥ {:.3f} m）", pairs.size(), options->stride,
               options->minTranslationMeters);
  spdlog::info("ICP 加权 k = {:.5f}，中位 k = {:.5f}，P10 = {:.5f}，P90 = {:.5f}", weightedScale,
               quantile(scales, 0.5), quantile(scales, 0.1), quantile(scales, 0.9));
  spdlog::info("剖面 s* 中位 = {:.4f}，P10 = {:.4f}，P90 = {:.4f}（不迭代，直接评估残差）",
               quantile(profiles, 0.5), quantile(profiles, 0.1), quantile(profiles, 0.9));
  spdlog::info("残差中位数 {:.4f} m，残差 P90 = {:.4f} m", quantile(residuals, 0.5),
               quantile(residuals, 0.9));
  spdlog::info("判读：k≈1.044 ⇒ 深度数据比真值大 4.4%（数据侧）；k≈1.00 ⇒ 深度与真值一致（代码侧）");
  return 0;
}
