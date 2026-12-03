/**
 * @file probe_time_sync.cpp
 * @brief 数据源时间戳体检：配对质量、相邻帧间隔的洞、滚动快门量级。
 *
 * 为什么单独做一个探针：fr1_desk 的误差是**朝向系统性漂移**（pitch RMS 3.19°、
 * 前 129 帧就走完全程 61.7 mm），而交接 §3 记录过一个 210 ms 的时间戳空洞。
 * 「视觉与深度错配」与「快速运动下的滚动快门」都能产生整段一致的朝向偏置，
 * 两者都不需要改管线就能验伪——先量，再决定要不要动 P3 的形变场。
 *
 * 本工具**只读**数据集与 GT，不构造 System，不写任何管线状态。
 *
 * 用法见 `printUsage()`；典型：
 * @code
 * sfc_probe_time_sync --dataset E:/.../rgbd_dataset_freiburg1_desk2 --gt <seq>/groundtruth.txt
 * @endcode
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <spdlog/spdlog.h>

#include "io/frame_source.h"
#include "io/trajectory_writer.h"
#include "utils/se3.h"

namespace {

/// 弧度转角度的换算系数（MSVC 不保证 M_PI 在 <cmath> 里可见）。
constexpr double kRadiansToDegrees = 180.0 / 3.14159265358979323846;

using sfc_slam::io::FramePair;
using sfc_slam::io::TimestampedEntry;
using sfc_slam::io::TrajectorySample;

/// 命令行参数。全部有默认值，只有 `--dataset` 必填。
struct Options {
  std::string datasetPath;
  std::string groundtruthPath;  ///< 空表示自动在数据集根目录找 groundtruth.txt
  std::string outputPath;       ///< 空表示只打屏
  double maxDifference = 0.02;  ///< 配对容差（秒），与 TUM 官方 associate.py 一致
  int gapFrames = 5;            ///< 洞判据：间隔超过「中位帧间隔」的这么多倍
  double lineReadMs = 30.0;     ///< 整帧行读出时间上限（秒→毫秒）；30 Hz 相机取一帧时长
  double depthMeters = 1.5;     ///< 滚动快门估计用的场景深度（米）
  double focal = 521.0;         ///< 焦距（像素），fr2 521.0 / fr1 525.0
  int imageHeight = 480;
};

/// 一组标量的分布摘要。
struct Summary {
  double minimum = 0.0;
  double median = 0.0;
  double p95 = 0.0;
  double maximum = 0.0;
  std::size_t count = 0;
};

void printUsage() {
  spdlog::info("用法: sfc_probe_time_sync --dataset <TUM 序列目录> [选项]");
  spdlog::info("  --gt <路径>          groundtruth.txt；省略时自动找 <dataset>/groundtruth.txt");
  spdlog::info("  --out <路径>         报告同时写入文件");
  spdlog::info("  --max-diff <秒>      配对容差，默认 0.02");
  spdlog::info("  --gap-frames <倍数>  洞判据，默认 5（相对中位帧间隔）");
  spdlog::info("  --line-read-ms <ms>  整帧行读出时间上限，默认 30");
  spdlog::info("  --depth <米>         滚动快门估计的场景深度，默认 1.5");
  spdlog::info("  --focal <像素>       焦距，默认 521（fr2）；fr1 用 525");
  spdlog::info("  --height <像素>      图像高，默认 480");
}

std::optional<Options> parseArgs(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto next = [&argc, &argv, &i]() -> std::string {
      return (i + 1 < argc) ? std::string(argv[++i]) : std::string();
    };
    if (arg == "--dataset") {
      options.datasetPath = next();
    } else if (arg == "--gt") {
      options.groundtruthPath = next();
    } else if (arg == "--out") {
      options.outputPath = next();
    } else if (arg == "--max-diff") {
      options.maxDifference = std::stod(next());
    } else if (arg == "--gap-frames") {
      options.gapFrames = std::stoi(next());
    } else if (arg == "--line-read-ms") {
      options.lineReadMs = std::stod(next());
    } else if (arg == "--depth") {
      options.depthMeters = std::stod(next());
    } else if (arg == "--focal") {
      options.focal = std::stod(next());
    } else if (arg == "--height") {
      options.imageHeight = std::stoi(next());
    } else if (arg == "--help" || arg == "-h") {
      return std::nullopt;
    } else {
      spdlog::error("未知参数: {}", arg);
      return std::nullopt;
    }
  }
  if (options.datasetPath.empty()) {
    spdlog::error("必须给 --dataset");
    return std::nullopt;
  }
  return options;
}

/// 排序后取 min/median/p95/max。空输入返回全零（调用方据 count 判断）。
Summary summarize(const std::vector<double>& values) {
  Summary summary;
  summary.count = values.size();
  if (values.empty()) {
    return summary;
  }
  std::vector<double> sorted = values;
  std::sort(sorted.begin(), sorted.end());
  const std::size_t n = sorted.size();
  summary.minimum = sorted.front();
  summary.median = sorted[n / 2];
  summary.p95 = sorted[static_cast<std::size_t>(std::min<double>(
      static_cast<double>(n) - 1.0, std::ceil(0.95 * static_cast<double>(n)) - 1.0))];
  summary.maximum = sorted.back();
  return summary;
}

/// 按时间戳升序复制一份（TUM 的 txt 本来就升序，但别假设）。
std::vector<TimestampedEntry> sortedByTimestamp(std::vector<TimestampedEntry> entries) {
  std::sort(entries.begin(), entries.end(),
            [](const TimestampedEntry& a, const TimestampedEntry& b) {
              return a.timestamp < b.timestamp;
            });
  return entries;
}

/**
 * @brief 对每个 RGB 条目找**最近的**深度条目，返回 |Δt|（秒）。
 *
 * 与 `associateByTimestamp` 的区别：这里不看容差、不允许复用，问的是「离它最近的
 * 深度到底有多远」。两者之差就是「配对算法扔掉了多少本来能用的帧」。
 */
std::vector<double> nearestDepthDiff(const std::vector<TimestampedEntry>& rgb,
                                     const std::vector<TimestampedEntry>& depth) {
  std::vector<double> diffs;
  diffs.reserve(rgb.size());
  std::size_t j = 0;
  for (const TimestampedEntry& entry : rgb) {
    while (j + 1 < depth.size() &&
           std::abs(depth[j + 1].timestamp - entry.timestamp) <=
               std::abs(depth[j].timestamp - entry.timestamp)) {
      ++j;
    }
    if (depth.empty()) {
      diffs.push_back(1e9);
    } else {
      diffs.push_back(std::abs(depth[j].timestamp - entry.timestamp));
    }
  }
  return diffs;
}

/// 相邻帧间隔超过阈值的洞。
struct Gap {
  std::size_t index = 0;   ///< 洞之前的配对序号
  double before = 0.0;     ///< 洞之前的时间戳
  double after = 0.0;      ///< 洞之后的时间戳
  double seconds = 0.0;    ///< 洞长
};

std::vector<Gap> findGaps(const std::vector<FramePair>& pairs, double thresholdSeconds) {
  std::vector<Gap> gaps;
  for (std::size_t i = 0; i + 1 < pairs.size(); ++i) {
    const double delta = pairs[i + 1].first.timestamp - pairs[i].first.timestamp;
    if (delta > thresholdSeconds) {
      gaps.push_back({i, pairs[i].first.timestamp, pairs[i + 1].first.timestamp, delta});
    }
  }
  return gaps;
}

/// 滚动快门量级估计：把 GT 的每帧运动折算成「一帧读出时间内像素走多远」。
struct ShutterEstimate {
  Summary angularRateDegPerSec;  ///< 角速度分布
  Summary shiftPixels;           ///< 半帧读出时间内的行方向位移分布
  std::size_t samples = 0;
};

/// (时间戳中点, 角速度[度/秒]) 序列，按时间升序。
using RateSeries = std::vector<std::pair<double, double>>;

/**
 * @brief 由 GT 相邻样本算角速度序列。
 *
 * 时间戳取两样本的中点：这一帧的转动发生在这一段里，拿中点找「那一刻在转多快」。
 * 注意 TUM 的 GT 是动捕插值，个别样本有跳变，`max` 会被噪声污染——看中位与 p95。
 */
RateSeries angularRateSeries(const std::vector<TrajectorySample>& samples) {
  RateSeries series;
  series.reserve(samples.size());
  for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
    const double dt = samples[i + 1].timestamp - samples[i].timestamp;
    if (dt <= 1e-6) {
      continue;
    }
    const Eigen::Matrix3d relative = samples[i].pose.block<3, 3>(0, 0).transpose() *
                                     samples[i + 1].pose.block<3, 3>(0, 0);
    const double cosAngle = std::clamp((relative.trace() - 1.0) * 0.5, -1.0, 1.0);
    series.emplace_back(0.5 * (samples[i].timestamp + samples[i + 1].timestamp),
                        std::acos(cosAngle) / dt * kRadiansToDegrees);
  }
  return series;
}

/// 取 `timestamp` 最近的那个角速度；序列为空返回 0。
double nearestRate(const RateSeries& series, double timestamp) {
  if (series.empty()) {
    return 0.0;
  }
  const auto it = std::lower_bound(series.begin(), series.end(), timestamp,
                                   [](const std::pair<double, double>& entry, double value) {
                                     return entry.first < value;
                                   });
  if (it == series.begin()) {
    return it->second;
  }
  if (it == series.end()) {
    return series.back().second;
  }
  const auto previous = std::prev(it);
  return (std::abs(previous->first - timestamp) <= std::abs(it->first - timestamp))
             ? previous->second
             : it->second;
}

/**
 * @brief 用 GT 相邻帧的相对运动估行方向位移。
 *
 * 模型（一阶近似，够用来判量级）：点在第 r 行的曝光时刻比首行晚
 * `lineReadMs * r / height`；该延迟内像素位移 ≈ `(f * v_perp / z + f * ω) * 延迟`。
 * 取 r = height/2（半帧）作为典型值，因此得到的是**中位行**的位移；底行是它的两倍。
 * 只报量级，不做行级补偿——TUM 没给行读出时间，精确建模缺输入。
 */
ShutterEstimate estimateRollingShutter(const std::vector<TrajectorySample>& samples,
                                       const Options& options) {
  ShutterEstimate estimate;
  std::vector<double> rates;
  std::vector<double> shifts;
  for (std::size_t i = 0; i + 1 < samples.size(); ++i) {
    const double dt = samples[i + 1].timestamp - samples[i].timestamp;
    if (dt <= 1e-6) {
      continue;
    }
    // 相机系位移速度：V_cam = R_wc^T * (p_{i+1} - p_i) / dt
    const Eigen::Matrix3d rotation = samples[i].pose.block<3, 3>(0, 0);
    const Eigen::Vector3d deltaWorld =
        sfc_slam::utils::translationOf(samples[i + 1].pose) -
        sfc_slam::utils::translationOf(samples[i].pose);
    const Eigen::Vector3d velocityCamera = rotation.transpose() * deltaWorld / dt;
    const double perpendicular = std::hypot(velocityCamera.x(), velocityCamera.y());

    // 角速度：R_i^T * R_{i+1} 的转角
    const Eigen::Matrix3d relative = rotation.transpose() * samples[i + 1].pose.block<3, 3>(0, 0);
    const double cosAngle = std::clamp((relative.trace() - 1.0) * 0.5, -1.0, 1.0);
    const double angle = std::acos(cosAngle);

    const double rateDegPerSec = angle / dt * kRadiansToDegrees;
    const double pixelVelocity = options.focal * perpendicular / options.depthMeters +
                                 options.focal * (angle / dt);
    const double halfFrameSeconds = options.lineReadMs * 1e-3 * 0.5;
    rates.push_back(rateDegPerSec);
    shifts.push_back(pixelVelocity * halfFrameSeconds);
  }
  estimate.samples = rates.size();
  estimate.angularRateDegPerSec = summarize(rates);
  estimate.shiftPixels = summarize(shifts);
  return estimate;
}

/// 把 |Δt| 分布画成 5 ms 桶的直方图，末尾带桶边界。
std::string renderHistogram(const std::vector<double>& seconds, int bins) {
  if (seconds.empty()) {
    return "（无数据）\n";
  }
  const double maxSeconds = *std::max_element(seconds.begin(), seconds.end());
  const double width = std::max(maxSeconds / static_cast<double>(bins), 1e-6);
  std::vector<std::size_t> counts(static_cast<std::size_t>(bins), 0);
  for (const double value : seconds) {
    const auto index = static_cast<std::size_t>(std::min<double>(
        static_cast<double>(bins) - 1.0, std::floor(value / width)));
    ++counts[index];
  }
  const std::size_t peak = *std::max_element(counts.begin(), counts.end());
  std::ostringstream out;
  for (std::size_t i = 0; i < counts.size(); ++i) {
    const std::size_t barLength =
        peak == 0 ? 0 : counts[i] * 40 / peak;
    out << "  [" << static_cast<int>(i * width * 1000.0) << ", "
        << static_cast<int>((i + 1) * width * 1000.0) << ") ms  " << std::string(barLength, '#')
        << " " << counts[i] << "\n";
  }
  return out.str();
}

}  // namespace

int main(int argc, char** argv) {
  const auto parsed = parseArgs(argc, argv);
  if (!parsed.has_value()) {
    printUsage();
    return 1;
  }
  const Options options = *parsed;

  std::ostringstream report;
  const auto emit = [&report](const std::string& line) {
    report << line << "\n";
    spdlog::info("{}", line);
  };

  const std::string rgbFile = options.datasetPath + "/rgb.txt";
  const std::string depthFile = options.datasetPath + "/depth.txt";
  const auto rgbEntries = sfc_slam::io::parseTimestampFile(rgbFile);
  if (std::holds_alternative<sfc_slam::io::FrameSourceErrors>(rgbEntries)) {
    spdlog::error("读不了 {}", rgbFile);
    return 1;
  }
  const auto depthEntries = sfc_slam::io::parseTimestampFile(depthFile);
  if (std::holds_alternative<sfc_slam::io::FrameSourceErrors>(depthEntries)) {
    spdlog::error("读不了 {}", depthFile);
    return 1;
  }
  const auto rgb = sortedByTimestamp(std::get<std::vector<TimestampedEntry>>(rgbEntries));
  const auto depth = sortedByTimestamp(std::get<std::vector<TimestampedEntry>>(depthEntries));

  emit("=== 1 条目与配对 ===");
  emit("rgb.txt 条目 " + std::to_string(rgb.size()) + " / depth.txt 条目 " +
       std::to_string(depth.size()));
  emit("配对实现：io::associateByTimestamp（TUM associate.py 等价：容差内按差值升序贪心、"
       "每侧最多用一次、结果按 rgb 升序），源码 src/io/frame_source.h:72-92");

  const std::vector<double> nearest = nearestDepthDiff(rgb, depth);
  const Summary nearestSummary = summarize(nearest);
  std::size_t beyondTolerance = 0;
  for (const double value : nearest) {
    if (value > options.maxDifference) {
      ++beyondTolerance;
    }
  }
  emit("每个 RGB 的最近深度距离：中位 " + std::to_string(nearestSummary.median * 1e3) +
       " ms / p95 " + std::to_string(nearestSummary.p95 * 1e3) + " ms / max " +
       std::to_string(nearestSummary.maximum * 1e3) + " ms");
  emit("超出容差(" + std::to_string(options.maxDifference * 1e3) + " ms) 的 RGB 条目：" +
       std::to_string(beyondTolerance) + " 个（= 这些帧本来就没有可配的深度）");

  const std::vector<FramePair> pairs =
      sfc_slam::io::associateByTimestamp(rgb, depth, options.maxDifference);
  emit("实际配对 " + std::to_string(pairs.size()) + " 对；丢弃 rgb " +
       std::to_string(rgb.size() - pairs.size()) + " / 丢弃 depth " +
       std::to_string(depth.size() - pairs.size()));

  std::vector<double> differences;
  differences.reserve(pairs.size());
  for (const FramePair& pair : pairs) {
    differences.push_back(pair.first.timestamp - pair.second.timestamp);
  }
  std::vector<double> absDifferences;
  absDifferences.reserve(differences.size());
  for (const double value : differences) {
    absDifferences.push_back(std::abs(value));
  }
  const Summary differenceSummary = summarize(absDifferences);
  std::size_t mixedSign = 0;
  for (const double value : differences) {
    mixedSign += (value > 0.0) ? 1u : 0u;
  }
  emit("");
  emit("=== 2 |t_rgb - t_depth| 分布（配对后）===");
  emit("中位 " + std::to_string(differenceSummary.median * 1e3) + " ms / p95 " +
       std::to_string(differenceSummary.p95 * 1e3) + " ms / max " +
       std::to_string(differenceSummary.maximum * 1e3) + " ms；rgb 晚于 depth 的 " +
       std::to_string(mixedSign) + " 对（" +
       std::to_string(100.0 * static_cast<double>(mixedSign) /
                      std::max<std::size_t>(pairs.size(), 1)) +
       "%）——两向都有是正常的（两路各自 30 Hz、相位不同）");
  report << renderHistogram(absDifferences, 10);

  std::vector<double> intervals;
  for (std::size_t i = 0; i + 1 < pairs.size(); ++i) {
    intervals.push_back(pairs[i + 1].first.timestamp - pairs[i].first.timestamp);
  }
  const Summary intervalSummary = summarize(intervals);
  const double gapThreshold = intervalSummary.median * static_cast<double>(options.gapFrames);
  emit("");
  emit("=== 3 相邻配对帧间隔 ===");
  emit("中位 " + std::to_string(intervalSummary.median * 1e3) + " ms / p95 " +
       std::to_string(intervalSummary.p95 * 1e3) + " ms / max " +
       std::to_string(intervalSummary.maximum * 1e3) + " ms");
  const std::vector<Gap> gaps = findGaps(pairs, gapThreshold);
  emit("洞判据 " + std::to_string(options.gapFrames) + "× 中位 = " +
       std::to_string(gapThreshold * 1e3) + " ms；命中 " + std::to_string(gaps.size()) + " 处");
  for (const Gap& gap : gaps) {
    emit("  #" + std::to_string(gap.index) + "  " + std::to_string(gap.before) + " → " +
         std::to_string(gap.after) + "  " + std::to_string(gap.seconds * 1e3) + " ms");
  }

  std::string groundtruth = options.groundtruthPath;
  if (groundtruth.empty()) {
    groundtruth = options.datasetPath + "/groundtruth.txt";
  }
  emit("");
  emit("=== 4 时间错配与滚动快门量级 ===");
  const auto samples = sfc_slam::io::parseTrajectoryFile(groundtruth);
  if (std::holds_alternative<sfc_slam::io::TrajectoryErrors>(samples)) {
    emit("GT 不可用，跳过：" + groundtruth);
  } else {
    const auto gtSamples = std::get<std::vector<TrajectorySample>>(samples);
    const auto estimate = estimateRollingShutter(gtSamples, options);
    emit("GT 样本 " + std::to_string(estimate.samples) + " 条；场景深度取 " +
         std::to_string(options.depthMeters) + " m、f " + std::to_string(options.focal) +
         " px、整帧读出 " + std::to_string(options.lineReadMs) + " ms");
    emit("角速度：中位 " + std::to_string(estimate.angularRateDegPerSec.median) + " °/s / p95 " +
         std::to_string(estimate.angularRateDegPerSec.p95) + " °/s / max " +
         std::to_string(estimate.angularRateDegPerSec.maximum) +
         " °/s　（max 会被 GT 跳变污染，看中位与 p95）");
    emit("半帧行方向位移（读出上界）：中位 " + std::to_string(estimate.shiftPixels.median) +
         " px / p95 " + std::to_string(estimate.shiftPixels.p95) + " px　（底行约为它的 2 倍）");

    // 决策数：这一帧的 RGB 与深度差 |Δt|，在当时的角速度下等于多少像素的错位。
    const RateSeries rates = angularRateSeries(gtSamples);
    std::vector<double> desync;
    desync.reserve(pairs.size());
    for (const FramePair& pair : pairs) {
      const double seconds = std::abs(pair.first.timestamp - pair.second.timestamp);
      const double rateDeg = nearestRate(rates, pair.first.timestamp);
      desync.push_back(options.focal * rateDeg / kRadiansToDegrees * seconds);
    }
    const Summary desyncSummary = summarize(desync);
    emit("RGB–深度错位（|Δt| × 当时角速度，中位行）：中位 " +
         std::to_string(desyncSummary.median) + " px / p95 " + std::to_string(desyncSummary.p95) +
         " px / max " + std::to_string(desyncSummary.maximum) + " px");
    emit("判读：错位 <0.3 px 可忽略；0.3–1 px 与深度噪声同量级；>1 px 说明深度是按错位的像素"
         "取的，属空间型深度误差、P3 的场能吃掉它；>3 px 则先修时间对齐再谈形变场");
  }

  if (!options.outputPath.empty()) {
    std::ofstream file(options.outputPath);
    if (!file) {
      spdlog::error("写不了 {}", options.outputPath);
      return 1;
    }
    file << report.str();
    spdlog::info("报告已写入 {}", options.outputPath);
  }
  return 0;
}
