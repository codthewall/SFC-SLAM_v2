/**
 * @file global_ba.cpp
 * @brief 全局 BA 的实现：装配全图问题 → 求解 → 校验 → 写回。
 *
 * 与 local_ba.cpp 的差别只有三点：帧集合是全部关键帧、点集合是全部地图点、
 * 只有第一帧被固定。装配与校验的写法刻意与 local_ba.cpp 保持一致，
 * 这样两个模块的「什么算可写回的解」不会出现两套标准。
 */

#include "mapping/global_ba.h"

#include "mapping/gravity_prior.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "camera/camera.h"
#include "mapping/local_match.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {

namespace {

optimization::OptimizationError makeError(optimization::OptimizationErrorCode code,
                                          std::string message) {
  optimization::OptimizationError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/// 装配好的一次全局 BA 问题（下标顺序就是交给求解器的顺序）。
struct GlobalInput {
  std::vector<optimization::BaFrame> frames;
  std::vector<optimization::BaPoint> points;
  std::vector<optimization::BaObservation> observations;
  std::vector<map::KeyFrame*> frameRefs;
  std::vector<map::MapPoint*> pointRefs;
};

/// 收集参与优化的关键帧：剔除过的不要，按编号（=插入顺序）升序。
std::vector<map::KeyFrame*> collectFrames(const map::Map& map) {
  std::vector<map::KeyFrame*> frames;
  for (const map::KeyFrame* frame : map.keyFrames()) {
    if (frame == nullptr || frame->isBad()) {
      continue;
    }
    map::KeyFrame* mutableFrame = map.keyFrame(frame->id());
    if (mutableFrame != nullptr) {
      frames.push_back(mutableFrame);
    }
  }
  std::sort(frames.begin(), frames.end(),
            [](const map::KeyFrame* lhs, const map::KeyFrame* rhs) { return lhs->id() < rhs->id(); });
  return frames;
}

std::vector<map::MapPoint*> collectPoints(const map::Map& map, std::size_t minObservations) {
  std::vector<map::MapPoint*> points;
  for (const map::MapPoint* point : map.mapPoints()) {
    if (point == nullptr || point->isBad() || point->observationCount() < minObservations) {
      continue;
    }
    map::MapPoint* mutablePoint = map.mapPoint(point->id());
    if (mutablePoint != nullptr) {
      points.push_back(mutablePoint);
    }
  }
  return points;
}

/// 把一帧对某点的观测装配成 BaObservation；像素或索引不合法时返回空。
std::optional<optimization::BaObservation> makeObservation(const map::KeyFrame& frame,
                                                           std::size_t frameIndex,
                                                           std::size_t pointIndex,
                                                           const map::MapPoint& point) {
  const std::optional<std::size_t> featureIndex = frame.featureIndexOf(&point);
  const features::Features& frameFeatures = frame.features();
  if (!featureIndex.has_value() || *featureIndex >= frameFeatures.keyPoints.size()) {
    return std::nullopt;
  }
  optimization::BaObservation observation;
  observation.frameIndex = frameIndex;
  observation.pointIndex = pointIndex;
  observation.pixel = frameFeatures.keyPoints[*featureIndex].pixel;
  if (!frame.depthMeters().empty()) {
    const std::optional<double> measured = detail::depthAtPixel(frame.depthMeters(), observation.pixel);
    if (measured.has_value()) {
      observation.measuredDepthMeters = *measured;
    }
  }
  return observation;
}

GlobalInput buildInput(const std::vector<map::KeyFrame*>& frames,
                       const std::vector<map::MapPoint*>& points) {
  GlobalInput input;
  std::unordered_map<std::uint64_t, std::size_t> pointSlotById;
  pointSlotById.reserve(points.size());
  for (std::size_t index = 0; index < points.size(); ++index) {
    pointSlotById.emplace(points[index]->id(), index);
  }

  input.frames.resize(frames.size());
  input.frameRefs = frames;
  for (std::size_t index = 0; index < frames.size(); ++index) {
    input.frames[index].pose = frames[index]->pose();
    // 只钉住第一帧：它定住整图的 6 自由度。其余帧全部自由——这正是与局部 BA
    // 最大的区别，也是全局 BA 能把误差重新分配开的前提。
    input.frames[index].fixed = index == 0;
  }

  input.points.resize(points.size());
  input.pointRefs = points;
  for (std::size_t index = 0; index < points.size(); ++index) {
    input.points[index].position = points[index]->position();
    input.points[index].fixed = false;
  }

  for (std::size_t frameIndex = 0; frameIndex < frames.size(); ++frameIndex) {
    for (const map::MapPoint* observed : frames[frameIndex]->observedMapPoints()) {
      if (observed == nullptr) {
        continue;
      }
      const auto slot = pointSlotById.find(observed->id());
      if (slot == pointSlotById.end()) {
        continue;
      }
      const std::optional<optimization::BaObservation> observation =
          makeObservation(*frames[frameIndex], frameIndex, slot->second, *observed);
      if (observation.has_value()) {
        input.observations.push_back(*observation);
      }
    }
  }
  return input;
}

std::optional<optimization::OptimizationError> validateResult(const GlobalInput& input,
                                                              const optimization::OptimizationResult& result) {
  if (result.poses.size() != input.frames.size()) {
    return makeError(optimization::OptimizationErrorCode::kSolverFailure,
                     "GlobalBA: 求解器返回的位姿数 " + std::to_string(result.poses.size()) +
                         " 与输入帧数 " + std::to_string(input.frames.size()) + " 不符");
  }
  if (result.points.size() != input.points.size()) {
    return makeError(optimization::OptimizationErrorCode::kSolverFailure,
                     "GlobalBA: 求解器返回的点数 " + std::to_string(result.points.size()) +
                         " 与输入点数 " + std::to_string(input.points.size()) + " 不符");
  }
  for (const utils::Mat4& pose : result.poses) {
    if (!utils::isRigidTransform(pose)) {
      return makeError(optimization::OptimizationErrorCode::kSolverFailure,
                       "GlobalBA: 求解器返回的位姿不是刚体变换");
    }
  }
  for (const Eigen::Vector3d& position : result.points) {
    if (!position.allFinite()) {
      return makeError(optimization::OptimizationErrorCode::kSolverFailure,
                       "GlobalBA: 求解器返回的地图点位置含非有限值");
    }
  }
  return std::nullopt;
}

/// 残差超过这个像素数就算错配。取跟踪内点阈值（4 px）的两倍：
/// 优化本来就该把残差压到 4 px 以内，翻倍还压不下去的观测不是噪声是错配。
constexpr double kOutlierPixels = 8.0;

/// 逐条观测的残差原始样本，按帧累计平方和以便计算每帧 RMS。
struct ResidualSamples {
  std::vector<double> pixelErrors;
  std::vector<double> depthErrors;
  std::vector<double> squaredPixelsByFrame;
  std::vector<double> maxPixelsByFrame;
  std::vector<std::size_t> countByFrame;
  std::vector<double> squaredDepthByFrame;
  std::vector<std::size_t> depthCountByFrame;
};

ResidualSamples collectResiduals(const GlobalInput& input, const camera::Camera& camera,
                                 const std::vector<utils::Mat4>& poses,
                                 const std::vector<Eigen::Vector3d>& positions) {
  ResidualSamples samples;
  const std::size_t frameCount = poses.size();
  samples.squaredPixelsByFrame.assign(frameCount, 0.0);
  samples.maxPixelsByFrame.assign(frameCount, 0.0);
  samples.countByFrame.assign(frameCount, 0);
  samples.squaredDepthByFrame.assign(frameCount, 0.0);
  samples.depthCountByFrame.assign(frameCount, 0);
  samples.pixelErrors.reserve(input.observations.size());
  samples.depthErrors.reserve(input.observations.size());

  for (const optimization::BaObservation& observation : input.observations) {
    if (observation.frameIndex >= frameCount || observation.pointIndex >= positions.size()) {
      continue;
    }
    const utils::Mat4 worldToCamera = utils::se3Inverse(poses[observation.frameIndex]);
    const Eigen::Vector3d cameraPoint =
        utils::rotationOf(worldToCamera) * positions[observation.pointIndex] +
        utils::translationOf(worldToCamera);
    if (!cameraPoint.allFinite() || cameraPoint.z() <= 0.0) {
      // 投到相机后方的观测没有像素残差可言，也不能算进 RMS（会把分母做大、让
      // 残差看起来比实际小），单独跳过。健康的地图里这类观测不该出现。
      continue;
    }
    const std::optional<camera::Pixel> projected = camera.project(cameraPoint);
    if (!projected.has_value()) {
      continue;
    }
    const double pixelError = (*projected - observation.pixel).norm();
    samples.pixelErrors.push_back(pixelError);
    samples.squaredPixelsByFrame[observation.frameIndex] += pixelError * pixelError;
    samples.maxPixelsByFrame[observation.frameIndex] =
        std::max(samples.maxPixelsByFrame[observation.frameIndex], pixelError);
    ++samples.countByFrame[observation.frameIndex];

    if (observation.measuredDepthMeters > 0.0) {
      const double depthError = std::abs(cameraPoint.z() - observation.measuredDepthMeters);
      samples.depthErrors.push_back(depthError);
      samples.squaredDepthByFrame[observation.frameIndex] += depthError * depthError;
      ++samples.depthCountByFrame[observation.frameIndex];
    }
  }
  return samples;
}

double percentile(std::vector<double> values, double fraction) {
  if (values.empty()) {
    return 0.0;
  }
  const auto index = static_cast<std::size_t>(
      std::min<double>(static_cast<double>(values.size() - 1),
                       fraction * static_cast<double>(values.size() - 1)));
  std::nth_element(values.begin(), values.begin() + static_cast<std::ptrdiff_t>(index), values.end());
  return values[index];
}

ResidualSummary summarizeSamples(const ResidualSamples& samples) {
  ResidualSummary summary;
  summary.count = samples.pixelErrors.size();
  double squared = 0.0;
  for (const double error : samples.pixelErrors) {
    squared += error * error;
    summary.maxPixels = std::max(summary.maxPixels, error);
    if (error <= 2.0) {
      ++summary.withinTwoPixels;
    }
    if (error <= 4.0) {
      ++summary.withinFourPixels;
    }
    if (error <= 8.0) {
      ++summary.withinEightPixels;
    } else {
      ++summary.beyondOutlierPixels;
    }
  }
  if (summary.count > 0) {
    summary.rmsPixels = std::sqrt(squared / static_cast<double>(summary.count));
    summary.medianPixels = percentile(samples.pixelErrors, 0.5);
    summary.p90Pixels = percentile(samples.pixelErrors, 0.9);
  }

  summary.depthCount = samples.depthErrors.size();
  double squaredDepth = 0.0;
  for (const double error : samples.depthErrors) {
    squaredDepth += error * error;
    summary.depthMaxMeters = std::max(summary.depthMaxMeters, error);
    if (error <= 0.02) {
      ++summary.depthWithinTwoCm;
    }
    if (error <= 0.05) {
      ++summary.depthWithinFiveCm;
    }
    if (error <= 0.10) {
      ++summary.depthWithinTenCm;
    }
    if (error <= 0.50) {
      ++summary.depthWithinFiftyCm;
    } else {
      ++summary.depthBeyondFiftyCm;
    }
  }
  if (summary.depthCount > 0) {
    summary.depthRmsMeters = std::sqrt(squaredDepth / static_cast<double>(summary.depthCount));
    summary.depthMedianMeters = percentile(samples.depthErrors, 0.5);
  }
  return summary;
}

std::vector<FrameResidual> summarizeFrames(const GlobalInput& input, const ResidualSamples& samples) {
  std::vector<FrameResidual> frames;
  frames.reserve(input.frames.size());
  for (std::size_t index = 0; index < input.frames.size(); ++index) {
    FrameResidual row;
    row.keyFrameId = input.frameRefs[index]->id();
    row.timestamp = input.frameRefs[index]->timestamp();
    row.observations = samples.countByFrame[index];
    if (row.observations > 0) {
      row.rmsPixels =
          std::sqrt(samples.squaredPixelsByFrame[index] / static_cast<double>(row.observations));
    }
    row.maxPixels = samples.maxPixelsByFrame[index];
    if (samples.depthCountByFrame[index] > 0) {
      row.depthRmsMeters = std::sqrt(samples.squaredDepthByFrame[index] /
                                     static_cast<double>(samples.depthCountByFrame[index]));
    }
    frames.push_back(row);
  }
  std::sort(frames.begin(), frames.end(), [](const FrameResidual& lhs, const FrameResidual& rhs) {
    return lhs.rmsPixels > rhs.rmsPixels;
  });
  return frames;
}

/// 不改变地图、只算统计与修正量；校验通过后才由 `applyResult` 写回。
GlobalBaReport summarize(const GlobalInput& input, const camera::Camera& camera,
                         const optimization::OptimizationResult& result) {  GlobalBaReport report;
  report.frames = input.frames.size();
  report.points = input.points.size();
  report.observations = input.observations.size();
  report.initialChi2 = result.initialChi2;
  report.finalChi2 = result.finalChi2;
  report.iterations = result.iterations;
  report.corrections.reserve(input.frames.size());

  double sumShift = 0.0;
  for (std::size_t index = 0; index < input.frames.size(); ++index) {
    const utils::Mat4 delta = result.poses[index] * utils::se3Inverse(input.frames[index].pose);
    const double shift = utils::translationOf(delta).norm();
    sumShift += shift;
    report.maxFrameShiftMeters = std::max(report.maxFrameShiftMeters, shift);
    KeyFrameCorrection correction;
    correction.timestamp = input.frameRefs[index]->timestamp();
    correction.delta = delta;
    report.corrections.push_back(correction);
  }
  report.meanFrameShiftMeters = input.frames.empty() ? 0.0 : sumShift / static_cast<double>(input.frames.size());
  std::sort(report.corrections.begin(), report.corrections.end(),
            [](const KeyFrameCorrection& lhs, const KeyFrameCorrection& rhs) {
              return lhs.timestamp < rhs.timestamp;
            });

  // 残差审计：同一批观测在优化前/后各算一遍，用的是同一套相机与同一条观测表，
  // 所以两个分布可直接对比。
  std::vector<utils::Mat4> inputPoses;
  std::vector<Eigen::Vector3d> inputPositions;
  inputPoses.reserve(input.frames.size());
  inputPositions.reserve(input.points.size());
  for (const optimization::BaFrame& frame : input.frames) {
    inputPoses.push_back(frame.pose);
  }
  for (const optimization::BaPoint& point : input.points) {
    inputPositions.push_back(point.position);
  }
  const ResidualSamples beforeSamples = collectResiduals(input, camera, inputPoses, inputPositions);
  report.before = summarizeSamples(beforeSamples);
  const ResidualSamples afterSamples = collectResiduals(input, camera, result.poses, result.points);
  report.after = summarizeSamples(afterSamples);
  report.worstFrames = summarizeFrames(input, afterSamples);
  return report;
}

void applyResult(const GlobalInput& input, const optimization::OptimizationResult& result) {
  for (std::size_t index = 0; index < input.frames.size(); ++index) {
    if (!input.frames[index].fixed) {
      input.frameRefs[index]->setPose(result.poses[index]);
    }
  }
  for (std::size_t index = 0; index < input.points.size(); ++index) {
    input.pointRefs[index]->setPosition(result.points[index]);
  }
}

}  // namespace

std::string validateGlobalBaConfig(const GlobalBaConfig& config) {
  const std::string solverError = optimization::validateConfig(config.solver);
  if (!solverError.empty()) {
    return solverError;
  }
  if (config.minKeyFrames == 0) {
    return "GlobalBA: minKeyFrames 必须大于 0";
  }
  if (config.minObservationsPerPoint < 2) {
    // 单观测点只有深度边、没有重投影约束，把它放进全局问题只会让点沿着
    // 深度边滑到「单帧看得见」的位置，反而污染位姿。
    return "GlobalBA: minObservationsPerPoint 不能小于 2";
  }
  return {};
}

GlobalBaOutcome refineGlobally(map::Map& map, const camera::Camera& camera,
                               const optimization::Optimizer& optimizer,
                               const GlobalBaConfig& config) {
  const std::string configError = validateGlobalBaConfig(config);
  if (!configError.empty()) {
    return makeError(optimization::OptimizationErrorCode::kInvalidConfig, configError);
  }

  const std::vector<map::KeyFrame*> frames = collectFrames(map);
  if (frames.size() < config.minKeyFrames) {
    GlobalBaReport report;
    report.message = "关键帧只有 " + std::to_string(frames.size()) + " 个，少于下限 " +
                     std::to_string(config.minKeyFrames) + "，跳过全局 BA";
    return report;
  }

  const std::vector<map::MapPoint*> points = collectPoints(map, config.minObservationsPerPoint);
  const GlobalInput input = buildInput(frames, points);
  if (input.observations.size() < 100) {
    GlobalBaReport report;
    report.message = "可装配的观测只有 " + std::to_string(input.observations.size()) + " 条，跳过全局 BA";
    return report;
  }

  // 重力/平面先验：重投影残差对整图相似变换不敏感，roll/pitch 的整体倾斜只能靠
  // 「桌面法向必须竖直」这条绝对参考压住。估计失败时静默退化为纯 BA。
  std::optional<optimization::GravityPrior> gravity;
  if (config.gravityPriorEnabled) {
    GravityPriorBuildConfig buildConfig;
    buildConfig.sigmaDegrees = config.gravitySigmaDegrees;
    buildConfig.minAgreement = config.gravityMinAgreement;
    buildConfig.refineDegrees = config.gravityRefineDegrees;
    buildConfig.frameStride = config.gravityFrameStride;
    if (std::optional<GravityEstimate> estimate = buildGravityPrior(frames, buildConfig)) {
      gravity = estimate->prior;
    }
  }

  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(camera, input.frames, input.points, input.observations,
                                      gravity.has_value() ? &*gravity : nullptr);
  if (const auto* error = std::get_if<optimization::OptimizationError>(&outcome)) {
    return *error;
  }
  const optimization::OptimizationResult& result = std::get<optimization::OptimizationResult>(outcome);

  const std::optional<optimization::OptimizationError> invalid = validateResult(input, result);
  if (invalid.has_value()) {
    return *invalid;
  }

  GlobalBaReport report = summarize(input, camera, result);
  // 只在卡方确实下降时才写回：全局 BA 的输入含大量带噪点，求解器偶发「收敛到
  // 更差的解」并不稀奇，而写回一个更差的解会让整条轨迹一起变形。
  if (!(result.finalChi2 < result.initialChi2)) {
    report.message = "卡方未下降（" + std::to_string(result.initialChi2) + " -> " +
                     std::to_string(result.finalChi2) + "），放弃写回";
    return report;
  }
  applyResult(input, result);
  report.applied = true;
  return report;
}

}  // namespace sfc_slam::mapping
