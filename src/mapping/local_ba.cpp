#include "mapping/local_ba.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#include "mapping/local_ba_window.h"
#include "mapping/local_match.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {
namespace {

using optimization::BaFrame;
using optimization::BaObservation;
using optimization::BaPoint;
using optimization::OptimizationError;
using optimization::OptimizationErrorCode;
using optimization::OptimizationResult;

using local::buildInput;
using local::collectPoints;
using local::collectWindow;
using local::makeError;
using local::Window;
using BaInput = LocalBaSnapshot;

/// 检查求解器回来的解能否安全写回；这是唯一的「全有或全无」关口。
std::optional<OptimizationError> validateResult(const BaInput& input,
                                               const OptimizationResult& result) {
  if (result.poses.size() != input.frames.size()) {
    return makeError(OptimizationErrorCode::kSolverFailure,
                     "LocalBA: 求解器返回的位姿数 " + std::to_string(result.poses.size()) +
                         " 与输入帧数 " + std::to_string(input.frames.size()) + " 不符");
  }
  if (result.points.size() != input.points.size()) {
    return makeError(OptimizationErrorCode::kSolverFailure,
                     "LocalBA: 求解器返回的点数 " + std::to_string(result.points.size()) +
                         " 与输入点数 " + std::to_string(input.points.size()) + " 不符");
  }
  for (const utils::Mat4& pose : result.poses) {
    if (!utils::isRigidTransform(pose)) {
      return makeError(OptimizationErrorCode::kSolverFailure,
                       "LocalBA: 求解器返回的位姿不是刚体变换");
    }
  }
  for (const Eigen::Vector3d& position : result.points) {
    if (!position.allFinite()) {
      return makeError(OptimizationErrorCode::kSolverFailure,
                       "LocalBA: 求解器返回的地图点位置含非有限值");
    }
  }
  return std::nullopt;
}

void applyResult(const BaInput& input, const OptimizationResult& result, LocalBaSummary& summary) {
  for (std::size_t index = 0; index < input.mapFrames.size(); ++index) {
    map::KeyFrame* frame = input.mapFrames[index].keyFrame;
    if (!input.frames[index].fixed) {
      if (index == 0) {
        // 最新帧被 BA 修正了多少：钉住时应当恒为 0，一旦非 0 说明 gauge 约束失效了。
        const utils::Mat4 delta = result.poses[index] * utils::se3Inverse(frame->pose());
        spdlog::debug("LocalBA: 最新帧修正 {:.2f} mm / {:.2f} mrad",
                      utils::translationOf(delta).norm() * 1000.0,
                      Eigen::AngleAxisd(utils::rotationOf(delta)).angle() * 1000.0);
      }
      // validateResult 已保证是刚体变换，这里直接写回。
      frame->setPose(result.poses[index]);
    }
    summary.window.push_back(input.mapFrames[index]);
  }
  for (std::size_t index = 0; index < input.mapPoints.size(); ++index) {
    input.mapPoints[index]->setPosition(result.points[index]);
    summary.windowPoints.push_back(input.mapPoints[index]);
  }
}

/// 把求解器的解写回地图，同时把这次优化留下的痕迹整理成 summary。
LocalBaSummary commitResult(const BaInput& input, const OptimizationResult& result,
                            std::size_t droppedUnderConstrained) {
  LocalBaSummary summary;
  summary.observationCount = input.observations.size();
  summary.droppedUnderConstrainedPoints = droppedUnderConstrained;
  summary.initialChi2 = result.initialChi2;
  summary.finalChi2 = result.finalChi2;
  summary.iterations = result.iterations;
  summary.converged = result.converged;
  summary.skippedObservations = result.skippedObservations;
  applyResult(input, result, summary);
  return summary;
}

/// 两个位姿是否逐元素相同（用于判断「求解期间有没有别人写过」）。
bool sameTransform(const utils::Mat4& lhs, const utils::Mat4& rhs) {
  return (lhs - rhs).cwiseAbs().maxCoeff() < 1e-9;
}

bool samePoint(const Eigen::Vector3d& lhs, const Eigen::Vector3d& rhs) {
  return (lhs - rhs).cwiseAbs().maxCoeff() < 1e-9;
}

void logSummary(std::uint64_t keyFrameId, const LocalBaSummary& summary) {
  std::size_t freeFrameCount = 0;
  for (const LocalBaFrame& entry : summary.window) {
    freeFrameCount += entry.fixed ? 0 : 1;
  }
  spdlog::debug("LocalBA: 关键帧 {} 完成局部优化，窗口帧 {}（自由 {}），点 {}，观测 {}，"
                "chi2 {:.1f} -> {:.1f}",
                keyFrameId, summary.window.size(), freeFrameCount, summary.windowPoints.size(),
                summary.observationCount, summary.initialChi2, summary.finalChi2);
}

}  // namespace

std::string validateLocalBaConfig(const LocalBaConfig& config) {
  if (config.maxCovisibleKeyFrames == 0) {
    return "maxCovisibleKeyFrames 必须大于等于 1";
  }
  // 单观测点放行时门槛本来就是 1，硬下限也跟着降一档；两者必须一致——
  // 一个说「门槛是多少」、一个说「允不允许破例」，同时给 2 和 true 是自相矛盾的
  // 配置，读代码的人无法判断到底想干什么。
  if (config.allowSingleObservationPoints) {
    if (config.minObservationsPerPoint != 1) {
      return "allowSingleObservationPoints 打开时 minObservationsPerPoint 必须取 1";
    }
  } else if (config.minObservationsPerPoint < 2) {
    return "minObservationsPerPoint 必须大于等于 2";
  }
  if (config.gravityPriorEnabled) {
    if (!(config.gravitySigmaDegrees > 0.0)) {
      return "gravitySigmaDegrees 必须为正（度）";
    }
    if (config.gravityRefineDegrees < 0.0) {
      return "gravityRefineDegrees 必须非负（度，0 表示不精修）";
    }
    if (config.gravityFrameStride == 0) {
      return "gravityFrameStride 必须大于等于 1";
    }
  }
  return {};
}

LocalBaOutcome adjustLocalMap(map::Map& map, map::KeyFrame& keyFrame,
                              const optimization::Optimizer& optimizer,
                              const LocalBaConfig& config, PlaneCache* cache) {
  // 同步路径 = 装配（主线程）→ 求解 → 写回（主线程），与异步路径共用同一套
  // 快照与写回代码，两条路的语义（尤其「过期就不写」）不会分叉。
  LocalBaSnapshotOutcome captured =
      captureLocalBaSnapshot(map, keyFrame, config, cache);
  if (const auto* error = std::get_if<OptimizationError>(&captured); error != nullptr) {
    return *error;
  }
  const LocalBaSnapshot& snapshot = std::get<LocalBaSnapshot>(captured);

  const optimization::BaOutcome outcome = optimizer.localBundleAdjustment(
      *snapshot.camera, snapshot.frames, snapshot.points, snapshot.observations,
      snapshot.gravity.has_value() ? &*snapshot.gravity : nullptr);
  if (const auto* error = std::get_if<OptimizationError>(&outcome); error != nullptr) {
    // 优化器的错误原样透出：它的错误码比这里新编一套更有诊断价值。
    spdlog::warn("LocalBA: 关键帧 {} 的局部优化失败：{}", keyFrame.id(), error->describe());
    return *error;
  }
  LocalBaApplyReport applied =
      applyLocalBaSolution(snapshot, std::get<OptimizationResult>(outcome), keyFrame.id());
  if (!applied.accepted) {
    return makeError(OptimizationErrorCode::kSolverFailure, "LocalBA: " + applied.message);
  }
  return applied.summary;
}


LocalBaSnapshotOutcome captureLocalBaSnapshot(map::Map& map, map::KeyFrame& keyFrame,
                                             const LocalBaConfig& config, PlaneCache* cache) {
  const std::string invalid = validateLocalBaConfig(config);
  if (!invalid.empty()) {
    return makeError(OptimizationErrorCode::kInvalidConfig, "LocalBA: " + invalid);
  }
  if (map.keyFrame(keyFrame.id()) != &keyFrame) {
    return makeError(OptimizationErrorCode::kInvalidInput, "LocalBA: 关键帧不属于这张地图");
  }
  const camera::Camera* camera = keyFrame.camera();
  if (camera == nullptr) {
    return makeError(OptimizationErrorCode::kInvalidInput, "LocalBA: 关键帧没有相机模型");
  }

  const Window window = collectWindow(map, keyFrame, config);
  std::size_t droppedUnderConstrained = 0;
  const std::vector<map::MapPoint*> points =
      collectPoints(map, window, config, droppedUnderConstrained);
  LocalBaSnapshot snapshot = buildInput(window, points, config, cache);
  snapshot.camera = camera;
  snapshot.droppedUnderConstrainedPoints = droppedUnderConstrained;
  snapshot.posesAtCapture.reserve(snapshot.frames.size());
  for (const optimization::BaFrame& frame : snapshot.frames) {
    snapshot.posesAtCapture.push_back(frame.pose);
  }
  snapshot.positionsAtCapture.reserve(snapshot.points.size());
  for (const optimization::BaPoint& point : snapshot.points) {
    snapshot.positionsAtCapture.push_back(point.position);
  }
  if (snapshot.observations.empty()) {
    return makeError(OptimizationErrorCode::kTooFewObservations,
                     "LocalBA: 局部窗口里没有可用观测（自由帧 " +
                         std::to_string(window.freeFrames.size()) + "，固定帧 " +
                         std::to_string(window.fixedFrames.size()) + "，地图点 " +
                         std::to_string(points.size()) + "）");
  }
  return snapshot;
}

LocalBaApplyReport applyLocalBaSolution(const LocalBaSnapshot& snapshot,
                                        const optimization::OptimizationResult& result,
                                        std::uint64_t keyFrameId) {
  LocalBaApplyReport report;
  const std::optional<OptimizationError> rejected = validateResult(snapshot, result);
  if (rejected.has_value()) {
    report.message = rejected->describe();
    spdlog::error("LocalBA: 关键帧 {} 的局部优化结果被丢弃：{}", keyFrameId, report.message);
    return report;
  }

  report.summary.observationCount = snapshot.observations.size();
  report.summary.droppedUnderConstrainedPoints = snapshot.droppedUnderConstrainedPoints;
  report.summary.initialChi2 = result.initialChi2;
  report.summary.finalChi2 = result.finalChi2;
  report.summary.iterations = result.iterations;
  report.summary.converged = result.converged;
  report.summary.skippedObservations = result.skippedObservations;

  for (std::size_t index = 0; index < snapshot.mapFrames.size(); ++index) {
    const LocalBaFrame& entry = snapshot.mapFrames[index];
    map::KeyFrame* frame = entry.keyFrame;
    if (frame == nullptr || frame->isBad()) {
      ++report.staleFrames;
      continue;
    }
    if (entry.fixed) {
      report.summary.window.push_back(entry);
      continue;
    }
    // 求解期间位姿被别人改过：这份解是基于旧位姿算的，写回会覆盖更新的结果。
    if (!sameTransform(frame->pose(), snapshot.posesAtCapture[index])) {
      ++report.staleFrames;
      continue;
    }
    frame->setPose(result.poses[index]);
    report.summary.window.push_back(entry);
    ++report.appliedFrames;
  }
  for (std::size_t index = 0; index < snapshot.mapPoints.size(); ++index) {
    map::MapPoint* point = snapshot.mapPoints[index];
    if (point == nullptr || point->isBad()) {
      ++report.stalePoints;
      continue;
    }
    if (!samePoint(point->position(), snapshot.positionsAtCapture[index])) {
      ++report.stalePoints;
      continue;
    }
    point->setPosition(result.points[index]);
    report.summary.windowPoints.push_back(point);
    ++report.appliedPoints;
  }

  report.accepted = report.appliedFrames + report.appliedPoints > 0;
  if (!report.accepted) {
    report.message = "解已过期：" + std::to_string(report.staleFrames) + " 帧 / " +
                     std::to_string(report.stalePoints) + " 点在此期间已被改动";
    return report;
  }
  logSummary(keyFrameId, report.summary);
  return report;
}

}  // namespace sfc_slam::mapping
