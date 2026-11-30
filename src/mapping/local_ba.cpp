#include "mapping/local_ba.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#include "mapping/gravity_prior.h"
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

OptimizationError makeError(OptimizationErrorCode code, std::string message) {
  OptimizationError error;
  error.code = code;
  error.message = std::move(message);
  return error;
}

/// 求解器只吃一台相机：帧必须没被标坏，且相机实例与当前帧相同。
bool isUsable(const map::KeyFrame& frame, const camera::Camera* camera) {
  return !frame.isBad() && frame.camera() != nullptr && frame.camera() == camera;
}

std::vector<map::KeyFrame*> usableNeighbours(map::Map& map, const map::KeyFrame& frame,
                                            std::size_t maxCount, const camera::Camera* camera) {
  std::vector<map::KeyFrame*> neighbours;
  for (const map::KeyFrame* neighbour : map.bestCovisibilityKeyFrames(&frame, maxCount)) {
    map::KeyFrame* mutableFrame = neighbour == nullptr ? nullptr : map.keyFrame(neighbour->id());
    if (mutableFrame != nullptr && isUsable(*mutableFrame, camera)) {
      neighbours.push_back(mutableFrame);
    }
  }
  return neighbours;
}

/// 局部窗口：自由帧（可动）+ 固定帧（只读观测）。
struct Window {
  std::vector<map::KeyFrame*> freeFrames;
  std::vector<map::KeyFrame*> fixedFrames;
};

/**
 * @brief 收集固定帧：自由帧的共视邻居中不在自由帧里的那些。
 *
 * 固定帧不是可选项。窗口里若只有自由帧，整个窗口存在 6 自由度规范不变性
 * ——整体平移旋转同样最优，LM 会在零空间里乱走，把地图整片拉歪。
 */
std::vector<map::KeyFrame*> collectFixedFrames(map::Map& map, const Window& window,
                                              const camera::Camera* camera,
                                              std::size_t maxCovisibleKeyFrames) {
  std::set<std::uint64_t> excluded;
  for (const map::KeyFrame* frame : window.freeFrames) {
    excluded.insert(frame->id());
  }
  std::vector<map::KeyFrame*> fixedFrames;
  for (const map::KeyFrame* frame : window.freeFrames) {
    for (map::KeyFrame* neighbour : usableNeighbours(map, *frame, maxCovisibleKeyFrames, camera)) {
      if (excluded.insert(neighbour->id()).second) {
        fixedFrames.push_back(neighbour);
      }
    }
  }
  return fixedFrames;
}

Window collectWindow(map::Map& map, map::KeyFrame& keyFrame, const LocalBaConfig& config) {
  Window window;
  window.freeFrames.push_back(&keyFrame);
  for (map::KeyFrame* neighbour :
       usableNeighbours(map, keyFrame, config.maxCovisibleKeyFrames, keyFrame.camera())) {
    window.freeFrames.push_back(neighbour);
  }
  window.fixedFrames =
      collectFixedFrames(map, window, keyFrame.camera(), config.maxCovisibleKeyFrames);
  return window;
}

void tallyObservations(const map::KeyFrame& frame, map::Map& map,
                      std::map<std::uint64_t, std::pair<map::MapPoint*, std::size_t>>& tallies) {
  for (const map::MapPoint* observed : frame.observedMapPoints()) {
    if (observed == nullptr || observed->isBad()) {
      continue;
    }
    std::pair<map::MapPoint*, std::size_t>& tally = tallies[observed->id()];
    // 观测列表给的是 const 指针，写回位置要可写指针；此刻地图还没动，
    // 按编号查回来的就是同一个对象。
    tally.first = map.mapPoint(observed->id());
    tally.second += 1;
  }
}

/**
 * @brief 选出参与优化的地图点：窗口内观测次数足够、且未被标坏。
 *
 * 少于 2 次观测的点沿视线方向没有约束，交给求解器只会被自由位姿推到
 * 任意深度。按编号升序输出，同一份地图两跑才可能逐位对上。
 */
std::vector<map::MapPoint*> collectPoints(map::Map& map, const Window& window,
                                         std::size_t minObservations,
                                         std::size_t& droppedUnderConstrained) {
  std::map<std::uint64_t, std::pair<map::MapPoint*, std::size_t>> tallies;
  for (const map::KeyFrame* frame : window.freeFrames) {
    tallyObservations(*frame, map, tallies);
  }
  for (const map::KeyFrame* frame : window.fixedFrames) {
    tallyObservations(*frame, map, tallies);
  }

  std::vector<map::MapPoint*> points;
  droppedUnderConstrained = 0;
  for (const auto& entry : tallies) {
    if (entry.second.first == nullptr) {
      continue;
    }
    if (entry.second.second < minObservations) {
      ++droppedUnderConstrained;
      continue;
    }
    points.push_back(entry.second.first);
  }
  return points;
}

using BaInput = LocalBaSnapshot;

void appendFrames(const std::vector<map::KeyFrame*>& source, bool fixed, std::uint64_t pinnedId,
                  BaInput& input) {
  for (map::KeyFrame* frame : source) {
    LocalBaFrame entry;
    entry.keyFrame = frame;
    // 只有 pinnedId 那一帧被钉住：没有窗口外锚点时的兜底，或调用方显式要求。
    entry.fixed = fixed || frame->id() == pinnedId;
    BaFrame baFrame;
    baFrame.pose = frame->pose();
    baFrame.fixed = entry.fixed;
    input.mapFrames.push_back(entry);
    input.frames.push_back(baFrame);
  }
}

void appendObservations(const map::KeyFrame& frame, std::size_t frameIndex,
                        const std::map<std::uint64_t, std::size_t>& pointIndexById, BaInput& input) {
  const features::Features& frameFeatures = frame.features();
  for (const map::MapPoint* observed : frame.observedMapPoints()) {
    if (observed == nullptr) {
      continue;
    }
    const auto pointSlot = pointIndexById.find(observed->id());
    if (pointSlot == pointIndexById.end()) {
      continue;
    }
    const std::optional<std::size_t> featureIndex = frame.featureIndexOf(observed);
    if (!featureIndex.has_value() || *featureIndex >= frameFeatures.keyPoints.size()) {
      continue;
    }
    BaObservation observation;
    observation.frameIndex = frameIndex;
    observation.pointIndex = pointSlot->second;
    observation.pixel = frameFeatures.keyPoints[*featureIndex].pixel;
    // 建图帧自带深度图：取该像素的实测深度随观测一起送进 BA，
    // 让求解器能沿视线方向约束这个点（重投影对该方向完全不敏感）。
    if (!frame.depthMeters().empty()) {
      const std::optional<double> measured =
          detail::depthAtPixel(frame.depthMeters(), observation.pixel);
      if (measured.has_value()) {
        observation.measuredDepthMeters = *measured;
      }
    }
    input.observations.push_back(observation);
  }
}

/**
 * @brief 给窗口装重力先验（可选）。
 *
 * 只对自由帧建先验：固定帧在 `frames` 末尾、位姿不作为变量，给它们装边只会得到
 * 一个常数残差。窗口里自由帧数不足或平面/一致性不合格时不装，局部 BA 的行为与
 * 没有这条先验时完全一致。
 */
void attachGravity(const Window& window, const LocalBaConfig& config, BaInput& input) {
  if (!config.gravityPriorEnabled) {
    return;
  }
  GravityPriorBuildConfig build;
  build.frameStride = config.gravityFrameStride;
  build.minFrames = config.gravityMinFrames;
  build.sigmaDegrees = config.gravitySigmaDegrees;
  build.refineDegrees = config.gravityRefineDegrees;
  const std::optional<GravityEstimate> estimate = buildGravityPrior(window.freeFrames, build);
  if (!estimate.has_value()) {
    spdlog::debug("LocalBA: 自由帧不足或平面不可用，本次不装重力先验");
    return;
  }
  input.gravity = estimate->prior;
  const Eigen::Vector3d& direction = input.gravity->worldDirection;
  spdlog::debug("LocalBA: 重力先验 ({:.3f}, {:.3f}, {:.3f})，一致性 {:.3f}，用了 {} 帧（剔除 {}）",
                direction.x(), direction.y(), direction.z(), estimate->agreement,
                estimate->usedFrames, estimate->droppedFrames);
}

BaInput buildInput(const Window& window, const std::vector<map::MapPoint*>& points,
                   const LocalBaConfig& config) {
  BaInput input;
  // 钉住谁就是选 gauge 落在哪一帧：钉最新帧时整窗不动（gauge 约束最稳，但当前帧
  // 改不了）；钉最老帧时当前帧可以动，平移仍由最老帧锚住。没有固定帧时只能钉最新帧
  // —— 否则整窗平移是零空间（见 LocalBaConfig::pinNewestKeyFrame）。
  std::uint64_t pinnedId = 0;
  if (!window.freeFrames.empty()) {
    if (config.pinOldestKeyFrame) {
      pinnedId = window.freeFrames.back()->id();
    } else if (config.pinNewestKeyFrame || window.fixedFrames.empty()) {
      pinnedId = window.freeFrames.front()->id();
    }
  }
  appendFrames(window.freeFrames, false, pinnedId, input);
  appendFrames(window.fixedFrames, true, 0, input);

  input.mapPoints = points;
  std::map<std::uint64_t, std::size_t> pointIndexById;
  for (std::size_t index = 0; index < points.size(); ++index) {
    BaPoint point;
    point.position = points[index]->position();
    point.fixed = false;
    input.points.push_back(point);
    pointIndexById[points[index]->id()] = index;
  }
  for (std::size_t index = 0; index < input.mapFrames.size(); ++index) {
    appendObservations(*input.mapFrames[index].keyFrame, index, pointIndexById, input);
  }
  attachGravity(window, config, input);
  return input;
}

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
  if (config.minObservationsPerPoint < 2) {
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
                              const LocalBaConfig& config) {
  // 同步路径 = 装配（主线程）→ 求解 → 写回（主线程），与异步路径共用同一套
  // 快照与写回代码，两条路的语义（尤其「过期就不写」）不会分叉。
  LocalBaSnapshotOutcome captured = captureLocalBaSnapshot(map, keyFrame, config);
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
                                             const LocalBaConfig& config) {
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
      collectPoints(map, window, config.minObservationsPerPoint, droppedUnderConstrained);
  LocalBaSnapshot snapshot = buildInput(window, points, config);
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
