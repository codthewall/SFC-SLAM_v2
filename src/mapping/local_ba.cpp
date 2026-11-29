#include "mapping/local_ba.h"

#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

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

/// 组装后的求解器输入；`mapFrames` 与 `frames` 一一对应。
struct BaInput {
  std::vector<LocalBaFrame> mapFrames;
  std::vector<BaFrame> frames;
  std::vector<BaPoint> points;
  std::vector<BaObservation> observations;
  std::vector<map::MapPoint*> mapPoints;
};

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
    input.observations.push_back(observation);
  }
}

BaInput buildInput(const Window& window, const std::vector<map::MapPoint*>& points,
                   const LocalBaConfig& config) {
  BaInput input;
  // 没有配置要求时，退回到「有没有锚点都要钉住」：局部 BA 缺深度先验，钉住是唯一的
  // gauge 约束（见 LocalBaConfig::pinNewestKeyFrame）。
  const bool pinnedNewest = config.pinNewestKeyFrame || window.fixedFrames.empty();
  const std::uint64_t pinnedId =
      pinnedNewest && !window.freeFrames.empty() ? window.freeFrames.front()->id() : 0;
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
  return {};
}

LocalBaOutcome adjustLocalMap(map::Map& map, map::KeyFrame& keyFrame,
                              const optimization::Optimizer& optimizer,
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
  const BaInput input = buildInput(window, points, config);
  if (input.observations.empty()) {
    return makeError(OptimizationErrorCode::kTooFewObservations,
                     "LocalBA: 局部窗口里没有可用观测（自由帧 " +
                         std::to_string(window.freeFrames.size()) + "，固定帧 " +
                         std::to_string(window.fixedFrames.size()) + "，地图点 " +
                         std::to_string(points.size()) + "）");
  }

  const optimization::BaOutcome outcome =
      optimizer.localBundleAdjustment(*camera, input.frames, input.points, input.observations);
  if (const auto* error = std::get_if<OptimizationError>(&outcome); error != nullptr) {
    // 优化器的错误原样透出：它的错误码比这里新编一套更有诊断价值。
    spdlog::warn("LocalBA: 关键帧 {} 的局部优化失败：{}", keyFrame.id(), error->describe());
    return *error;
  }
  const OptimizationResult& result = std::get<OptimizationResult>(outcome);
  const std::optional<OptimizationError> rejected = validateResult(input, result);
  if (rejected.has_value()) {
    spdlog::error("LocalBA: 关键帧 {} 的局部优化结果被丢弃：{}", keyFrame.id(),
                  rejected->describe());
    return *rejected;
  }

  const LocalBaSummary summary = commitResult(input, result, droppedUnderConstrained);
  logSummary(keyFrame.id(), summary);
  return summary;
}

}  // namespace sfc_slam::mapping
