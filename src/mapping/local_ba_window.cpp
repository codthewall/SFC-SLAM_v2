#include "mapping/local_ba_window.h"

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include <spdlog/spdlog.h>

#include "mapping/gravity_prior.h"
#include "mapping/local_match.h"
#include "mapping/plane_cache.h"

namespace sfc_slam::mapping::local {
namespace {

using optimization::BaFrame;
using optimization::BaObservation;
using optimization::BaPoint;
using optimization::OptimizationError;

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

/**
 * @brief 窗口内每个点的观测计数，外加「是否存在实测深度」这一位。
 *
 * 后者只为 `allowSingleObservationPoints` 服务：单观测点在重投影上没有约束，
 * 只有当那一帧在该像素确实测到了深度（BA 装配时会为它建 `DepthXyzEdge`），
 * 它在视线方向上才被钉住。没有深度还放进去，等于给一个自由变量。
 */
struct Tally {
  map::MapPoint* point = nullptr;
  std::size_t count = 0;
  bool hasMeasuredDepth = false;
};

void tallyObservations(const map::KeyFrame& frame, map::Map& map,
                       std::map<std::uint64_t, Tally>& tallies) {
  const bool frameHasDepth = !frame.depthMeters().empty();
  const features::Features& frameFeatures = frame.features();
  for (const map::MapPoint* observed : frame.observedMapPoints()) {
    if (observed == nullptr || observed->isBad()) {
      continue;
    }
    Tally& tally = tallies[observed->id()];
    // 观测列表给的是 const 指针，写回位置要可写指针；此刻地图还没动，
    // 按编号查回来的就是同一个对象。
    tally.point = map.mapPoint(observed->id());
    tally.count += 1;
    if (tally.hasMeasuredDepth || !frameHasDepth) {
      continue;
    }
    const std::optional<std::size_t> featureIndex = frame.featureIndexOf(observed);
    if (!featureIndex.has_value() || *featureIndex >= frameFeatures.keyPoints.size()) {
      continue;
    }
    const std::optional<double> measured =
        detail::depthAtPixel(frame.depthMeters(), frameFeatures.keyPoints[*featureIndex].pixel);
    tally.hasMeasuredDepth = measured.has_value();
  }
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
          mapping::detail::depthAtPixel(frame.depthMeters(), observation.pixel);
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
void attachGravity(const Window& window, const LocalBaConfig& config, BaInput& input,
                   PlaneCache* cache) {
  if (!config.gravityPriorEnabled) {
    return;
  }
  GravityPriorBuildConfig build;
  build.frameStride = config.gravityFrameStride;
  build.minFrames = config.gravityMinFrames;
  build.sigmaDegrees = config.gravitySigmaDegrees;
  build.refineDegrees = config.gravityRefineDegrees;
  // 投票序列 = 窗口固定帧 + 借来的历史帧（都只投票、不装边）。
  std::vector<map::KeyFrame*> context = window.fixedFrames;
  context.insert(context.end(), window.contextFrames.begin(), window.contextFrames.end());
  const std::optional<GravityEstimate> estimate =
      buildGravityPrior(window.freeFrames, context, build, cache);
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

/**
 * @brief 借历史关键帧做重力方向投票（只投票，不进 BA）。
 *
 * 从最近的关键帧往回取，跳过已在窗口里的帧、坏帧和相机模型不同的帧。取最近的而不是
 * 均匀抽样：地图越往前越可能建立在漂移累积的位姿上，用它投票会把漂移当成竖直参考。
 */
void collectContextFrames(map::Map& map, map::KeyFrame& keyFrame, const LocalBaConfig& config,
                          Window& window) {
  if (!config.gravityPriorEnabled || config.gravityContextKeyFrames == 0U) {
    return;
  }
  std::set<std::uint64_t> excluded;
  for (const map::KeyFrame* frame : window.freeFrames) {
    excluded.insert(frame->id());
  }
  for (const map::KeyFrame* frame : window.fixedFrames) {
    excluded.insert(frame->id());
  }
  const std::vector<const map::KeyFrame*> all = map.keyFrames();
  for (auto entry = all.rbegin();
       entry != all.rend() && window.contextFrames.size() < config.gravityContextKeyFrames;
       ++entry) {
    const map::KeyFrame* frame = *entry;
    if (frame == nullptr || excluded.count(frame->id()) != 0U) {
      continue;
    }
    map::KeyFrame* mutableFrame = map.keyFrame(frame->id());
    if (mutableFrame == nullptr || !isUsable(*mutableFrame, keyFrame.camera())) {
      continue;
    }
    window.contextFrames.push_back(mutableFrame);
  }
}

}  // namespace

std::vector<map::MapPoint*> collectPoints(map::Map& map, const Window& window,
                                         const LocalBaConfig& config,
                                         std::size_t& droppedUnderConstrained) {
  std::map<std::uint64_t, Tally> tallies;
  for (const map::KeyFrame* frame : window.freeFrames) {
    tallyObservations(*frame, map, tallies);
  }
  for (const map::KeyFrame* frame : window.fixedFrames) {
    tallyObservations(*frame, map, tallies);
  }

  // 单观测点放行的唯一理由是它有深度边兜底。少一条重投影就少一维约束，
  // 所以「观测 2 次」这条线对没深度的点是硬的，不能因为开关打开就一起放宽。
  const std::size_t requiredObservations =
      config.allowSingleObservationPoints ? 1U : config.minObservationsPerPoint;

  std::vector<map::MapPoint*> points;
  droppedUnderConstrained = 0;
  for (auto& [id, tally] : tallies) {
    (void)id;
    if (tally.point == nullptr) {
      continue;
    }
    if (tally.count < requiredObservations) {
      ++droppedUnderConstrained;
      continue;
    }
    if (tally.count < config.minObservationsPerPoint && !tally.hasMeasuredDepth) {
      ++droppedUnderConstrained;
      continue;
    }
    points.push_back(tally.point);
  }
  return points;
}

OptimizationError makeError(optimization::OptimizationErrorCode code, std::string message) {
  OptimizationError error;
  error.code = code;
  error.message = std::move(message);
  return error;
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
  collectContextFrames(map, keyFrame, config, window);
  return window;
}

LocalBaSnapshot buildInput(const Window& window, const std::vector<map::MapPoint*>& points,
                           const LocalBaConfig& config, PlaneCache* cache) {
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
  attachGravity(window, config, input, cache);
  return input;
}

}  // namespace sfc_slam::mapping::local
