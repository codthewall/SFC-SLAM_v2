/**
 * @file loop_closure.cpp
 * @brief 闭环修正回写：先算全部增量，再搬点，最后写位姿。
 *
 * 顺序不能换。增量必须在位姿被改之前算完（否则第二次算增量时旧位姿已经没了），
 * 搬点必须用增量而不是新位姿（点的坐标是在旧位姿下算出来的），位姿最后写，
 * 这样中途任何一步读到的地图都还是自洽的旧地图。
 */

#include "mapping/loop_closure.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <spdlog/spdlog.h>

#include "map/key_frame.h"
#include "map/map.h"
#include "map/map_point.h"
#include "utils/se3.h"

namespace sfc_slam::mapping {
namespace {

/// 判定「位姿/点确实动了」的阈值，避免把数值噪声算进统计。
constexpr double kMovedEpsilon = 1e-9;

/// 一个关键帧的修正量：delta 满足 X_worldNew = delta * X_worldOld。
struct FrameDelta {
  map::KeyFrame* keyFrame = nullptr;
  utils::Mat4 delta = utils::identityTransform();
  utils::Mat4 newPose = utils::identityTransform();
};

/// 旋转修正的角度（弧度），用 trace 公式，避免构造四元数。
double rotationShiftRadians(const utils::Mat4& delta) {
  const Eigen::Matrix3d rotation = utils::rotationOf(delta);
  const double cosine = std::clamp((rotation.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(cosine);
}

/// 算出每个关键帧的增量；编号对不上（已剔除）的跳过。
std::vector<FrameDelta> computeDeltas(map::Map& map, const std::vector<std::uint64_t>& keyFrameIds,
                                     const std::vector<utils::Mat4>& correctedPoses) {
  std::vector<FrameDelta> deltas;
  const std::size_t count = std::min(keyFrameIds.size(), correctedPoses.size());
  deltas.reserve(count);
  for (std::size_t index = 0; index < count; ++index) {
    map::KeyFrame* keyFrame = map.keyFrame(keyFrameIds[index]);
    if (keyFrame == nullptr || keyFrame->isBad()) {
      continue;
    }
    if (!utils::isRigidTransform(correctedPoses[index])) {
      spdlog::warn("LoopClosure: 关键帧 {} 的修正位姿不是刚体变换，跳过", keyFrameIds[index]);
      continue;
    }
    // delta = T_new * T_old^{-1}，作用在世界点上：X_new = delta * X_old。
    // 方向不能反：se3Relative 给的是 T_old^{-1} * T_new（帧间相对位姿），
    // 用它搬点会把旋转部分绕错中心，位移只剩 t_old^T * dt 那一截。
    const utils::Mat4 delta = correctedPoses[index] * utils::se3Inverse(keyFrame->pose());
    deltas.push_back(FrameDelta{keyFrame, delta, correctedPoses[index]});
  }
  return deltas;
}

/// 按参考关键帧的增量搬动全部地图点；同一个点只搬一次。
std::size_t moveMapPoints(map::Map& map, const std::vector<FrameDelta>& deltas) {
  std::unordered_set<std::uint64_t> moved;
  std::size_t movedCount = 0;
  for (const FrameDelta& entry : deltas) {
    // 没动的帧也必须「认领」自己观测到的点：参考帧按编号最小取，它没动就代表
    // 这些点不搬，而不是把搬动权让给后面某个动了的大编号帧。
    const bool frameShifted = utils::translationOf(entry.delta).norm() >= kMovedEpsilon ||
                              rotationShiftRadians(entry.delta) >= kMovedEpsilon;
    for (const map::MapPoint* point : entry.keyFrame->observedMapPoints()) {
      if (point == nullptr || !moved.insert(point->id()).second) {
        continue;
      }
      if (!frameShifted) {
        continue;
      }
      map::MapPoint* writable = map.mapPoint(point->id());
      if (writable == nullptr) {
        continue;
      }
      const Eigen::Vector3d shifted =
          utils::rotationOf(entry.delta) * writable->position() + utils::translationOf(entry.delta);
      writable->setPosition(shifted);
      ++movedCount;
    }
  }
  return movedCount;
}

}  // namespace

LoopCorrectionSummary applyLoopCorrection(map::Map& map,
                                          const std::vector<std::uint64_t>& keyFrameIds,
                                          const std::vector<utils::Mat4>& correctedPoses) {
  LoopCorrectionSummary summary;
  const std::vector<FrameDelta> deltas = computeDeltas(map, keyFrameIds, correctedPoses);
  if (deltas.empty()) {
    return summary;
  }

  summary.movedMapPoints = moveMapPoints(map, deltas);

  for (const FrameDelta& entry : deltas) {
    const double translationShift = utils::translationOf(entry.delta).norm();
    const double rotationShift = rotationShiftRadians(entry.delta);
    summary.maxTranslationShift = std::max(summary.maxTranslationShift, translationShift);
    summary.maxRotationShiftRadians = std::max(summary.maxRotationShiftRadians, rotationShift);
    if (translationShift > kMovedEpsilon || rotationShift > kMovedEpsilon) {
      ++summary.movedKeyFrames;
    }
    entry.keyFrame->setPose(entry.newPose);
  }
  return summary;
}

}  // namespace sfc_slam::mapping
