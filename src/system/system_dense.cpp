#include <algorithm>
#include <utility>
#include <vector>

#include <spdlog/spdlog.h>

#include "system/system_dense_map.h"
#include "system/system_impl.h"

namespace sfc_slam::system {
namespace {

/// 把一批关键帧的当前位姿打包成 `(id, T_world_camera)`，供 DenseMap 重放。
/// 编号为 0（不存在）的跳过。
[[nodiscard]] std::vector<std::pair<std::uint64_t, utils::Mat4>> collectPoses(
    const std::vector<map::KeyFrame*>& frames) {
  std::vector<std::pair<std::uint64_t, utils::Mat4>> poses;
  poses.reserve(frames.size());
  for (const map::KeyFrame* frame : frames) {
    if (frame != nullptr && !frame->isBad() && frame->id() != 0) {
      poses.emplace_back(frame->id(), frame->pose());
    }
  }
  return poses;
}

/// 同上，但从 `LocalBaSummary::window` 取（局部 BA 之后被改过的那一批）。
[[nodiscard]] std::vector<std::pair<std::uint64_t, utils::Mat4>> collectPoses(
    const std::vector<mapping::LocalBaFrame>& window) {
  std::vector<std::pair<std::uint64_t, utils::Mat4>> poses;
  poses.reserve(window.size());
  for (const mapping::LocalBaFrame& entry : window) {
    if (entry.keyFrame != nullptr && !entry.keyFrame->isBad() && entry.keyFrame->id() != 0) {
      poses.emplace_back(entry.keyFrame->id(), entry.keyFrame->pose());
    }
  }
  return poses;
}

}  // namespace

void System::setDenseMapConfig(const DenseMapConfig& config) {
  if (!(config.voxelSizeMeters > 0.0)) {
    spdlog::error("DenseMap: 体素边长 {} 非法，忽略本次配置", config.voxelSizeMeters);
    return;
  }
  if (mImpl->denseMap == nullptr) {
    mImpl->denseMap = std::make_unique<DenseMapService>(config);
    if (!mImpl->denseMap->start()) {
      mImpl->denseMap.reset();
      spdlog::warn("System: 稠密重建启动失败，退回不生成点云");
    }
    return;
  }
  mImpl->denseMap->setConfig(config);
}

std::shared_ptr<const DenseMapSnapshot> System::denseMap() const {
  if (mImpl->denseMap == nullptr) {
    return nullptr;
  }
  return mImpl->denseMap->snapshot();
}

void System::Impl::submitDenseKeyFrame(const map::KeyFrame& keyFrame, const io::Frame& frame) {
  if (denseMap == nullptr || keyFrame.isBad()) {
    return;
  }
  // 只提交关键帧：稠密重建用的是「关键帧 + 深度」，逐帧提交既没必要也吃带宽。
  denseMap->submitFrame(keyFrame.id(), keyFrame.timestamp(), keyFrame.pose(),
                        frame.depthMeters, frame.color, camera);
}

void System::Impl::refreshDensePoses(const std::vector<map::KeyFrame*>& frames) {
  if (denseMap == nullptr || frames.empty()) {
    return;
  }
  denseMap->refreshPoses(collectPoses(frames));
}

void System::Impl::refreshDensePoses(const std::vector<mapping::LocalBaFrame>& window) {
  if (denseMap == nullptr || window.empty()) {
    return;
  }
  denseMap->refreshPoses(collectPoses(window));
}

void System::Impl::pruneDenseKeyFrames() {
  if (denseMap == nullptr) {
    return;
  }
  const std::vector<const map::KeyFrame*> live = map.keyFrames();
  std::vector<std::uint64_t> ids;
  ids.reserve(live.size());
  for (const map::KeyFrame* frame : live) {
    if (frame != nullptr) {
      ids.push_back(frame->id());
    }
  }
  if (denseMap->pruneMissing(ids)) {
    spdlog::debug("DenseMap: 有 {} 个关键帧被剔除，点云排队重建", live.size());
  }
}

}  // namespace sfc_slam::system
