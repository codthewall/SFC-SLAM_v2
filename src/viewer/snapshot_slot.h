#pragma once
/**
 * @file snapshot_slot.h
 * @brief SLAM 线程与 UI 线程之间**唯一**的数据通道：一个带版本号的单槽。
 *
 * ## 为什么是单槽而不是队列
 * 查看器只关心「最新一帧」。SLAM 每帧耗时几十到几百毫秒，UI 每 16 ms 取一次，
 * 生产者永远比消费者慢，队列只会越积越多、最后延迟几秒还在放旧帧（交接 §7）。
 * 单槽覆盖式发布天然丢掉过期帧，UI 永远是「最新」。
 *
 * ## 为什么值里有 QImage 而不是 cv::Mat
 * UI 层不该为了画一张图去 include OpenCV 头。转换放在生产端（worker 线程）做，
 * 代价是一次 `copy()`；QImage 是隐式共享的值类型，跨线程按值传递不会复制像素。
 *
 * ## 线程约定
 * - `publish()` 只能由持 `System` 的 worker 线程调用；
 * - `latest()` 由 UI 线程调用，返回一份拷贝（内部 `shared_ptr`/`QImage` 均共享底层数据，拷贝很便宜）；
 * - `version` 单调递增，UI 靠它判断「有没有新帧」，避免重复刷新。
 */
#include <cstdint>
#include <memory>
#include <mutex>

#include <QImage>

#include "system/backend_stats.h"
#include "system/stage_timings.h"
#include "io/settings.h"
#include "system/system_observation.h"
#include "viewer/map_snapshot.h"

namespace sfc_slam::viewer {

/**
 * @brief 一帧的完整快照：观测结果 + 原始图像 + 帧序信息。
 *
 * `observation` 为空表示这一帧 SLAM 没给出观测（流水线还没建好，或观察者未接上）；
 * `image` 为空表示这一帧图像读不出来（`TumDataset` 会跳过坏帧，正常情况下不会出现）。
 */
struct FrameSnapshot {
  std::shared_ptr<const system::FrameObservation> observation;
  /// 3D 面板要画的全量地图视图；为空表示这一帧还没攒出可画的东西。
  std::shared_ptr<const MapSnapshot> map;
  QImage image;
  int frameIndex = -1;
  int frameCount = 0;
  std::uint64_t version = 0;

  /// D2：累计分段耗时（走完这一帧之后的值）。按值带过来，UI 不再回头问 `System`。
  system::StageTimings timings;
  /// D3：后台局部 BA 的状态快照。后台没启用时字段全 0、`busy` 恒假。
  system::BackendStats backend;
  /// 当前生效的配置（`System::settings()` 的拷贝）。UI 线程读它渲染参数对话框；
  /// 只读、不可变，所以用 shared_ptr 每帧传同一份地址，不做逐帧深拷贝。
  std::shared_ptr<const io::Settings> settings;
  /// D3：后台局部 BA 是否启用（来自 `localMapping.asyncLocalBa`）。
  ///
  /// 单独一个 bool 是因为 `BackendStats` 分不出「没启用」和「启用了一直空转」——
  /// 两者字段都是全 0。面板上这两种情况要说不同的话。
  bool backendEnabled = false;
};

/**
 * @brief 单槽快照发布器。生命周期由 `MainWindow` 持有，跨线程共享裸指针。
 */
class SnapshotSlot final {
 public:
  /// 覆盖式发布一帧。版本号由内部自增，调用方不用管。
  void publish(FrameSnapshot snapshot) {
    const std::lock_guard<std::mutex> lock(mMutex);
    snapshot.version = mLatest.version + 1;
    mLatest = std::move(snapshot);
  }

  /// 取当前快照。没有发布过任何帧时返回默认构造的快照（`version == 0`）。
  [[nodiscard]] FrameSnapshot latest() const {
    const std::lock_guard<std::mutex> lock(mMutex);
    return mLatest;
  }

  /// 回到空状态（换数据集时调用，避免 UI 拿旧数据集最后一帧当作新数据）。
  void clear() {
    const std::lock_guard<std::mutex> lock(mMutex);
    mLatest = FrameSnapshot{};
  }

 private:
  mutable std::mutex mMutex;
  FrameSnapshot mLatest;
};

}  // namespace sfc_slam::viewer
