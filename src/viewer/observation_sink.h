#pragma once
/**
 * @file observation_sink.h
 * @brief `system::SystemObserver` 的查看器侧实现：把每帧观测抓成 `shared_ptr` 暂存。
 *
 * ## 为什么它什么都不做、只是存一份
 * 观测回调在 SLAM 线程里同步执行，任何耗时动作（画图、加锁排队、发跨线程信号）
 * 都会直接拉低 SLAM 的每帧耗时，让「单帧耗时」这个本来要观察的指标失真
 * （`system_observation.h` 里 `SystemObserver` 的约定）。所以这里只做一件事：
 * 把回调参数拷贝成一个 `shared_ptr<const FrameObservation>`，等同一线程的
 * `SlamWorker` 做完本帧后自己取走。
 *
 * ## 线程约定
 * `onFrame()` 与 `take()` 都只在 worker 线程调用（前者由 `System::trackRgbd`
 * 内部调，后者由 `SlamWorker` 在同一线程紧接着调），因此**不需要加锁**。
 * 一旦将来有人在别的线程调 `take()`，这个假设就破了——所以它刻意不是
 * `SnapshotSlot` 的一部分。
 */
#include <memory>
#include <utility>

#include "system/system_observation.h"

namespace sfc_slam::viewer {

class ObservationSink final : public system::SystemObserver {
 public:
  void onFrame(const system::FrameObservation& frame) override {
    mLast = std::make_shared<const system::FrameObservation>(frame);
  }

  /// 取走暂存的观测并清空；没有新观测时返回空指针。
  [[nodiscard]] std::shared_ptr<const system::FrameObservation> take() {
    std::shared_ptr<const system::FrameObservation> taken = std::move(mLast);
    mLast.reset();
    return taken;
  }

 private:
  std::shared_ptr<const system::FrameObservation> mLast;
};

}  // namespace sfc_slam::viewer
