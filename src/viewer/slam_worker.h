#pragma once
/**
 * @file slam_worker.h
 * @brief 持有 `system::System`、在工作线程里逐帧驱动 SLAM 的对象。
 *
 * ## 为什么 SLAM 必须挪到独立线程
 * `System::trackRgbd` 同步跑完整条流水线（提取特征 → 投影匹配 → PnP → 局部 BA
 * 等），单帧几十到几百毫秒。放在 UI 线程里，拖动窗口、点按钮都会卡住，而
 * 「界面卡了」和「SLAM 跑得慢」在现象上完全一样——调试器最不该制造这种歧义。
 *
 * ## 为什么是 QTimer 驱动而不是死循环
 * 死循环会堵死线程的事件循环，`pause` / `stepForward` / `replayTo` 这些排队命令
 * 永远送不进来。定时器间隔 0 表示「每轮事件循环跑一帧」，既跑满 CPU 又能让命令
 * 在两帧之间插进来（交接 §7）。
 *
 * ## 谁拥有 System
 * 构造与析构都在本线程：`System` 析构会跑一次全局 BA 并写出轨迹，耗时几百毫秒，
 * 绝不能发生在 UI 线程。`MainWindow` 关闭时用阻塞式调用把 `shutdown()` 送进来，
 * 等它返回再退出线程。
 *
 * ## 命令与数据的方向
 * 命令：UI → 本对象（队列连接）。数据：本对象 → `SnapshotSlot`（覆盖式单槽）。
 * 本类不发「新帧」信号：每帧一个跨线程信号会让 UI 线程被信号淹没，而 UI 本来
 * 就是按时轮询快照的。
 */
#include <future>
#include <memory>

#include <QObject>
#include <QString>

#include "viewer/map_accumulator.h"
#include "viewer/observation_sink.h"
#include "viewer/snapshot_slot.h"

class QTimer;

namespace sfc_slam {

namespace io {
class TumDataset;
struct Frame;
}  // namespace io

namespace system {
class System;
struct DenseMapSnapshot;
}  // namespace system

namespace viewer {

class SlamWorker final : public QObject {
  Q_OBJECT

 public:
  /// `slot` 由 `MainWindow` 持有并在整个运行期有效，本类不接管所有权。
  explicit SlamWorker(SnapshotSlot* slot, QObject* parent = nullptr);
  ~SlamWorker() override;

  SlamWorker(const SlamWorker&) = delete;
  SlamWorker& operator=(const SlamWorker&) = delete;

 public slots:
  /// 打开一个 TUM RGB-D 数据集，建好流水线后自动开始逐帧推进。
  void openDataset(const QString& datasetPath);
  /// 播放/暂停切换。
  void togglePause();
  /// 单步前进一帧（会自动暂停）。
  void stepForward();
  /// 跳到第 `frameIndex` 帧。往回跳会重建 `System` 从头重放（交接 §6.3）。
  void replayTo(int frameIndex);
  /// 释放 `System`（会跑全局 BA 与轨迹写出）并清空数据集。关窗时阻塞调用。
  void shutdown();

 signals:
  /// 数据集就绪，可以开始播放。`frameCount` 为 0 表示数据集是空的。
  void datasetOpened(int frameCount, const QString& name, int imageWidth, int imageHeight);
  /// 打开失败；`message` 是逐条错误拼成的多行文本。
  void datasetFailed(const QString& message);
  /// 暂停状态变化（单步、重放结束也会触发）。
  void pauseChanged(bool paused);
  /// 重建 `System` 的重放开始了，`total` 是本次要跑到的帧号 +1。
  void replayStarted(int total);
  /// 重放进度（每若干帧一次，不是每帧）。
  void replayProgress(int current);
  /// 重放结束，SLAM 已回到目标帧并暂停。
  void replayFinished();
  /// 数据集全部帧跑完。
  void runFinished();
  /// `shutdown()` 已完成，`System` 已析构。
  void shutdownComplete();

 private:
  void startStepping();
  void stopStepping();
  void onTick();
  /// 推进一帧；返回 false 表示已经到末尾或流水线没建好。
  [[nodiscard]] bool advanceOneFrame();
  /// 提前一帧异步解码，把 PNG 解压的耗时藏到 SLAM 处理后面。
  void startPrefetch(int frameIndex);
  /// 把本帧观测与图像发布到快照槽。
  void publishFrame(const io::Frame& frame, int frameIndex);
  /// 取核心库当前的稠密快照（`System::denseMap()`，只返回 shared_ptr，不复制）。
  /// 稠密重建没开启时返回空指针，画布会自动退回稀疏地图点。
  [[nodiscard]] std::shared_ptr<const system::DenseMapSnapshot> denseSnapshot() const;
  /// 用当前数据集重建 `System`（回放、重放都走这里）。失败时返回 false 并通过信号报错。
  [[nodiscard]] bool rebuildPipeline();
  void releasePipeline();

  SnapshotSlot* mSlot = nullptr;
  ObservationSink mSink;
  /// 把逐帧增量攒成全量地图视图；重建 System（换数据集/重放到某帧）时必须 reset。
  MapAccumulator mMapAccumulator;
  /// 取色要用的内参：来自同一份 settings，所以和 SLAM 看到的相机完全一致。
  camera::CameraIntrinsics mIntrinsics;
  /// 当前生效的配置快照。建流水线时拷一份，随 `FrameSnapshot` 传给界面；
  /// 界面线程因此不必回问 `System`（那是跨线程读）。
  std::shared_ptr<const io::Settings> mSettings;
  QTimer* mTimer = nullptr;

  std::unique_ptr<io::TumDataset> mDataset;
  /// 下一帧的解码任务；与 `mNextFrame` 对齐。
  std::future<std::optional<io::Frame>> mPrefetch;
  std::unique_ptr<system::System> mSystem;

  /// 已消费到的下一帧下标。
  int mNextFrame = 0;
  int mFrameCount = 0;
  bool mPaused = true;
  bool mReplaying = false;
  /// 重放要跑到的帧号 +1（即 `mNextFrame >= mReplayTarget` 时结束）。
  int mReplayTarget = 0;
  bool mShutDown = false;
};

}  // namespace viewer
}  // namespace sfc_slam
