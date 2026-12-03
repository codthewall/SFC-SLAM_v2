#include "viewer/main_window.h"

#include <QCloseEvent>
#include <QDir>
#include <QDockWidget>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "system/system.h"
#include "viewer/image_canvas.h"
#include "viewer/log_panel.h"
#include "viewer/log_sink.h"
#include "viewer/map_canvas.h"
#include "viewer/metric_text.h"
#include "viewer/monitor_panel.h"
#include "viewer/panel_widget.h"
#include "viewer/playback_bar.h"
#include "viewer/slam_worker.h"
#include "viewer/snapshot_slot.h"
#include "viewer/main_window_internal.h"
#include "viewer/observation_display.h"
#include "viewer/theme.h"
#include "viewer/viewer_paths.h"

namespace sfc_slam::viewer {

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
  setWindowTitle(QStringLiteral("SFC-SLAM 可视化调试器"));
  setMinimumSize(theme::minimumWindowWidth(), theme::minimumWindowHeight());
  resize(theme::windowWidth(), theme::windowHeight());

  auto* root = new QWidget(this);
  auto* layout = new QVBoxLayout(root);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(0);
  setCentralWidget(root);

  buildToolBar();
  auto* toolbar = findChild<QWidget*>(QStringLiteral("ToolBar"));
  layout->addWidget(toolbar);

  buildContent();
  connectToggles();
  auto* content = findChild<QWidget*>(QStringLiteral("ContentArea"));
  layout->addWidget(content, 1);

  buildStatusBar();
  auto* statusBar = findChild<QWidget*>(QStringLiteral("StatusBar"));
  layout->addWidget(statusBar);

  setUpLogDock();
  setUpUpdater();
  setUpWorker();
  // 建立 CPU 采样基线：第一次 sample 只记时间戳，读数从第二个采样窗口起才有意义。
  mProcessMeter.sample();
}
MainWindow::~MainWindow() {
  if (mPollTimer != nullptr) {
    mPollTimer->stop();
  }
  if (mWorkerThread != nullptr) {
    if (mWorkerThread->isRunning()) {
      mWorkerThread->quit();
      mWorkerThread->wait();
    }
  }
  // sink 只能在这之后摘：`System` 析构时还会打日志，提前摘掉会丢掉「最终精度」那几行。
  detachLogSink();
  delete mSlot;
  mSlot = nullptr;
}

void MainWindow::closeEvent(QCloseEvent* event) {
  if (mPollTimer != nullptr) {
    mPollTimer->stop();
  }
  if (mWorkerThread != nullptr && mWorkerThread->isRunning() && mWorker != nullptr) {
    // 阻塞式调用：等 System 析构里的全局 BA 与轨迹写出真正做完再退线程。
    QMetaObject::invokeMethod(mWorker, "shutdown", Qt::BlockingQueuedConnection);
    mWorkerThread->quit();
    mWorkerThread->wait();
  }
  QMainWindow::closeEvent(event);
}

void MainWindow::refreshFromSnapshot() {
  // 日志与快照各自轮询：抽屉收起时 LogPanel::refresh() 会立刻返回，不白搬字符串。
  if (mLogPanel != nullptr) {
    mLogPanel->refresh();
  }
  const FrameSnapshot snapshot = mSlot->latest();
  if (snapshot.version == 0 || snapshot.version == mSeenVersion) {
    return;
  }
  mSeenVersion = snapshot.version;
  applySnapshot(snapshot);
}

void MainWindow::applySnapshot(const FrameSnapshot& snapshot) {
  const auto applyStart = std::chrono::steady_clock::now();

  // 缓存先更新，再决定要不要画：用户正在翻历史帧时 SLAM 可能还在跑（暂停命令
  // 正在队列里），那些新帧必须继续进缓存，否则「回到最新」会缺一截。
  if (snapshot.observation != nullptr) {
    mFrameCache.append(*snapshot.observation, snapshot.image);
    mSlamFrameIndex = snapshot.observation->frameIndex;
  }
  if (mShowingCached) {
    return;  // 别把用户正在看的历史帧盖掉
  }

  // 配置快照随帧到达；到之前「参数」按钮是灰的——流水线没起来就没有生效值可看。
  if (snapshot.settings != nullptr && mSettings == nullptr) {
    mSettings = snapshot.settings;
    mParameterButton->setEnabled(true);
  }

  mPlayback->setCurrentFrame(snapshot.frameIndex);

  if (!snapshot.image.isNull()) {
    mImageCanvas->setImage(snapshot.image,
                           QStringLiteral("Cam0: %1×%2")
                               .arg(snapshot.image.width())
                               .arg(snapshot.image.height()));
  }

  const std::shared_ptr<const system::FrameObservation> observation = snapshot.observation;
  if (snapshot.map != nullptr) {
    mMapCanvas->setMap(snapshot.map);
  }
  if (observation != nullptr) {
    mMonitor->setFrameMillis(observation->frameMillis);
    mMonitor->setFeatureCount(observation->detectedFeatures);
    mMonitor->setInlierCount(observation->inlierCount);
    mMonitor->setMapPointCount(observation->mapPointsTotal);
    mMonitor->setTrackingStatus(observation_display::statusTextFor(observation->status), observation_display::isErrorStatus(observation->status));
    mPlayback->setTimestamp(observation->timestamp);
    setStatusState(QStringLiteral("SLAM：%1").arg(observation_display::statusTextFor(observation->status)));

    // 特征点叠加与图像分开送：回放时图可能来自缓存帧、观测来自另一帧，绑在一起会错位。
    mImageCanvas->setFeatures(observation_display::toCanvasFeatures(*observation));

    // D2/D3：分段耗时与后台 BA 状态由 worker 线程随帧带过来，这里只负责变成文字。
    const QString stageDetail = formatStageDetail(snapshot.timings);
    mMonitor->setStageSummary(formatStageBreakdown(snapshot.timings), stageDetail);
    mMonitor->setBackendSummary(formatBackendLine(snapshot.backend, snapshot.backendEnabled),
                                snapshot.backend.busy);
    mMapCanvas->setBackendStatus(snapshot.backend.busy, QStringLiteral("后台 BA 计算中"));

    // 误差与真值灰线：只在真值确实增长时才重设折线，避免每帧复制上百个点。
    const std::size_t previousRevision = mErrorMeter.groundTruthRevision();
    mErrorMeter.observe(*observation);
    if (mErrorMeter.groundTruthRevision() != previousRevision) {
      mMapCanvas->setGroundTruth(mErrorMeter.groundTruthPoints());
    }
    mMapCanvas->setTrajectoryError(mErrorMeter.hasError(), mErrorMeter.currentErrorMeters(),
                                   mErrorMeter.maxErrorMeters());
  }

  // 帧率按窗口统计，不用帧内时间戳差：那样算出来的是数据集自己的采集帧率，
  // 而这里要看的是「SLAM 处理得多快」。
  ++mFramesInWindow;
  const qint64 elapsed = mFpsTimer.elapsed();
  if (elapsed >= detail::kFpsWindowMs) {
    mMonitor->setFrameRate(static_cast<double>(mFramesInWindow) * 1000.0 /
                           static_cast<double>(elapsed));
    mFramesInWindow = 0;
    mFpsTimer.restart();
    // 资源读数跟着帧率节拍走：每帧读两次 Win32 计数器没有意义，500 ms 一个点够看趋势。
    updateProcessMeter();
  }

  static const bool trace = qEnvironmentVariableIsSet("SFC_VIEWER_TRACE");
  if (trace && snapshot.frameIndex % 30 == 0) {
    std::fprintf(stderr, "[trace] ui frame=%d apply=%.1fms\n",
                 snapshot.frameIndex,
                 std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                           applyStart)
                     .count());
  }
}

void MainWindow::setStatusState(const QString& text) { mStatusState->setText(text); }

void MainWindow::setStatusPath(const QString& text) { mStatusPath->setText(text); }

void MainWindow::setBusy(bool busy, const QString& hint) {
  mBusy = busy;
  mPlayback->setInteractive(!busy);
  mPlayback->setHint(hint);
  mOpenDataset->setEnabled(!busy);
}


}  // namespace sfc_slam::viewer
