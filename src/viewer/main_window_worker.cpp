#include "viewer/main_window.h"

#include <QDir>
#include <QFileDialog>
#include <QPushButton>
#include <QThread>
#include <QTimer>

#include "system/system.h"
#include "viewer/dataset_dialog.h"
#include "viewer/log_sink.h"
#include "viewer/image_canvas.h"
#include "viewer/main_window_internal.h"
#include "viewer/map_canvas.h"
#include "viewer/monitor_panel.h"
#include "viewer/playback_bar.h"
#include "viewer/slam_worker.h"
#include "viewer/snapshot_slot.h"
#include "viewer/theme.h"
#include "viewer/viewer_paths.h"

namespace sfc_slam::viewer {

void MainWindow::setUpWorker() {
  mSlot = new SnapshotSlot();
  mWorkerThread = new QThread(this);
  mWorkerThread->setObjectName(QStringLiteral("SlamWorkerThread"));
  mWorker = new SlamWorker(mSlot);
  mWorker->moveToThread(mWorkerThread);
  connect(mWorkerThread, &QThread::finished, mWorker, &QObject::deleteLater);

  connect(mOpenDataset, &QPushButton::clicked, this, &MainWindow::openDatasetDialog);

  // 播放条只管发意图，语义全在 worker 里；但「往回看」优先走本地缓存，
  // 因为 System 不可回滚，重放一帧要二十秒（交接 §6.3）。
  connect(mPlayback, &PlaybackBar::playPauseToggled, this, [this] {
    leaveCachedView();
    QMetaObject::invokeMethod(mWorker, "togglePause", Qt::QueuedConnection);
  });
  connect(mPlayback, &PlaybackBar::nextFrameRequested, this, [this] {
    // 缓存视图里「下一帧」是继续翻缓存；翻到头才把控制权交回 SLAM。
    if (mShowingCached && mFrameCache.contains(mCachedFrameIndex + 1)) {
      showCachedFrame(mCachedFrameIndex + 1);
      return;
    }
    leaveCachedView();
    QMetaObject::invokeMethod(mWorker, "stepForward", Qt::QueuedConnection);
  });
  connect(mPlayback, &PlaybackBar::previousFrameRequested, this, [this] {
    if (mShowingCached) {
      if (mCachedFrameIndex > 0) {
        showCachedFrame(mCachedFrameIndex - 1);
      }
      return;
    }
    if (mSlamFrameIndex > 0) {
      requestFrame(mSlamFrameIndex - 1);
    }
  });
  connect(mPlayback, &PlaybackBar::seekRequested, this,
          [this](int frameIndex) { requestFrame(static_cast<std::size_t>(frameIndex)); });

  connect(mWorker, &SlamWorker::datasetOpened, this,
          [this](int frameCount, const QString& name, int imageWidth, int imageHeight) {
            mDatasetName = name;
            mFrameCount = frameCount;
            mFrameCache.reset();
            mShowingCached = false;
            mCachedFrameIndex = 0;
            mSlamFrameIndex = 0;
            mPlayback->setFrameCount(frameCount);
            mPlayback->setCurrentFrame(0);
            mPlayback->setHint(QString());
            mMonitor->setDatasetName(name);
            setStatusPath(QStringLiteral("数据集：%1（%2 帧）").arg(name).arg(frameCount));
            setStatusState(QStringLiteral("SLAM：初始化中"));
            mImageCanvas->setEmptyHint(
                imageWidth > 0 ? QStringLiteral("Cam0：%1×%2，等待首帧").arg(imageWidth).arg(imageHeight)
                               : QStringLiteral("等待首帧"));
            setBusy(false);
          });

  connect(mWorker, &SlamWorker::datasetFailed, this, [this](const QString& message) {
    mDatasetName.clear();
    setBusy(false);
    mMonitor->resetValues();
    mImageCanvas->clearImage();
    mImageCanvas->setEmptyHint(QStringLiteral("打开失败"));
    setStatusPath(QStringLiteral("数据集：打开失败"));
    // 多行错误直接铺在状态栏会撑破布局，压成一行并把细节留给「主图像」空态提示。
    setStatusState(QStringLiteral("SLAM：%1").arg(message.split(QLatin1Char('\n')).value(0)));
  });

  connect(mWorker, &SlamWorker::pauseChanged, this, [this](bool paused) {
    mPlaying = !paused;
    mPlayback->setPlaying(mPlaying);
  });

  connect(mWorker, &SlamWorker::replayStarted, this, [this](int total) {
    setBusy(true, QStringLiteral("重放中"));
    mPlayback->setFrameCount(total);
    mPlayback->setCurrentFrame(0);
  });

  connect(mWorker, &SlamWorker::replayProgress, this, [this](int current) {
    mPlayback->setCurrentFrame(current);
    setStatusState(QStringLiteral("SLAM：重放到第 %1 帧").arg(current));
  });

  connect(mWorker, &SlamWorker::replayFinished, this, [this] {
    setBusy(false);
    setStatusState(QStringLiteral("SLAM：已暂停（回放中）"));
  });

  connect(mWorker, &SlamWorker::runFinished, this, [this] {
    mPlaying = false;
    mPlayback->setPlaying(false);
    setStatusState(QStringLiteral("SLAM：已跑到末帧"));
  });

  mWorkerThread->start();

  mPollTimer = new QTimer(this);
  mPollTimer->setInterval(detail::kPollIntervalMs);
  connect(mPollTimer, &QTimer::timeout, this, &MainWindow::refreshFromSnapshot);
  mPollTimer->start();
  mFpsTimer.start();

  // 日志 sink 在 worker 线程起来之前挂上：`System` 构造与数据集打开的那些行也要收。
  attachLogSink(&mLogStore);
}

void MainWindow::openDatasetDialog() {
  if (mBusy) {
    return;
  }
  DatasetDialog dialog(mDatasetPath, this);
  if (dialog.exec() != QDialog::Accepted) {
    return;
  }
  const QString path = dialog.selectedPath();
  if (path.isEmpty()) {
    return;
  }
  rememberDatasetDirectory(path);
  openDataset(path);
}

void MainWindow::openDataset(const QString& datasetPath) {
  if (mBusy || datasetPath.isEmpty()) {
    return;
  }
  mDatasetPath = datasetPath;
  mDatasetName.clear();
  mSeenVersion = 0;
  mFramesInWindow = 0;
  mFpsTimer.restart();
  mMonitor->resetValues();
  mPlayback->setFrameCount(0);
  mPlayback->setCurrentFrame(0);
  mImageCanvas->clearImage();
  mImageCanvas->setEmptyHint(QStringLiteral("正在打开数据集…"));
  // 真值先在这里读一次：它只跟数据集有关，不该等 SLAM 起来才知道有没有。
  if (!mErrorMeter.load(datasetPath)) {
    mMapCanvas->setGroundTruth({});
  }
  mMapCanvas->setTrajectoryError(false, 0.0, 0.0);
  setStatusPath(QStringLiteral("数据集：%1").arg(QDir(datasetPath).dirName()));
  setStatusState(QStringLiteral("SLAM：加载中"));
  setBusy(true, QStringLiteral("加载中"));
  QMetaObject::invokeMethod(mWorker, "openDataset", Qt::QueuedConnection, Q_ARG(QString, datasetPath));
}


}  // namespace sfc_slam::viewer
