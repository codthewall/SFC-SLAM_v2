#include "viewer/main_window.h"

#include "viewer/frame_cache.h"
#include "viewer/image_canvas.h"
#include "viewer/observation_display.h"
#include "viewer/map_canvas.h"
#include "viewer/monitor_panel.h"
#include "viewer/playback_bar.h"
#include "viewer/slam_worker.h"
#include "viewer/snapshot_slot.h"
#include "viewer/theme.h"

namespace sfc_slam::viewer {

void MainWindow::requestFrame(std::size_t frameIndex) {
  if (mBusy || mFrameCount <= 0 || frameIndex >= static_cast<std::size_t>(mFrameCount)) {
    return;
  }
  // 缓存命中 = 这一帧曾经显示过，直接读内存（几毫秒），SLAM 完全不动。
  if (mFrameCache.contains(frameIndex)) {
    showCachedFrame(frameIndex);
    return;
  }
  // 没命中才付出重建 System 的代价；这是唯一会卡几十秒的路径，必须禁用交互。
  leaveCachedView();
  setBusy(true, QStringLiteral("重放中"));
  setStatusState(QStringLiteral("SLAM：重放到第 %1 帧").arg(frameIndex));
  QMetaObject::invokeMethod(mWorker, "replayTo", Qt::QueuedConnection,
                            Q_ARG(int, static_cast<int>(frameIndex)));
}

void MainWindow::showCachedFrame(std::size_t frameIndex) {
  const std::optional<CachedFrame> cached = mFrameCache.frameAt(frameIndex);
  if (!cached.has_value()) {
    return;
  }
  // 看历史帧的前提是 SLAM 别继续往前跑，否则下一帧就会把画面盖掉。
  if (mPlaying) {
    QMetaObject::invokeMethod(mWorker, "togglePause", Qt::QueuedConnection);
    mPlaying = false;
    mPlayback->setPlaying(false);
  }

  mShowingCached = true;
  mCachedFrameIndex = frameIndex;

  const system::FrameObservation& observation = cached->observation;
  if (!cached->image.isNull()) {
    mImageCanvas->setImage(cached->image,
                           QStringLiteral("Cam0: %1×%2")
                               .arg(cached->image.width())
                               .arg(cached->image.height()));
  }
  mImageCanvas->setFeatures(observation_display::toCanvasFeatures(observation));
  mMonitor->setFrameMillis(observation.frameMillis);
  mMonitor->setFeatureCount(observation.detectedFeatures);
  mMonitor->setInlierCount(observation.inlierCount);
  mMonitor->setMapPointCount(observation.mapPointsTotal);
  mMonitor->setTrackingStatus(observation_display::statusTextFor(observation.status), observation_display::isErrorStatus(observation.status));

  mPlayback->setCurrentFrame(static_cast<int>(frameIndex));
  mPlayback->setTimestamp(cached->timestamp);
  mPlayback->setHint(QStringLiteral("回放中 · SLAM 停在 %1").arg(mSlamFrameIndex));
  setStatusState(QStringLiteral("回放：第 %1 帧（SLAM 停在 %2，未回滚）")
                     .arg(frameIndex)
                     .arg(mSlamFrameIndex));
}

void MainWindow::leaveCachedView() {
  if (!mShowingCached) {
    return;
  }
  mShowingCached = false;
  mPlayback->setHint(QString());
  setStatusState(QStringLiteral("SLAM：恢复跟随"));
}


}  // namespace sfc_slam::viewer
