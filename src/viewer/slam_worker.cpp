#include "viewer/slam_worker.h"

#include <algorithm>
#include <future>
#include <chrono>
#include <cstdio>
#include <exception>
#include <optional>
#include <string>

#include <QImage>
#include <QTimer>

#include "io/tum_dataset.h"
#include "system/system.h"
#include "viewer/viewer_paths.h"

namespace sfc_slam::viewer {

namespace {

/// 逐帧循环的间隔。0 = 每轮事件循环跑一帧：跑满 CPU，但不堵死命令队列。
constexpr int kStepIntervalMs = 0;

/// 重放进度回报的帧间隔。每帧都发会把 UI 线程淹没在排队信号里。
constexpr int kReplayProgressStride = 5;

/// 把数据集返回的错误列表拼成多行文本，让用户一次看到全部问题。
[[nodiscard]] QString describeErrors(const io::FrameSourceErrors& errors) {
  QString text;
  for (const io::FrameSourceError& error : errors) {
    if (!text.isEmpty()) {
      text += QLatin1Char('\n');
    }
    text += QString::fromStdString(error.describe());
  }
  return text;
}

/**
 * @brief 把数据集的 BGR 图像转成 QImage 的独立副本。
 *
 * 用 `Format_BGR888` 直接描述 BGR 内存，省掉一次通道交换：调试工具不该在
 * 「把图送到屏幕」这条路径上做像素运算，否则卡顿时分不清是 SLAM 慢还是渲染慢。
 * `copy()` 是必须的——`TumDataset` 返回的 `cv::Mat` 会在下一帧被释放。
 */
[[nodiscard]] QImage toImage(const io::Frame& frame) {
  const cv::Mat& color = frame.color;
  if (color.empty() || color.type() != CV_8UC3) {
    return QImage();
  }
  const QImage view(color.data, color.cols, color.rows, static_cast<int>(color.step),
                    QImage::Format_BGR888);
  return view.copy();
}

}  // namespace

SlamWorker::SlamWorker(SnapshotSlot* slot, QObject* parent) : QObject(parent), mSlot(slot) {
  mTimer = new QTimer(this);
  mTimer->setInterval(kStepIntervalMs);
  connect(mTimer, &QTimer::timeout, this, &SlamWorker::onTick);
}

SlamWorker::~SlamWorker() { releasePipeline(); }

void SlamWorker::openDataset(const QString& datasetPath) {
  if (mShutDown) {
    return;
  }
  stopStepping();
  // 先销毁旧流水线：System 析构会跑全局 BA 并写出轨迹，必须在建新数据集之前完成。
  releasePipeline();
  mSlot->clear();
  mNextFrame = 0;
  mFrameCount = 0;
  mPaused = true;
  mReplaying = false;

  io::TumRgbdSourceConfig config;
  config.datasetPath = datasetPath.toStdString();

  std::variant<std::unique_ptr<io::TumDataset>, io::FrameSourceErrors> opened =
      io::TumDataset::open(config);
  if (auto* errors = std::get_if<io::FrameSourceErrors>(&opened)) {
    emit datasetFailed(describeErrors(*errors));
    return;
  }

  mDataset = std::move(std::get<std::unique_ptr<io::TumDataset>>(opened));
  mFrameCount = static_cast<int>(mDataset->size());

  // 读一帧只为拿到尺寸：监控面板要在第一帧之前就显示图像分辨率。
  // 失败不算错——数据集能打开但首帧坏，属于「能跑但会跳过」，交给逐帧逻辑处理。
  int width = 0;
  int height = 0;
  if (const std::optional<io::Frame> probe = mDataset->frameAt(0)) {
    width = probe->color.cols;
    height = probe->color.rows;
  }

  if (!rebuildPipeline()) {
    mDataset.reset();
    mFrameCount = 0;
    return;
  }

  emit datasetOpened(mFrameCount, QString::fromStdString(mDataset->name()), width, height);
  if (mFrameCount == 0) {
    return;
  }
  mPaused = false;
  emit pauseChanged(false);
  startStepping();
}

void SlamWorker::togglePause() {
  if (mShutDown || mDataset == nullptr) {
    return;
  }
  mPaused = !mPaused;
  if (mReplaying && mPaused) {
    // 重放途中暂停：保留目标帧号，恢复后继续往目标跑。
    mReplaying = false;
    emit replayFinished();
  }
  emit pauseChanged(mPaused);
  if (mPaused) {
    stopStepping();
  } else {
    startStepping();
  }
}

void SlamWorker::stepForward() {
  if (mShutDown || mSystem == nullptr || mDataset == nullptr) {
    return;
  }
  stopStepping();
  if (mNextFrame >= mFrameCount) {
    emit runFinished();
    return;
  }
  if (!mPaused) {
    mPaused = true;
    emit pauseChanged(true);
  }
  // 返回值只说「后面还有没有帧」，进度由 publishFrame / runFinished 统一汇报。
  static_cast<void>(advanceOneFrame());
}

void SlamWorker::replayTo(int frameIndex) {
  if (mShutDown || mDataset == nullptr || mFrameCount == 0) {
    return;
  }
  const int target = std::clamp(frameIndex, 0, mFrameCount - 1);
  stopStepping();

  if (target < mNextFrame) {
    // 往回跳：SLAM 的状态（地图、轨迹、关键帧）不可回滚，只能重建后从头重放。
    // 这就是「拖到第 300 帧要等 20 多秒」的代价（交接 §6.3）。
    if (!rebuildPipeline()) {
      return;
    }
    mNextFrame = 0;
    emit replayStarted(target + 1);
  } else {
    emit replayStarted(target + 1);
  }

  mReplayTarget = target + 1;
  mReplaying = true;
  mPaused = false;
  emit pauseChanged(false);
  if (mNextFrame >= mReplayTarget) {
    // 已经站在目标帧上（点「上一帧」后又点回来），不用跑。
    mReplaying = false;
    mPaused = true;
    emit replayFinished();
    emit pauseChanged(true);
    return;
  }
  startStepping();
}

void SlamWorker::shutdown() {
  if (mShutDown) {
    return;
  }
  mShutDown = true;
  stopStepping();
  releasePipeline();
  emit shutdownComplete();
}

void SlamWorker::startStepping() {
  if (!mTimer->isActive()) {
    mTimer->start();
  }
}

void SlamWorker::stopStepping() {
  if (mTimer->isActive()) {
    mTimer->stop();
  }
}

void SlamWorker::onTick() {
  if (mShutDown || mPaused) {
    stopStepping();
    return;
  }
  if (!advanceOneFrame()) {
    stopStepping();
    emit runFinished();
    return;
  }
  if (mReplaying) {
    if ((mNextFrame % kReplayProgressStride) == 0 || mNextFrame >= mReplayTarget) {
      emit replayProgress(mNextFrame);
    }
    if (mNextFrame >= mReplayTarget) {
      mReplaying = false;
      mPaused = true;
      stopStepping();
      emit replayFinished();
      emit pauseChanged(true);
      return;
    }
  }
  if (mNextFrame >= mFrameCount) {
    stopStepping();
    emit runFinished();
  }
}

bool SlamWorker::advanceOneFrame() {
  if (mSystem == nullptr || mDataset == nullptr || mNextFrame >= mFrameCount) {
    return false;
  }

  // 帧解码（PNG 解压 + 深度图转换）实测要三十多毫秒，和 SLAM 单帧耗时差不多。
  // 串行做的话每帧就是「解码 + 处理」，帧率凭空掉一半；所以提前一帧解码：
  // 处理第 i 帧时，第 i+1 帧已经在另一个线程里解好了。
  if (!mPrefetch.valid()) {
    startPrefetch(mNextFrame);
  }
  std::optional<io::Frame> frame = mPrefetch.get();
  ++mNextFrame;
  if (mNextFrame < mFrameCount) {
    startPrefetch(mNextFrame);
  }

  if (!frame.has_value()) {
    // 坏帧跳过：与顺序读取（`TumRgbdSource`）的行为保持一致，
    // 否则「查看器第 N 帧」和「跑批第 N 帧」会对不上。
    return true;
  }
  // 报告的数值已经由观察者送进 mSink，这里不再重复消费。
  static_cast<void>(mSystem->trackRgbd(*frame));
  // trackRgbd 内部会在 SLAM 线程同步回调观察者，观测此刻已经躺在 mSink 里。
  publishFrame(*frame, mNextFrame - 1);
  return true;
}

void SlamWorker::startPrefetch(int frameIndex) {
  if (mDataset == nullptr || frameIndex < 0 || frameIndex >= mFrameCount) {
    mPrefetch = std::future<std::optional<io::Frame>>{};
    return;
  }
  io::TumDataset* dataset = mDataset.get();
  const auto index = static_cast<std::size_t>(frameIndex);
  mPrefetch = std::async(std::launch::async, [dataset, index] { return dataset->frameAt(index); });
}

void SlamWorker::publishFrame(const io::Frame& frame, int frameIndex) {
  const auto publishStart = std::chrono::steady_clock::now();
  FrameSnapshot snapshot;
  snapshot.observation = mSink.take();
  // 图像先转：点云取色要读这一帧的像素，取完色再把同一张图交给 UI。
  snapshot.image = toImage(frame);
  const auto imageDone = std::chrono::steady_clock::now();

  // 没有观测也要出图：图像先显示出来，比等观测齐全更容易看出「卡在哪」。
  if (snapshot.observation != nullptr) {
    ColorSource colorSource;
    colorSource.image = &snapshot.image;
    colorSource.fx = mIntrinsics.fx;
    colorSource.fy = mIntrinsics.fy;
    colorSource.cx = mIntrinsics.cx;
    colorSource.cy = mIntrinsics.cy;
    snapshot.map = mMapAccumulator.ingest(*snapshot.observation, colorSource, denseSnapshot());
  }

  snapshot.frameIndex = frameIndex;
  snapshot.frameCount = mFrameCount;
  // D2/D3：累计耗时与后台 BA 状态跟着这一帧一起送出去。在这里取而不是 UI 回头
  // 问 `System`，是因为 `System` 归本线程所有——UI 直接调它的 getter 就是跨线程
  // 读非原子的 double，而 `timings` 每帧都在被写。
  if (mSystem != nullptr) {
    snapshot.timings = mSystem->stageTimings();
    snapshot.backend = mSystem->backendStats();
    snapshot.backendEnabled = mSystem->settings().localMapping.asyncLocalBa;
    snapshot.settings = mSettings;
  }
  mSlot->publish(std::move(snapshot));

  const auto publishDone = std::chrono::steady_clock::now();
  static const bool trace = qEnvironmentVariableIsSet("SFC_VIEWER_TRACE");
  if (trace && frameIndex % 30 == 0) {
    const auto millis = [](auto from, auto to) {
      return std::chrono::duration<double, std::milli>(to - from).count();
    };
    std::fprintf(stderr, "[trace] frame=%d image=%.1fms total=%.1fms\n", frameIndex,
                 millis(publishStart, imageDone), millis(publishStart, publishDone));
  }
}

bool SlamWorker::rebuildPipeline() {
  releasePipeline();
  try {
    mSystem = std::make_unique<system::System>(defaultSettingsPath().toStdString());
  } catch (const std::exception& error) {
    emit datasetFailed(QStringLiteral("创建 SLAM 流水线失败：%1（配置文件：%2）")
                           .arg(QString::fromUtf8(error.what()), defaultSettingsPath()));
    return false;
  }
  mSystem->setObserver(&mSink);
  mIntrinsics = mSystem->settings().camera.intrinsics;
  mSettings = std::make_shared<const io::Settings>(mSystem->settings());
  // 稠密重建默认关闭（跑批零开销），viewer 是唯一需要它的消费者，所以在这里开。
  // 融合在核心库的后台线程里做，SLAM 线程只多一次「深拷贝位姿+深度入队」。
  system::DenseMapConfig denseConfig;
  denseConfig.voxelSizeMeters = 0.02;
  denseConfig.pixelStride = 2;
  mSystem->setDenseMapConfig(denseConfig);
  return true;
}

std::shared_ptr<const system::DenseMapSnapshot> SlamWorker::denseSnapshot() const {
  return mSystem == nullptr ? nullptr : mSystem->denseMap();
}

void SlamWorker::releasePipeline() {
  // 顺序要紧：System 析构会读 Map 与轨迹，而它们的数据源是数据集读出的帧；
  // 数据集本身不持有 System 的引用，但先放 System 更符合「消费者先退」的直觉。
  mSystem.reset();
  mSettings.reset();
  mMapAccumulator.reset();
  static_cast<void>(mSink.take());
}

}  // namespace sfc_slam::viewer
