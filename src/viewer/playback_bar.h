#pragma once

/**
 * @file playback_bar.h
 * @brief 主图像下方的播放条：上一帧 / 播放·暂停 / 下一帧 / 时间 / 进度 / 总帧数。
 *
 * 这个类只管**显示与输入**，不持有任何播放状态：用户拖进度条时它只发出
 * `seekRequested(帧号)`，由 `MainWindow` 决定这次跳转属于「缓存回放」还是
 * 「重建 System 重放」（交接 §6.3 的三种语义）。把语义放进控件里，会导致
 * 「暂停中拖动」与「运行中拖动」两套状态散布在 UI 层。
 */

#include <QWidget>

class QLabel;
class QPushButton;
class QSlider;

namespace sfc_slam::viewer {

class PlaybackBar final : public QWidget {
  Q_OBJECT

 public:
  explicit PlaybackBar(QWidget* parent = nullptr);

  /// 设置总帧数；0 表示还没有数据集（进度条与按钮全部禁用）。
  void setFrameCount(int count);
  /// 设置当前帧号（0 起始），不触发信号。
  void setCurrentFrame(int index);
  /// 当前帧时间戳显示，例如 `1305031102.175`。
  void setTimestamp(double seconds);
  /// 播放/暂停按钮的图标语义切换。
  void setPlaying(bool playing);
  /// 回放缓存生效时，进度条右侧提示「回放中」。
  void setHint(const QString& hint);
  /// 是否允许交互（重建 System 重放期间要禁用，避免命令排队）。
  void setInteractive(bool interactive);

  [[nodiscard]] int currentFrame() const;

 signals:
  /// 点了「上一帧」。
  void previousFrameRequested();
  /// 点了「下一帧」。
  void nextFrameRequested();
  /// 点了播放/暂停。
  void playPauseToggled();
  /// 用户拖动进度条并松手（拖动过程中不发，避免每像素重建 System）。
  void seekRequested(int frameIndex);

 private:
  QPushButton* mPrevious = nullptr;
  QPushButton* mPlay = nullptr;
  QPushButton* mNext = nullptr;
  QLabel* mTimestamp = nullptr;
  QSlider* mProgress = nullptr;
  QLabel* mFrameLabel = nullptr;
  QLabel* mHint = nullptr;
  int mFrameCount = 0;
  bool mInteractive = true;
};

}  // namespace sfc_slam::viewer
