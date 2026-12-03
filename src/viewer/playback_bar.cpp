#include "viewer/playback_bar.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSlider>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

namespace {

/// 播放条上的图标按钮：文字用符号，样式交给 `QPushButton[flat="viewer"]`。
QPushButton* makeBarButton(QWidget* parent, const QString& glyph, const QString& tooltip) {
  auto* button = new QPushButton(glyph, parent);
  // flat="viewer" 是 QSS 里的自定义选择器，和 QPushButton::flat 属性无关。
  button->setProperty("flat", QStringLiteral("viewer"));
  button->setToolTip(tooltip);
  button->setCursor(Qt::PointingHandCursor);
  button->setFixedSize(34, 34);
  return button;
}

}  // namespace

PlaybackBar::PlaybackBar(QWidget* parent) : QWidget(parent) {
  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(theme::cardPadding(), 0, theme::cardPadding(), 0);
  layout->setSpacing(8);

  mPrevious = makeBarButton(this, QStringLiteral("⟨"), QStringLiteral("上一帧（只回放缓存，不改变 SLAM 状态）"));
  mPlay = makeBarButton(this, QStringLiteral("▶"), QStringLiteral("播放/暂停"));
  mNext = makeBarButton(this, QStringLiteral("⟩"), QStringLiteral("下一帧（单步推进 SLAM）"));

  mTimestamp = new QLabel(QStringLiteral("--:--"), this);
  mTimestamp->setObjectName(QStringLiteral("StatusText"));
  mTimestamp->setMinimumWidth(96);

  mProgress = new QSlider(Qt::Horizontal, this);
  mProgress->setRange(0, 0);
  mProgress->setSingleStep(1);
  mProgress->setPageStep(10);

  mFrameLabel = new QLabel(QStringLiteral("共 0 帧"), this);
  mFrameLabel->setObjectName(QStringLiteral("StatusText"));

  mHint = new QLabel(QString(), this);
  mHint->setObjectName(QStringLiteral("StatusText"));

  layout->addWidget(mPrevious);
  layout->addWidget(mPlay);
  layout->addWidget(mNext);
  layout->addSpacing(6);
  layout->addWidget(mTimestamp);
  layout->addWidget(mProgress, 1);
  layout->addWidget(mHint);
  layout->addWidget(mFrameLabel);

  connect(mPrevious, &QPushButton::clicked, this, &PlaybackBar::previousFrameRequested);
  connect(mNext, &QPushButton::clicked, this, &PlaybackBar::nextFrameRequested);
  connect(mPlay, &QPushButton::clicked, this, &PlaybackBar::playPauseToggled);
  // 只在松手时发 seek：拖动过程中每移动一格就重建 System 会卡死界面。
  connect(mProgress, &QSlider::sliderReleased, this, [this]() { emit seekRequested(mProgress->value()); });

  setInteractive(false);
}

void PlaybackBar::setFrameCount(int count) {
  mFrameCount = count;
  mProgress->setRange(0, count > 0 ? count - 1 : 0);
  mFrameLabel->setText(QStringLiteral("共 %1 帧").arg(count));
}

void PlaybackBar::setCurrentFrame(int index) {
  if (mProgress->isSliderDown()) {
    return;  // 用户正在拖，别把手柄拽回去
  }
  mProgress->setValue(index);
}

void PlaybackBar::setTimestamp(double seconds) {
  mTimestamp->setText(seconds > 0.0 ? QString::number(seconds, 'f', 3) : QStringLiteral("--:--"));
}

void PlaybackBar::setPlaying(bool playing) {
  mPlay->setText(playing ? QStringLiteral("❚❚") : QStringLiteral("▶"));
}

void PlaybackBar::setHint(const QString& hint) { mHint->setText(hint); }

void PlaybackBar::setInteractive(bool interactive) {
  mInteractive = interactive;
  const bool hasFrames = mFrameCount > 0;
  mPrevious->setEnabled(interactive && hasFrames);
  mPlay->setEnabled(interactive && hasFrames);
  mNext->setEnabled(interactive && hasFrames);
  mProgress->setEnabled(interactive && hasFrames);
}

int PlaybackBar::currentFrame() const { return mProgress->value(); }

}  // namespace sfc_slam::viewer
