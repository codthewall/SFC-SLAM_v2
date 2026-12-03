#ifndef SFC_SLAM_VIEWER_MAIN_WINDOW_INTERNAL_H
#define SFC_SLAM_VIEWER_MAIN_WINDOW_INTERNAL_H

#include <QPushButton>
#include <QString>
#include <QWidget>

#include <QtGlobal>

/// `MainWindow` 的实现按职责拆成几个 .cpp（窗口装配 / 工具栏与布局 / worker 与数据集 /
/// 播放控制 / 日志抽屉）。这些是它们共用的小工具与节拍常数——各拆一份副本迟早会漂。
namespace sfc_slam::viewer::detail {

/// 轮询间隔。60 Hz 与设计稿的视频帧率一致；再快只是空转，再慢播放条会拖影。
inline constexpr int kPollIntervalMs = 16;

/// 帧率统计窗口（毫秒）。太短会跳，太长看不出卡顿。
inline constexpr qint64 kFpsWindowMs = 500;

/// 工具栏上的胶囊开关：可勾选，样式由 QSS 的 `[pill="true"]` 决定。
inline QPushButton* makePillToggle(QWidget* parent, const QString& text, bool checked) {
  auto* button = new QPushButton(text, parent);
  button->setCheckable(true);
  button->setChecked(checked);
  button->setProperty("pill", QStringLiteral("true"));
  button->setCursor(Qt::PointingHandCursor);
  return button;
}

}  // namespace sfc_slam::viewer::detail

#endif  // SFC_SLAM_VIEWER_MAIN_WINDOW_INTERNAL_H
