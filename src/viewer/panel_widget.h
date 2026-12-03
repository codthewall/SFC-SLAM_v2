#pragma once

/**
 * @file panel_widget.h
 * @brief 卡片容器：圆角面板 + 标题 + 右上角提示 + 内容区。
 *
 * 设计稿里四块面板（主图像、监控、3D、日志）都是同一个形状，只有标题和内容不同。
 * 抽出来的收益不是省几行——是「描边 1px、圆角 14、内边距 16、阴影 dy4/σ8」这组
 * 数字只有一处定义，F3 逐项贴合时改一次就四处对齐。
 *
 * 阴影用 `QGraphicsDropShadowEffect`，**不能**套在 QOpenGLWidget 的祖先上
 * （交接 §8：QOpenGLWidget 与图形效果叠加会让整块内容不刷新）。3D 面板因此自己
 * 关掉阴影（`setShadowEnabled(false)`）。
 */

#include <QFrame>

class QLabel;
class QVBoxLayout;

namespace sfc_slam::viewer {

class PanelWidget : public QFrame {
  Q_OBJECT

 public:
  explicit PanelWidget(QWidget* parent = nullptr);

  /// 标题（左上角，15px 半粗）。
  void setTitle(const QString& title);
  /// 右上角灰色小字提示，例如「共 633 帧」。
  void setHint(const QString& hint);
  /// 关掉阴影：仅 3D 面板需要。
  void setShadowEnabled(bool enabled);

  /// 内容区布局，调用方往里塞控件。
  [[nodiscard]] QVBoxLayout* contentLayout() const { return mContentLayout; }

 private:
  QLabel* mTitle = nullptr;
  QLabel* mHint = nullptr;
  QVBoxLayout* mContentLayout = nullptr;
};

}  // namespace sfc_slam::viewer
