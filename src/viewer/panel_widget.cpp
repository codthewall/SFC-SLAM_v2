#include "viewer/panel_widget.h"

#include <QGraphicsDropShadowEffect>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

PanelWidget::PanelWidget(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("Card"));
  // 卡片底色/描边/圆角由 QSS 的 `QFrame#Card` 负责；这里只管布局骨架。

  auto* header = new QHBoxLayout();
  header->setContentsMargins(0, 0, 0, 0);
  header->setSpacing(8);

  mTitle = new QLabel(this);
  mTitle->setObjectName(QStringLiteral("CardTitle"));
  mHint = new QLabel(this);
  mHint->setObjectName(QStringLiteral("CardHint"));
  mHint->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  header->addWidget(mTitle);
  header->addStretch(1);
  header->addWidget(mHint);

  mContentLayout = new QVBoxLayout();
  mContentLayout->setContentsMargins(0, 0, 0, 0);
  mContentLayout->setSpacing(8);

  auto* root = new QVBoxLayout(this);
  // 内边距取 theme::cardPadding()：设计稿四块面板都是 16。
  root->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  root->setSpacing(10);
  root->addLayout(header);
  root->addLayout(mContentLayout, 1);

  setShadowEnabled(true);
}

void PanelWidget::setTitle(const QString& title) { mTitle->setText(title); }

void PanelWidget::setHint(const QString& hint) { mHint->setText(hint); }

void PanelWidget::setShadowEnabled(bool enabled) {
  if (!enabled) {
    setGraphicsEffect(nullptr);
    return;
  }
  auto* shadow = new QGraphicsDropShadowEffect(this);
  shadow->setBlurRadius(16.0);  // σ=8 的两倍半径，Qt 用半径而非 σ
  shadow->setOffset(0.0, 4.0);  // 设计稿 dy=4
  shadow->setColor(QColor(59, 58, 53, 10));  // #3B3A35 @ 4% 不透明度
  setGraphicsEffect(shadow);
}

}  // namespace sfc_slam::viewer
