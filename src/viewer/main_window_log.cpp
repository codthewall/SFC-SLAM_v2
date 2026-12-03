#include "viewer/main_window.h"

#include <QDockWidget>
#include <QPushButton>

#include "viewer/log_panel.h"
#include "viewer/log_store.h"
#include "viewer/main_window_internal.h"
#include "viewer/theme.h"

namespace sfc_slam::viewer {

void MainWindow::setUpLogDock() {
  auto* dock = new QDockWidget(QStringLiteral("运行日志"), this);
  dock->setObjectName(QStringLiteral("LogDock"));
  dock->setAllowedAreas(Qt::BottomDockWidgetArea | Qt::RightDockWidgetArea);
  dock->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                    QDockWidget::DockWidgetClosable);
  mLogPanel = new LogPanel(&mLogStore, dock);
  dock->setWidget(mLogPanel);
  addDockWidget(Qt::BottomDockWidgetArea, dock);
  // 默认收起：设计稿上没有日志区，展开时它压在底部，作为排查工具出现。
  dock->hide();
  mLogDock = dock;

  // 抽屉被关掉时，工具栏开关也要跟着弹起，否则两边状态会打架。
  connect(dock, &QDockWidget::visibilityChanged, this, [this](bool visible) {
    if (mLogToggle != nullptr) {
      mLogToggle->setChecked(visible);
    }
  });
  connect(mLogPanel, &LogPanel::clearRequested, this, [this] { mLogStore.clear(); });
}


}  // namespace sfc_slam::viewer
