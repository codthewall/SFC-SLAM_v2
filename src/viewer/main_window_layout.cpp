#include "viewer/main_window.h"

#include <QDockWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

#include "viewer/image_canvas.h"
#include "viewer/observation_display.h"
#include "viewer/main_window_internal.h"
#include "viewer/map_canvas.h"
#include "viewer/monitor_panel.h"
#include "viewer/parameter_dialog.h"
#include "viewer/panel_widget.h"
#include "viewer/playback_bar.h"
#include "viewer/process_meter.h"
#include "viewer/slam_worker.h"
#include "viewer/theme.h"

namespace sfc_slam::viewer {

void MainWindow::buildToolBar() {
  auto* bar = new QWidget(this);
  bar->setObjectName(QStringLiteral("ToolBar"));
  bar->setFixedHeight(theme::toolbarHeight());

  auto* layout = new QHBoxLayout(bar);
  layout->setContentsMargins(theme::gap(), 0, theme::gap(), 0);
  layout->setSpacing(8);

  auto* title = new QLabel(QStringLiteral("SFC-SLAM"), bar);
  QFont titleFont = title->font();
  titleFont.setFamily(theme::fontFamily());
  titleFont.setPixelSize(theme::titlePixelSize());
  titleFont.setBold(true);
  title->setFont(titleFont);

  layout->addWidget(title);
  layout->addSpacing(8);

  setUpToggles(bar);
  layout->addWidget(mFeatureToggle);
  layout->addWidget(mMapPointToggle);
  layout->addWidget(mTrajectoryToggle);
  layout->addWidget(mKeyFrameToggle);
  layout->addWidget(mMatchToggle);

  layout->addStretch(1);

  // 日志是排查工具而不是主视图：设计稿上没有它，所以做成工具栏开关 + 底部抽屉。
  mLogToggle = new QPushButton(QStringLiteral("日志"), bar);
  mLogToggle->setProperty("pill", QStringLiteral("true"));
  mLogToggle->setCheckable(true);
  mLogToggle->setCursor(Qt::PointingHandCursor);
  mLogToggle->setToolTip(QStringLiteral("展开发往控制台的那些日志（SLAM 侧 spdlog 输出）"));
  connect(mLogToggle, &QPushButton::toggled, this, [this](bool checked) {
    if (mLogDock != nullptr) {
      mLogDock->setVisible(checked);
    }
  });
  layout->addWidget(mLogToggle);

  mParameterButton = new QPushButton(QStringLiteral("参数"), bar);
  mParameterButton->setProperty("pill", QStringLiteral("true"));
  mParameterButton->setChecked(true);
  mParameterButton->setCursor(Qt::PointingHandCursor);
  mParameterButton->setEnabled(false);
  mParameterButton->setToolTip(QStringLiteral("查看本次运行生效的参数（流水线起来之后可用）"));
  connect(mParameterButton, &QPushButton::clicked, this, [this] {
    if (mSettings == nullptr) {
      return;
    }
    ParameterDialog dialog(*mSettings, this);
    dialog.exec();
  });
  layout->addWidget(mParameterButton);

  mOpenDataset = new QPushButton(QStringLiteral("打开数据集"), bar);
  mOpenDataset->setProperty("pill", QStringLiteral("true"));
  mOpenDataset->setChecked(true);
  mOpenDataset->setCursor(Qt::PointingHandCursor);
  layout->addWidget(mOpenDataset);
}

void MainWindow::setUpToggles(QWidget* bar) {
  // 设计稿里这五个开关是「显示什么」的唯一入口；默认三个开、两个关。
  mFeatureToggle = detail::makePillToggle(bar, QStringLiteral("特征点"), true);
  mMapPointToggle = detail::makePillToggle(bar, QStringLiteral("稠密地图"), true);
  mTrajectoryToggle = detail::makePillToggle(bar, QStringLiteral("实时轨迹"), true);
  mKeyFrameToggle = detail::makePillToggle(bar, QStringLiteral("关键帧"), false);
  mMatchToggle = detail::makePillToggle(bar, QStringLiteral("匹配线"), false);

  // 提示语不能省：这五个开关里至少两个的语义一眼看不出来（匹配线连的是参考帧位置，
  // 不是本帧的重投影），不写清楚就会被当成 bug。
  mFeatureToggle->setToolTip(QStringLiteral("青绿点=通过重投影检验的内点，灰点=其余特征点"));
  mMapPointToggle->setToolTip(QStringLiteral("3D 面板显示地图点云"));
  mTrajectoryToggle->setToolTip(QStringLiteral("3D 面板显示已走过的轨迹"));
  mKeyFrameToggle->setToolTip(QStringLiteral("3D 面板显示关键帧视锥"));
  mMatchToggle->setToolTip(
      QStringLiteral("从本帧特征点连到该地图点在**参考关键帧**里的像素位置；\n"
                     "相机移动大时线会很长，这是正常的——两端分别在两张图上。"));
}

void MainWindow::connectToggles() {
  // 必须等 buildContent() 造完画布才连：工具栏先建、画布后建，在这里连才拿得到非空的画布。
  connect(mFeatureToggle, &QPushButton::toggled, mImageCanvas, &ImageCanvas::setFeaturesVisible);
  connect(mMatchToggle, &QPushButton::toggled, mImageCanvas, &ImageCanvas::setMatchesVisible);
  mImageCanvas->setFeaturesVisible(mFeatureToggle->isChecked());
  mImageCanvas->setMatchesVisible(mMatchToggle->isChecked());

  // 3D 三个开关的去处。MapCanvas 本阶段只存状态（绘制在 T7 补），但开关一按就有
  // 消费者，不会出现「按下去没反应也没人管」的死控件。
  connect(mMapPointToggle, &QPushButton::toggled, mMapCanvas, &MapCanvas::setMapPointsVisible);
  connect(mTrajectoryToggle, &QPushButton::toggled, mMapCanvas, &MapCanvas::setTrajectoryVisible);
  connect(mKeyFrameToggle, &QPushButton::toggled, mMapCanvas, &MapCanvas::setKeyFramesVisible);
  mMapCanvas->setMapPointsVisible(mMapPointToggle->isChecked());
  mMapCanvas->setTrajectoryVisible(mTrajectoryToggle->isChecked());
  mMapCanvas->setKeyFramesVisible(mKeyFrameToggle->isChecked());
}

void MainWindow::updateProcessMeter() {
  mProcessMeter.sample();
  mMonitor->setCpuPercent(mProcessMeter.cpuPercent());
  mMonitor->setMemoryMegabytes(mProcessMeter.memoryMegabytes());
}

void MainWindow::buildContent() {
  auto* content = new QWidget(this);
  content->setObjectName(QStringLiteral("ContentArea"));

  auto* columns = new QHBoxLayout(content);
  columns->setContentsMargins(theme::gap(), theme::gap(), theme::gap(), theme::gap());
  columns->setSpacing(theme::gap());

  // ---- 左列：主图像 + 播放条 ----
  mImagePanel = new PanelWidget(content);
  mImagePanel->setTitle(QStringLiteral("主图像"));

  mImageCanvas = new ImageCanvas(mImagePanel);
  mPlayback = new PlaybackBar(mImagePanel);
  mPlayback->setFixedHeight(44);

  mImagePanel->contentLayout()->addWidget(mImageCanvas, 1);
  mImagePanel->contentLayout()->addWidget(mPlayback);
  columns->addWidget(mImagePanel, 1);

  // ---- 右列：监控 + 3D ----
  auto* side = new QWidget(content);
  side->setFixedWidth(theme::sidePanelWidth());
  auto* sideLayout = new QVBoxLayout(side);
  sideLayout->setContentsMargins(0, 0, 0, 0);
  sideLayout->setSpacing(theme::gap());

  mMonitor = new MonitorPanel(side);
  mMonitor->setFixedHeight(theme::monitorPanelHeight());
  sideLayout->addWidget(mMonitor);

  mMapPanel = new PanelWidget(side);
  mMapPanel->setTitle(QStringLiteral("实时建图与轨迹"));
  // 3D 画布将来可能换成 QOpenGLWidget，而 QGraphicsDropShadowEffect 套在
  // QOpenGLWidget 的祖先上会导致整块不刷新（交接 §8），这里直接不开阴影。
  mMapPanel->setShadowEnabled(false);

  mMapCanvas = new MapCanvas(mMapPanel);
  mMapPanel->contentLayout()->addWidget(mMapCanvas, 1);
  sideLayout->addWidget(mMapPanel, 1);

  columns->addWidget(side);
}

void MainWindow::buildStatusBar() {
  auto* bar = new QWidget(this);
  bar->setObjectName(QStringLiteral("StatusBar"));
  bar->setFixedHeight(theme::statusBarHeight());

  auto* layout = new QHBoxLayout(bar);
  layout->setContentsMargins(theme::gap(), 0, theme::gap(), 0);
  layout->setSpacing(16);

  mStatusPath = new QLabel(QStringLiteral("数据集：未加载"), bar);
  mStatusPath->setObjectName(QStringLiteral("StatusText"));
  mStatusState = new QLabel(QStringLiteral("SLAM：空闲"), bar);
  mStatusState->setObjectName(QStringLiteral("StatusText"));
  mStatusBuild = new QLabel(QStringLiteral("仅支持 RGB-D · v0"), bar);
  mStatusBuild->setObjectName(QStringLiteral("StatusText"));

  // 更新入口常驻状态栏：平时是「检查更新」，发现新版本后变成「更新 vX.Y.Z」。
  // 放在状态栏而不是工具栏，是因为它不属于调试流程，不该抢工具栏的注意力。
  mUpdateButton = new QPushButton(QStringLiteral("检查更新"), bar);
  mUpdateButton->setObjectName(QStringLiteral("StatusAction"));
  mUpdateButton->setCursor(Qt::PointingHandCursor);
  mUpdateButton->setToolTip(
      QStringLiteral("从发布页检查是否有新版本（也可以在启动时自动检查）"));
  connect(mUpdateButton, &QPushButton::clicked, this, [this]() { triggerUpdateCheck(true); });

  layout->addWidget(mStatusPath, 1);
  layout->addWidget(mStatusState);
  layout->addWidget(mUpdateButton);
  layout->addWidget(mStatusBuild);
}

}  // namespace sfc_slam::viewer
