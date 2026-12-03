#pragma once
/**
 * @file main_window.h
 * @brief 主窗口：工具栏 + 主图像 + 右侧监控/3D + 状态栏，并持有 SLAM 工作线程。
 *
 * ## 版式（T4）
 * 四块卡片落在设计稿坐标上（误差 ≤4px）：工具栏 64、状态栏 41、外边距与卡片
 * 间距都是 16；左列吃满剩余宽度（1600−16×2−472−16 = 1080），右列固定 472；
 * 右列上半监控面板固定 320，3D 面板吃掉 802−320−16 = 466。用布局表达这些关系
 * 而不是绝对坐标，是为了窗口放大时右列不改宽、左列变宽。
 *
 * ## 线程边界（T5）
 * 本类**不碰** `system::System`，也不碰 `map::Map`：所有 SLAM 调用都在
 * `SlamWorker` 所在线程里，UI 线程只做两件事——把命令排队送过去、每 16 ms 读一次
 * `SnapshotSlot`。这条线是硬的：`Map` 无锁，一旦在这里读它就是数据竞争。
 *
 * ## 为什么按钮的回调只发信号
 * 重放要重建 `System` 并空跑几百帧（几十秒），期间任何新的 seek 都只会让状态更乱。
 * 所以交互入口统一过 `setBusy()`，忙碌时控件自己禁用，而不是在 worker 里丢弃命令。
 */
#include <cstdint>
#include <memory>

#include <QElapsedTimer>
#include <QMainWindow>

#include "io/settings.h"
#include "viewer/frame_cache.h"
#include "viewer/log_store.h"
#include "viewer/process_meter.h"
#include "viewer/trajectory_error.h"
#include "viewer/update_feed.h"

class QCloseEvent;
class QDockWidget;
class QLabel;
class QPushButton;
class QThread;
class QTimer;

namespace sfc_slam::viewer {

class ImageCanvas;
class LogPanel;
class MapCanvas;
class MonitorPanel;
class PanelWidget;
class PlaybackBar;
class SlamWorker;
class SnapshotSlot;
class UpdateDialog;
class UpdateService;
struct FrameSnapshot;
struct UpdateCheckResult;

class MainWindow final : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;

  MainWindow(const MainWindow&) = delete;
  MainWindow& operator=(const MainWindow&) = delete;

  /// 直接打开指定数据集（命令行参数用；不弹对话框）。
  void openDataset(const QString& datasetPath);

 protected:
  /// 关窗顺序：先把 `shutdown()` 送进 worker 线程并等它做完（`System` 析构会跑
  /// 全局 BA、写轨迹），再退线程。反过来的话最后一段轨迹会丢。
  void closeEvent(QCloseEvent* event) override;

 private:
  void buildToolBar();
  void buildContent();
  void buildStatusBar();

  /// 建工作线程、接命令与信号、起轮询定时器。
  void setUpWorker();
  /// 16 ms 轮询快照；只有版本号变化才刷新控件。
  void refreshFromSnapshot();
  /// 选数据集目录并送给 worker。
  void openDatasetDialog();
  /// 把快照铺到监控面板、主图像画布与播放条上。
  void applySnapshot(const FrameSnapshot& snapshot);
  /// 状态栏右侧的 SLAM 状态文字。
  void setStatusState(const QString& text);
  /// 状态栏左侧的数据集文字。
  void setStatusPath(const QString& text);
  /// 忙碌态：重放/加载期间禁用交互，避免命令排队。
  void setBusy(bool busy, const QString& hint = QString());
  /// 采一次进程资源读数并刷到监控面板。
  void updateProcessMeter();
  /// 建工具栏开关并接上它们控制的画布。
  void setUpToggles(QWidget* bar);
  /// 把开关接到画布上；必须在 `buildContent()` 之后调用（画布在那时才存在）。
  void connectToggles();
  /// 建可折叠的日志抽屉（默认收起，不占设计稿的版式）。
  void setUpLogDock();
  /// 建更新检查：启动后后台查一次，状态栏按钮可手动再查。
  void setUpUpdater();
  /// 发起一次检查。`userInitiated` 为真时无论有没有更新都弹对话框。
  void triggerUpdateCheck(bool userInitiated);
  /// 展示检查结果：版本对比 + 变更说明 + 一键更新。
  void openUpdateDialog(const UpdateCheckResult& result);

  /// 把缓存里的一帧铺到界面，并让 SLAM 暂停。缓存命中不到时什么都不做。
  void showCachedFrame(std::size_t frameIndex);
  /// 回到「跟着 SLAM 走」的状态：清掉回放提示。
  void leaveCachedView();
  /// 处理「跳到第 n 帧」：缓存命中就读缓存，否则才让 worker 重建重放。
  void requestFrame(std::size_t frameIndex);

  SnapshotSlot* mSlot = nullptr;
  QThread* mWorkerThread = nullptr;
  SlamWorker* mWorker = nullptr;
  QTimer* mPollTimer = nullptr;
  /// 已经渲染过的快照版本号，用来判断「有没有新帧」。
  std::uint64_t mSeenVersion = 0;
  /// 帧率统计窗口。
  QElapsedTimer mFpsTimer;
  int mFramesInWindow = 0;
  bool mBusy = false;
  bool mPlaying = false;
  /// 数据集总帧数（`datasetOpened` 带来）；拖进度条时用它判越界。
  int mFrameCount = 0;
  QString mDatasetName;
  /// 真值轨迹与误差统计；数据集没有 groundtruth.txt 时保持空。
  TrajectoryErrorMeter mErrorMeter;
  /// 已显示过的帧（观测 + JPEG）。往回退/拖动时先查它，命中就不动 SLAM。
  FrameCache mFrameCache;
  /// 当前画面是否来自缓存（而不是 SLAM 刚算出的帧）。
  bool mShowingCached = false;
  /// 缓存视图里正在看第几帧；不在缓存视图时无意义。
  std::size_t mCachedFrameIndex = 0;
  /// SLAM 自己跑到第几帧了（缓存视图下用它提示「SLAM 已停在 N」）。
  std::size_t mSlamFrameIndex = 0;

  QPushButton* mOpenDataset = nullptr;
  /// 最近一次成功打开的数据集目录，给「选择数据集」对话框做当前选中项。
  QString mDatasetPath;

  /// 打开只读的参数对话框。参数来自 `FrameSnapshot::settings`（第一帧之前是空的，
  /// 那时按钮置灰——没跑起来的流水线没有「当前生效的参数」可言）。
  QPushButton* mParameterButton = nullptr;
  /// 最近一帧带回来的配置快照，供参数对话框渲染。
  std::shared_ptr<const io::Settings> mSettings;
  /// 工具栏五个开关：前两个控制主图像叠加，后三个控制 3D 面板（T7 接通）。
  QPushButton* mFeatureToggle = nullptr;
  QPushButton* mMapPointToggle = nullptr;
  QPushButton* mTrajectoryToggle = nullptr;
  QPushButton* mKeyFrameToggle = nullptr;
  QPushButton* mMatchToggle = nullptr;
  /// 进程资源读数：只在帧率窗口的节拍上采（500 ms），不跟每帧走。
  ProcessMeter mProcessMeter;
  /// 日志缓冲（线程安全）+ 展示它的抽屉。sink 在 `setUpWorker()` 里挂上，
  /// 在析构函数里摘掉——必须在 SLAM 线程全部退出之后。
  LogStore mLogStore;
  LogPanel* mLogPanel = nullptr;
  QDockWidget* mLogDock = nullptr;
  QPushButton* mLogToggle = nullptr;
  /// 更新检查：服务在构造时按 exe 路径推断安装布局，源码树里的构建目录只提示不更新。
  UpdateService* mUpdateService = nullptr;
  /// 状态栏右侧的更新入口；有新版本时文案变成「更新 vX.Y.Z」。
  QPushButton* mUpdateButton = nullptr;
  /// 正在展示的更新对话框（模态），为空表示没开。
  UpdateDialog* mUpdateDialog = nullptr;
  /// 上一次检查拿到的发布信息，点「立即更新」时要用它的下载地址。
  std::shared_ptr<const ReleaseInfo> mPendingRelease;
  /// 本次检查是不是用户主动点出来的（决定「已是最新」要不要弹窗）。
  bool mUpdateCheckIsUserInitiated = false;
  PanelWidget* mImagePanel = nullptr;
  ImageCanvas* mImageCanvas = nullptr;
  PlaybackBar* mPlayback = nullptr;
  MonitorPanel* mMonitor = nullptr;
  PanelWidget* mMapPanel = nullptr;
  MapCanvas* mMapCanvas = nullptr;
  QLabel* mStatusPath = nullptr;
  QLabel* mStatusState = nullptr;
  QLabel* mStatusBuild = nullptr;
};

}  // namespace sfc_slam::viewer
