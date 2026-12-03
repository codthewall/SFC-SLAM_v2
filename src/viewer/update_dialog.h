#pragma once
/**
 * @file update_dialog.h
 * @brief 更新预览对话框：显示版本对比与变更说明，并把「现在更新」交给调用者。
 *
 * 对话框自己不下载、不写文件——它只发 `installRequested()`，由窗口转给
 * `UpdateService`，再把进度/结果回调到 `setProgress()` / `showError()` /
 * `showReadyToRestart()`。这样它可以在测试里被直接实例化，不需要网络。
 */
#include <QDialog>

#include "viewer/update_feed.h"

class QHBoxLayout;
class QLabel;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;

namespace sfc_slam::viewer {

/// 界面需要的检查结果（不复用 `UpdateCheckResult`，避免头文件互相包含）。
struct UpdatePresentation {
  QString currentVersion;
  ReleaseInfo release;
  bool hasUpdate = false;
  QString error;       ///< 检查失败原因；空表示成功
  bool packaged = false;  ///< 是否允许一键更新（源码树里的构建目录不允许）
};

class UpdateDialog final : public QDialog {
  Q_OBJECT

 public:
  explicit UpdateDialog(const UpdatePresentation& presentation, QWidget* parent = nullptr);

  /// 进入「下载中」，并把按钮切到不可点。
  void setBusy(bool busy);
  void setProgress(qint64 received, qint64 total);
  /// 下载/解压失败：留在对话框里显示原因，用户还能重试。
  void showError(const QString& message);
  /// 新版本已铺好，只剩重启。
  void showReadyToRestart();

  /// 给测试用：当前显示的版本行与说明文本。
  QString versionSummaryText() const;
  QString notesText() const;
  bool installButtonEnabled() const;
  bool releasePageButtonEnabled() const;

 signals:
  void installRequested();
  void openReleasePageRequested();

 private:
  void buildHeader();
  void buildBody();
  void buildFooter();

  UpdatePresentation mPresentation;
  QLabel* mVersionLabel = nullptr;
  QLabel* mStatusLabel = nullptr;
  QPlainTextEdit* mNotes = nullptr;
  QProgressBar* mProgress = nullptr;
  QHBoxLayout* mFooter = nullptr;
  QPushButton* mInstallButton = nullptr;
  QPushButton* mReleasePageButton = nullptr;
  QPushButton* mLaterButton = nullptr;
};

}  // namespace sfc_slam::viewer
