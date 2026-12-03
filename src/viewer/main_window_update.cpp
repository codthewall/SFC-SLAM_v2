#include <QCoreApplication>
#include <QLabel>
#include <QProcess>
#include <QPushButton>
#include <QStandardPaths>
#include <QTimer>

#include "viewer/main_window.h"
#include "viewer/theme.h"
#include "viewer/update_dialog.h"
#include "viewer/update_installer.h"
#include "viewer/update_service.h"
#include "viewer/viewer_version.h"

namespace sfc_slam::viewer {
namespace {

/// 启动后等这么久再查：先把窗口和数据跑起来，别让一次网络请求挡住首帧。
constexpr int kStartupCheckDelayMs = 1500;

/// 允许用环境变量换更新源，便于内测指向别的仓库或本地 mock。
QUrl feedUrlFromEnvironment() {
  const QString override = qEnvironmentVariable("SFC_VIEWER_UPDATE_FEED");
  return override.isEmpty() ? defaultFeedUrl() : QUrl(override);
}

}  // namespace

void MainWindow::setUpUpdater() {
  mUpdateService = new UpdateService(feedUrlFromEnvironment(),
                                     QString::fromUtf8(version::kVersion), this);
  mStatusBuild->setText(QStringLiteral("仅支持 RGB-D · v%1").arg(
      QString::fromUtf8(version::kVersion)));

  connect(mUpdateService, &UpdateService::checkFinished, this,
          [this](const UpdateCheckResult& result) {
            const bool userInitiated = mUpdateCheckIsUserInitiated;
            mUpdateCheckIsUserInitiated = false;
            if (mUpdateButton != nullptr && result.hasUpdate) {
              // 有新版本时常驻一个入口，用户这次不升也随时能升。
              mUpdateButton->setText(QStringLiteral("更新 v%1").arg(result.release.version));
            }
            if (userInitiated || result.hasUpdate) {
              openUpdateDialog(result);
            }
          });

  connect(mUpdateService, &UpdateService::downloadProgress, this,
          [this](qint64 received, qint64 total) {
            if (mUpdateDialog != nullptr) {
              mUpdateDialog->setProgress(received, total);
            }
          });

  connect(mUpdateService, &UpdateService::staged, this,
          [this](const QString& applyScript, const QString& error) {
            if (mUpdateDialog != nullptr) {
              if (error.isEmpty()) {
                mUpdateDialog->showReadyToRestart();
              } else {
                mUpdateDialog->showError(error);
                return;
              }
            }
            if (applyScript.isEmpty()) {
              return;
            }
            // 批处理等本进程退出后再覆盖文件；这里只负责把它拉起来然后自己走人。
            const QString workingDirectory = mUpdateService->layout().installDir;
            if (!QProcess::startDetached(applyScript, {}, workingDirectory)) {
              if (mUpdateDialog != nullptr) {
                mUpdateDialog->showError(
                    QStringLiteral("启动更新脚本失败：%1").arg(applyScript));
              }
              return;
            }
            if (mUpdateDialog != nullptr) {
              mUpdateDialog->accept();
            }
            close();
          });

  QTimer::singleShot(kStartupCheckDelayMs, this, [this]() { triggerUpdateCheck(false); });
}

void MainWindow::triggerUpdateCheck(bool userInitiated) {
  if (mUpdateService == nullptr || mUpdateService->busy()) {
    return;
  }
  mUpdateCheckIsUserInitiated = userInitiated;
  if (userInitiated && mUpdateButton != nullptr) {
    mUpdateButton->setText(QStringLiteral("检查中…"));
    mUpdateButton->setEnabled(false);
  }
  mUpdateService->checkForUpdates();
}

void MainWindow::openUpdateDialog(const UpdateCheckResult& result) {
  if (mUpdateButton != nullptr) {
    mUpdateButton->setEnabled(true);
    if (!result.hasUpdate) {
      mUpdateButton->setText(QStringLiteral("检查更新"));
    }
  }
  if (mUpdateDialog != nullptr) {
    mUpdateDialog->raise();
    return;
  }

  UpdatePresentation presentation;
  presentation.currentVersion = result.currentVersion;
  presentation.release = result.release;
  presentation.hasUpdate = result.hasUpdate;
  presentation.error = result.error;
  presentation.packaged = mUpdateService->layout().packaged;

  auto* dialog = new UpdateDialog(presentation, this);
  mUpdateDialog = dialog;
  mPendingRelease = std::make_shared<const ReleaseInfo>(result.release);

  connect(dialog, &UpdateDialog::installRequested, this, [this]() {
    if (mPendingRelease == nullptr) {
      mUpdateDialog->showError(QStringLiteral("没有可下载的版本信息"));
      return;
    }
    mUpdateService->downloadAndStage(*mPendingRelease);
  });
  connect(dialog, &QDialog::finished, this, [this]() { mUpdateDialog = nullptr; });

  dialog->exec();
  mUpdateDialog = nullptr;

  // 用户在对话框里点了「稍后」之外的操作（比如下载失败后关窗）也不留残影。
  if (mUpdateButton != nullptr && !mUpdateService->busy()) {
    mUpdateButton->setEnabled(true);
  }
}

}  // namespace sfc_slam::viewer
