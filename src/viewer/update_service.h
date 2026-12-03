#pragma once
/**
 * @file update_service.h
 * @brief 检查更新、下载、解压、写脚本——除界面外的全套动作。
 *
 * 线程模型：所有网络与解压在 Qt 事件循环里异步进行，回调都通过信号回到 UI 线程，
 * 窗口不必自己开线程。解压交给系统 `tar.exe`（Windows 10 1803+ 自带 bsdtar，能读
 * zip），不为一个更新功能引入 zip 库。
 */
#include <QByteArray>
#include <QObject>
#include <QString>
#include <QUrl>

#include "viewer/update_feed.h"
#include "viewer/update_installer.h"

class QNetworkAccessManager;
class QNetworkReply;

namespace sfc_slam::viewer {

/// 一次检查的结果。失败也走这个结构，界面上只需看 `ok/error`。
struct UpdateCheckResult {
  bool ok = false;
  QString error;               ///< 失败原因（给用户看的一句话）
  QString currentVersion;
  ReleaseInfo release;
  bool hasUpdate = false;      ///< 远端版本比本地新
};

class UpdateService : public QObject {
  Q_OBJECT

 public:
  /// @param feedUrl        发布信息接口，默认 GitHub 的 `releases/latest`
  /// @param currentVersion 本地版本，例如 `viewer::version::kVersion`
  UpdateService(QUrl feedUrl, QString currentVersion, QObject* parent = nullptr);

  /// 拉一次发布信息并比较版本。同一时刻只允许一次，重复调用会被忽略。
  void checkForUpdates();

  /// 当前是否正在检查/下载。
  bool busy() const { return mBusy; }

  /// 设置下载与解压的目标布局（默认按当前 exe 推断）。
  void setLayout(const InstallLayout& layout) { mLayout = layout; }
  const InstallLayout& layout() const { return mLayout; }

  /**
   * @brief 下载新版 zip 并铺到 staging，成功后写出批处理脚本。
   *
   * @param release 上一次检查拿到的发布信息（必须带 asset）
   */
  void downloadAndStage(const ReleaseInfo& release);

 signals:
  void checkFinished(const UpdateCheckResult& result);
  void downloadProgress(qint64 received, qint64 total);
  /// @param applyScript 可以直接 `QProcess::startDetached` 的批处理路径；失败时为空
  /// @param error       失败原因
  void staged(const QString& applyScript, const QString& error);

 private:
  void finishCheck(const UpdateCheckResult& result);
  void stageExtract();
  bool writeApplyScript(QString* error);
  void failStage(const QString& error);

  QUrl mFeedUrl;
  QString mCurrentVersion;
  InstallLayout mLayout;
  QNetworkAccessManager* mNetwork = nullptr;
  QNetworkReply* mCheckReply = nullptr;
  QNetworkReply* mDownloadReply = nullptr;
  bool mBusy = false;
  QString mZipPath;
  QString mStagingDir;
  qint64 mExpectedSize = 0;
};

/// 默认更新源。仓库公开，未认证调用限 60 次/小时，单次启动检查一次完全够用。
QUrl defaultFeedUrl();

}  // namespace sfc_slam::viewer
