#include "viewer/update_service.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QFileInfo>
#include <QProcess>
#include <QStandardPaths>
#include <QTimer>

namespace sfc_slam::viewer {
namespace {

/// 请求超时：检查更新最多等 8 秒，下载给 5 分钟。启动路径不能因为网络卡住而变慢。
constexpr int kCheckTimeoutMs = 8000;
constexpr int kDownloadTimeoutMs = 300000;

QNetworkRequest makeRequest(const QUrl& url) {
  QNetworkRequest request(url);
  // GitHub 对没有 User-Agent 的请求直接 403；Accept 指定版本号便于将来换 API。
  request.setHeader(QNetworkRequest::UserAgentHeader,
                    QStringLiteral("SFC-SLAM-viewer-updater"));
  request.setRawHeader("Accept", "application/vnd.github+json");
  request.setAttribute(QNetworkRequest::RedirectPolicyAttribute,
                       QNetworkRequest::NoLessSafeRedirectPolicy);
  return request;
}

/// 把网络错误翻译成一句人话：用户看到「网络不通」比看到 `HostNotFoundError` 有用。
QString describeNetworkError(QNetworkReply* reply) {
  const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
  if (status == 404) {
    return QStringLiteral("更新源里还没有发布版本");
  }
  if (status == 403) {
    return QStringLiteral("被更新源限流了，稍后再试");
  }
  if (status > 0) {
    return QStringLiteral("更新源返回 HTTP %1").arg(status);
  }
  return QStringLiteral("网络不通：%1").arg(reply->errorString());
}

}  // namespace

QUrl defaultFeedUrl() {
  return QUrl(QStringLiteral(
      "https://api.github.com/repos/codthewall/SFC-SLAM_v2/releases/latest"));
}

UpdateService::UpdateService(QUrl feedUrl, QString currentVersion, QObject* parent)
    : QObject(parent),
      mFeedUrl(std::move(feedUrl)),
      mCurrentVersion(std::move(currentVersion)),
      mLayout(resolveInstallLayout(QCoreApplication::applicationFilePath())),
      mNetwork(new QNetworkAccessManager(this)) {}

void UpdateService::checkForUpdates() {
  if (mBusy) {
    return;
  }
  mBusy = true;
  mCheckReply = mNetwork->get(makeRequest(mFeedUrl));
  auto* timer = new QTimer(mCheckReply);
  timer->setSingleShot(true);
  connect(timer, &QTimer::timeout, mCheckReply, [this]() {
    if (mCheckReply != nullptr && mCheckReply->isRunning()) {
      mCheckReply->abort();
    }
  });
  timer->start(kCheckTimeoutMs);
  connect(mCheckReply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = mCheckReply;
    mCheckReply = nullptr;
    if (reply == nullptr) {
      return;
    }
    reply->deleteLater();

    UpdateCheckResult result;
    result.currentVersion = mCurrentVersion;
    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    if (reply->error() != QNetworkReply::NoError || status != 200) {
      result.error = describeNetworkError(reply);
      finishCheck(result);
      return;
    }
    result.release = parseReleaseJson(reply->readAll());
    if (!result.release.valid) {
      result.error = QStringLiteral("更新源返回的发布信息看不懂");
      finishCheck(result);
      return;
    }
    result.ok = true;
    result.hasUpdate = compareVersions(result.release.version, mCurrentVersion) > 0;
    finishCheck(result);
  });
}

void UpdateService::finishCheck(const UpdateCheckResult& result) {
  mBusy = false;
  emit checkFinished(result);
}

void UpdateService::downloadAndStage(const ReleaseInfo& release) {
  if (mBusy) {
    return;
  }
  if (!release.asset.valid()) {
    failStage(QStringLiteral("这个发布没有提供 zip 包，只能去发布页手动下载"));
    return;
  }
  if (!mLayout.packaged) {
    failStage(QStringLiteral("当前是源码树里的构建目录，请用 git pull 更新"));
    return;
  }

  mBusy = true;
  mExpectedSize = release.asset.sizeBytes;
  mZipPath = QDir(mLayout.stagingDir).filePath(QStringLiteral("update.zip"));
  QDir().mkpath(mLayout.stagingDir);

  mDownloadReply = mNetwork->get(makeRequest(QUrl(release.asset.downloadUrl)));
  auto* timer = new QTimer(mDownloadReply);
  timer->setSingleShot(true);
  connect(timer, &QTimer::timeout, mDownloadReply, [this]() {
    if (mDownloadReply != nullptr && mDownloadReply->isRunning()) {
      mDownloadReply->abort();
    }
  });
  timer->start(kDownloadTimeoutMs);

  connect(mDownloadReply, &QNetworkReply::downloadProgress, this,
          [this](qint64 received, qint64 total) { emit downloadProgress(received, total); });
  connect(mDownloadReply, &QNetworkReply::finished, this, [this]() {
    QNetworkReply* reply = mDownloadReply;
    mDownloadReply = nullptr;
    if (reply == nullptr) {
      return;
    }
    reply->deleteLater();
    if (reply->error() != QNetworkReply::NoError) {
      failStage(describeNetworkError(reply));
      return;
    }
    const QByteArray payload = reply->readAll();
    // 大小对不上说明下到一半断了；宁可让用户重试，也别拿坏包覆盖程序目录。
    if (mExpectedSize > 0 && payload.size() != mExpectedSize) {
      failStage(QStringLiteral("下载不完整：期望 %1 字节，实际 %2 字节")
                    .arg(mExpectedSize)
                    .arg(payload.size()));
      return;
    }
    QFile file(mZipPath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
      failStage(QStringLiteral("写临时文件失败：%1").arg(mZipPath));
      return;
    }
    file.write(payload);
    file.close();
    stageExtract();
  });
}

void UpdateService::stageExtract() {
  // 用系统的 bsdtar 解压：Windows 10 1803 起自带，不引入第三方 zip 库。
  auto* process = new QProcess(this);
  connect(process, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished), this,
          [this, process](int exitCode, QProcess::ExitStatus status) {
            process->deleteLater();
            if (status != QProcess::NormalExit || exitCode != 0) {
              failStage(QStringLiteral("解压失败（tar 退出码 %1）").arg(exitCode));
              return;
            }
            QFile::remove(mZipPath);
            QString error;
            if (!writeApplyScript(&error)) {
              failStage(error);
              return;
            }
            mBusy = false;
            emit staged(mLayout.applyScript, QString());
          });
  process->setProgram(QStringLiteral("tar"));
  process->setArguments({QStringLiteral("-xf"), mZipPath, QStringLiteral("-C"), mLayout.stagingDir});
  process->start();
  if (!process->waitForStarted(5000)) {
    failStage(QStringLiteral("调不起 tar（解压需要 Windows 10 1803 以上）"));
  }
}

bool UpdateService::writeApplyScript(QString* error) {
  QDir().mkpath(QFileInfo(mLayout.applyScript).absolutePath());
  QFile file(mLayout.applyScript);
  if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
    *error = QStringLiteral("写更新脚本失败：%1").arg(mLayout.applyScript);
    return false;
  }
  const QString script =
      buildApplyScript(mLayout, static_cast<qint64>(QCoreApplication::applicationPid()));
  file.write(script.toUtf8());
  file.close();
  return true;
}

void UpdateService::failStage(const QString& error) {
  mBusy = false;
  emit staged(QString(), error);
}

}  // namespace sfc_slam::viewer
