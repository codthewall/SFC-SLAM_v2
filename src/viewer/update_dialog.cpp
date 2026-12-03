#include "viewer/update_dialog.h"

#include <QDesktopServices>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QUrl>
#include <QVBoxLayout>

#include "viewer/theme.h"
#include "viewer/update_feed.h"
#include "viewer/viewer_version.h"

namespace sfc_slam::viewer {
namespace {

constexpr int kDialogWidth = 720;
constexpr int kDialogHeight = 520;
/// 变更说明至少给 12 行，否则发布说明稍长就要滚，看起来像漏了内容。
constexpr int kNotesMinimumHeight = 170;

QString versionLine(const UpdatePresentation& presentation) {
  if (!presentation.error.isEmpty()) {
    return QStringLiteral("当前 %1 · 检查失败").arg(presentation.currentVersion);
  }
  if (!presentation.release.valid) {
    return QStringLiteral("当前 %1 · 没有可用的发布信息").arg(presentation.currentVersion);
  }
  if (!presentation.hasUpdate) {
    return QStringLiteral("当前 %1 · 已是最新").arg(presentation.currentVersion);
  }
  return QStringLiteral("当前 %1 → 最新 %2")
      .arg(presentation.currentVersion, presentation.release.version);
}

}  // namespace

UpdateDialog::UpdateDialog(const UpdatePresentation& presentation, QWidget* parent)
    : QDialog(parent), mPresentation(presentation) {
  setWindowTitle(QStringLiteral("检查更新"));
  setObjectName(QStringLiteral("UpdateDialog"));
  setMinimumSize(kDialogWidth, kDialogHeight);
  resize(kDialogWidth, kDialogHeight);

  auto* root = new QVBoxLayout(this);
  root->setContentsMargins(24, 20, 24, 16);
  root->setSpacing(10);

  buildHeader();
  buildBody();
  buildFooter();

  root->addWidget(mVersionLabel);
  root->addWidget(mStatusLabel);
  root->addWidget(mNotes, 1);
  if (mProgress != nullptr) {
    root->addWidget(mProgress);
  }
  root->addLayout(mFooter);

  setBusy(false);
}

void UpdateDialog::buildHeader() {
  mVersionLabel = new QLabel(versionLine(mPresentation), this);
  mVersionLabel->setObjectName(QStringLiteral("CardTitle"));

  mStatusLabel = new QLabel(this);
  mStatusLabel->setObjectName(QStringLiteral("StatusText"));
  mStatusLabel->setWordWrap(true);
  mStatusLabel->setText(QStringLiteral("构建 %1 · 提交 %2")
                            .arg(QString::fromUtf8(version::kBuildTime),
                                 QString::fromUtf8(version::kCommit)));
}

void UpdateDialog::buildBody() {
  mNotes = new QPlainTextEdit(this);
  mNotes->setReadOnly(true);
  mNotes->setObjectName(QStringLiteral("UpdateNotes"));
  mNotes->setMinimumHeight(kNotesMinimumHeight);
  QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  mono.setPixelSize(theme::bodyPixelSize());
  mNotes->setFont(mono);

  if (!mPresentation.release.valid) {
    mNotes->setPlainText(mPresentation.error.isEmpty()
                             ? QStringLiteral("没有可显示的发布信息。")
                             : mPresentation.error);
    return;
  }

  const QString notes = plainTextNotes(mPresentation.release.notes);
  mNotes->setPlainText(notes.isEmpty() ? QStringLiteral("（这个发布没有写变更说明）") : notes);

  mProgress = new QProgressBar(this);
  mProgress->setObjectName(QStringLiteral("UpdateProgress"));
  mProgress->setRange(0, 100);
  mProgress->setValue(0);
  mProgress->setTextVisible(true);
  mProgress->hide();
}

void UpdateDialog::buildFooter() {
  mFooter = new QHBoxLayout();
  mFooter->setSpacing(8);

  mReleasePageButton = new QPushButton(QStringLiteral("打开发布页"), this);
  connect(mReleasePageButton, &QPushButton::clicked, this, [this]() {
    emit openReleasePageRequested();
    if (!mPresentation.release.htmlUrl.isEmpty()) {
      QDesktopServices::openUrl(QUrl(mPresentation.release.htmlUrl));
    }
  });

  mFooter->addWidget(mReleasePageButton);
  mFooter->addStretch(1);

  mLaterButton = new QPushButton(QStringLiteral("稍后"), this);
  connect(mLaterButton, &QPushButton::clicked, this, &QDialog::reject);
  mFooter->addWidget(mLaterButton);

  mInstallButton = new QPushButton(QStringLiteral("立即更新"), this);
  mInstallButton->setObjectName(QStringLiteral("PrimaryAction"));
  mInstallButton->setDefault(true);
  connect(mInstallButton, &QPushButton::clicked, this, [this]() {
    setBusy(true);
    emit installRequested();
  });
  mFooter->addWidget(mInstallButton);
}

void UpdateDialog::setBusy(bool busy) {
  // 只有「有更新 + 有 zip + 是分发包 + 检查没出错」四件事同时成立才允许一键更新。
  const bool canInstall = mPresentation.hasUpdate && mPresentation.release.asset.valid() &&
                          mPresentation.packaged && mPresentation.error.isEmpty();
  mInstallButton->setEnabled(canInstall && !busy);
  mInstallButton->setText(busy ? QStringLiteral("正在准备…") : QStringLiteral("立即更新"));
  mReleasePageButton->setEnabled(!busy && !mPresentation.release.htmlUrl.isEmpty());
  mLaterButton->setText(busy ? QStringLiteral("取消") : QStringLiteral("稍后"));
  if (mProgress != nullptr) {
    mProgress->setVisible(busy);
  }
}

void UpdateDialog::setProgress(qint64 received, qint64 total) {
  if (mProgress == nullptr) {
    return;
  }
  mProgress->setVisible(true);
  if (total <= 0) {
    mProgress->setRange(0, 0);  // 未知总长时用忙碌指示，不要让进度条假装 0%
    return;
  }
  mProgress->setRange(0, 100);
  mProgress->setValue(static_cast<int>(received * 100 / total));
}

void UpdateDialog::showError(const QString& message) {
  setBusy(false);
  mStatusLabel->setText(QStringLiteral("更新失败：%1").arg(message));
}

void UpdateDialog::showReadyToRestart() {
  setBusy(false);
  mInstallButton->setEnabled(false);
  mStatusLabel->setText(QStringLiteral("新版本已下载完成，程序会关闭并自动重启以完成替换。"));
}

QString UpdateDialog::versionSummaryText() const { return mVersionLabel->text(); }

QString UpdateDialog::notesText() const { return mNotes->toPlainText(); }

bool UpdateDialog::installButtonEnabled() const { return mInstallButton->isEnabled(); }

bool UpdateDialog::releasePageButtonEnabled() const { return mReleasePageButton->isEnabled(); }

}  // namespace sfc_slam::viewer
