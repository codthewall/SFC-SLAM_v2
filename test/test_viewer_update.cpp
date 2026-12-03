/**
 * @file test_viewer_update.cpp
 * @brief 更新链路的纯逻辑测试：版本比较、发布信息解析、脚本生成、安装布局判定。
 *
 * 这些用例不联网：网络那段（`UpdateService`）只做协议搬运，真正容易错的是
 * 「0.10.0 和 0.9.0 谁新」「草稿要不要参与」「脚本里路径带没带引号」这类判断。
 */
#include <gtest/gtest.h>

#include <QDir>
#include <QFile>
#include <QTemporaryDir>

#include "viewer/update_feed.h"
#include "viewer/update_dialog.h"
#include "viewer/update_installer.h"
#include "viewer/viewer_version.h"

namespace sfc_slam::viewer {
namespace {

const char* kReleaseJson = R"({
  "tag_name": "v0.2.0",
  "name": "0.2.0",
  "body": "### 更新\n- 启动自动检查更新\n- 修了 3D 面板掉帧\n",
  "html_url": "https://github.com/codthewall/SFC-SLAM_v2/releases/tag/v0.2.0",
  "published_at": "2026-12-03T10:00:00Z",
  "draft": false,
  "prerelease": false,
  "assets": [
    {"name": "sfc_viewer-0.2.0-win64.zip",
     "browser_download_url": "https://example.invalid/sfc_viewer-0.2.0-win64.zip",
     "size": 29184000}
  ]
})";

}  // namespace

TEST(UpdateVersions, CompareIgnoresPrefixAndTrailingZeros) {
  EXPECT_EQ(compareVersions("0.2.0", "0.1.0"), 1);
  EXPECT_EQ(compareVersions("v0.2.0", "0.1.9"), 1);
  EXPECT_EQ(compareVersions("0.1.0", "0.1"), 0);
  EXPECT_EQ(compareVersions("0.1.0", "0.1.0.0"), 0);
  EXPECT_EQ(compareVersions("0.1.0", "0.2.0"), -1);
}

TEST(UpdateVersions, CompareTreatsTenAsNewerThanNine) {
  // 字符串比较会把 0.10.0 判成比 0.9.0 旧，这正是要按数字段比较的原因。
  EXPECT_EQ(compareVersions("0.10.0", "0.9.0"), 1);
  EXPECT_EQ(compareVersions("1.0.0", "0.99.99"), 1);
}

TEST(UpdateVersions, NormalizeStripsLeadingV) {
  EXPECT_EQ(normalizeVersion("v0.3.1"), QString("0.3.1"));
  EXPECT_EQ(normalizeVersion(" V1.2 "), QString("1.2"));
}

TEST(UpdateFeed, ParsesTagNotesAndZipAsset) {
  const ReleaseInfo info = parseReleaseJson(QByteArray(kReleaseJson));
  ASSERT_TRUE(info.valid);
  EXPECT_EQ(info.version, QString("0.2.0"));
  ASSERT_TRUE(info.asset.valid());
  EXPECT_EQ(info.asset.sizeBytes, 29184000);
  EXPECT_TRUE(info.asset.name.contains(QStringLiteral("viewer")));
  EXPECT_EQ(info.htmlUrl, QString("https://github.com/codthewall/SFC-SLAM_v2/releases/tag/v0.2.0"));
  EXPECT_TRUE(info.publishedAt.isValid());
}

TEST(UpdateFeed, RejectsDraftAndPrerelease) {
  QByteArray draft(kReleaseJson);
  draft.replace("\"draft\": false", "\"draft\": true");
  EXPECT_FALSE(parseReleaseJson(draft).valid);

  QByteArray prerelease(kReleaseJson);
  prerelease.replace("\"prerelease\": false", "\"prerelease\": true");
  EXPECT_FALSE(parseReleaseJson(prerelease).valid);
}

TEST(UpdateFeed, ReleaseWithoutZipIsStillValidButHasNoAsset) {
  QByteArray json(kReleaseJson);
  json.replace("\"name\": \"sfc_viewer-0.2.0-win64.zip\"", "\"name\": \"notes.txt\"");
  const ReleaseInfo info = parseReleaseJson(json);
  ASSERT_TRUE(info.valid);
  EXPECT_FALSE(info.asset.valid());
}

TEST(UpdateFeed, MalformedJsonYieldsInvalidWithoutThrowing) {
  EXPECT_FALSE(parseReleaseJson(QByteArray("not json")).valid);
  EXPECT_FALSE(parseReleaseJson(QByteArray("{}")).valid);
}

TEST(UpdateFeed, PlainTextNotesDropsMarkdownMarkers) {
  const QString notes = plainTextNotes(QString::fromUtf8(
      "### 更新\n- 启动自动检查更新\n- 修了 `3D` 面板掉帧\n\n"));
  EXPECT_FALSE(notes.contains(QLatin1Char('#')));
  EXPECT_FALSE(notes.contains(QStringLiteral("- ")));
  EXPECT_TRUE(notes.contains(QStringLiteral("· 启动自动检查更新")));
  EXPECT_TRUE(notes.contains(QStringLiteral("3D")));
}

TEST(UpdateInstaller, LayoutPointsAtUpdateFolderNextToTheExe) {
  QTemporaryDir directory;
  ASSERT_TRUE(directory.isValid());
  const QString exePath = QDir(directory.path()).filePath(QStringLiteral("sfc_viewer.exe"));

  const InstallLayout layout = resolveInstallLayout(exePath);
  EXPECT_EQ(QDir::toNativeSeparators(QDir::cleanPath(directory.path())), layout.installDir);
  EXPECT_TRUE(layout.stagingDir.endsWith(QStringLiteral("staging")));
  EXPECT_TRUE(layout.applyScript.endsWith(QStringLiteral("apply_update.bat")));
  // 没有「运行说明.txt」= 源码树里的构建目录，不允许一键更新。
  EXPECT_FALSE(layout.packaged);
}

TEST(UpdateInstaller, PackagedLayoutIsDetectedByReadmeMarker) {
  QTemporaryDir directory;
  ASSERT_TRUE(directory.isValid());
  QFile marker(QDir(directory.path()).filePath(QString::fromUtf8("运行说明.txt")));
  ASSERT_TRUE(marker.open(QIODevice::WriteOnly));
  marker.close();

  const InstallLayout layout =
      resolveInstallLayout(QDir(directory.path()).filePath(QStringLiteral("sfc_viewer.exe")));
  EXPECT_TRUE(layout.packaged);
}

TEST(UpdateInstaller, ApplyScriptWaitsForThePidThenOverwritesAndRestarts) {
  InstallLayout layout;
  layout.installDir = QStringLiteral("C:/install/viewer");
  layout.stagingDir = QStringLiteral("C:/install/viewer/.update/staging");
  layout.executable = QStringLiteral("C:/install/viewer/sfc_viewer.exe");

  const QString script = buildApplyScript(layout, 4242);

  EXPECT_TRUE(script.contains(QStringLiteral("set \"PID=4242\"")));
  EXPECT_TRUE(script.contains(QStringLiteral("tasklist /FI \"PID eq %PID%\"")));
  EXPECT_TRUE(script.contains(QStringLiteral("robocopy \"%SOURCE%\" \"%TARGET%\" /E")));
  EXPECT_TRUE(script.contains(QStringLiteral("start \"\" \"%EXE%\" --updated")));
  EXPECT_TRUE(script.contains(QStringLiteral("del \"%~f0\"")));
  EXPECT_TRUE(script.contains(QDir::toNativeSeparators(layout.installDir)));
  EXPECT_TRUE(script.contains(QDir::toNativeSeparators(layout.stagingDir)));
  // cmd 只吃 CRLF：每一个换行前都必须有 \r，否则批处理最后一行偶尔不执行。
  int loneFeedCount = 0;
  for (int index = 0; index < script.size(); ++index) {
    if (script.at(index) == QLatin1Char('\n') &&
        (index == 0 || script.at(index - 1) != QLatin1Char('\r'))) {
      ++loneFeedCount;
    }
  }
  EXPECT_EQ(loneFeedCount, 0);
  EXPECT_TRUE(script.startsWith(QStringLiteral("@echo off")));
}

TEST(UpdateInstaller, CrlfConversionIsIdempotent) {
  const QString once = toCrlf(QStringLiteral("a\nb"));
  EXPECT_EQ(once, QStringLiteral("a\r\nb"));
  EXPECT_EQ(toCrlf(once), once);
}

TEST(UpdateVersionHeader, CompiledVersionIsSemantic) {
  // 版本号来自 CMakeLists 的 SFC_VIEWER_VERSION；这里只要求它非空且能被比较。
  const QString version = QString::fromUtf8(version::kVersion);
  EXPECT_FALSE(version.isEmpty());
  EXPECT_EQ(compareVersions(version, version), 0);
  EXPECT_FALSE(QString::fromUtf8(version::kCommit).isEmpty());
}

TEST(UpdateDialogView, ShowsVersionArrowAndNotes) {
  UpdatePresentation presentation;
  presentation.currentVersion = QStringLiteral("0.1.0");
  presentation.release = parseReleaseJson(QByteArray(kReleaseJson));
  presentation.hasUpdate = true;
  presentation.packaged = true;

  UpdateDialog dialog(presentation);
  EXPECT_TRUE(dialog.versionSummaryText().contains(QStringLiteral("0.1.0")));
  EXPECT_TRUE(dialog.versionSummaryText().contains(QStringLiteral("0.2.0")));
  EXPECT_TRUE(dialog.notesText().contains(QStringLiteral("启动自动检查更新")));
  EXPECT_TRUE(dialog.installButtonEnabled());
}

TEST(UpdateDialogView, InstallIsBlockedInADeveloperBuild) {
  UpdatePresentation presentation;
  presentation.currentVersion = QStringLiteral("0.1.0");
  presentation.release = parseReleaseJson(QByteArray(kReleaseJson));
  presentation.hasUpdate = true;
  presentation.packaged = false;  // 源码树里的 build 目录：该用 git pull

  UpdateDialog dialog(presentation);
  EXPECT_FALSE(dialog.installButtonEnabled());
}

TEST(UpdateDialogView, UpToDateHidesTheInstallAction) {
  UpdatePresentation presentation;
  presentation.currentVersion = QStringLiteral("0.2.0");
  presentation.release = parseReleaseJson(QByteArray(kReleaseJson));
  presentation.hasUpdate = false;
  presentation.packaged = true;

  UpdateDialog dialog(presentation);
  EXPECT_TRUE(dialog.versionSummaryText().contains(QStringLiteral("已是最新")));
  EXPECT_FALSE(dialog.installButtonEnabled());
}

TEST(UpdateDialogView, CheckFailureIsShownInTheVersionLine) {
  UpdatePresentation presentation;
  presentation.currentVersion = QStringLiteral("0.1.0");
  presentation.error = QStringLiteral("网络不通：Host not found");
  presentation.packaged = true;

  UpdateDialog dialog(presentation);
  EXPECT_TRUE(dialog.versionSummaryText().contains(QStringLiteral("检查失败")));
  EXPECT_TRUE(dialog.notesText().contains(QStringLiteral("网络不通")));
  EXPECT_FALSE(dialog.installButtonEnabled());
}

}  // namespace sfc_slam::viewer
