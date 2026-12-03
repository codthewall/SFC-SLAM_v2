/**
 * @file shot_update_dialog.cpp
 * @brief 把更新对话框渲染成图，供文档与人工核对版式（不是 ctest 的一部分）。
 *
 * 用法（在 build\msvc-release 下）：
 *   shot_update_dialog.exe <输出png> [up-to-date|error]
 *
 * 为什么单独做成小程序而不是塞进 gtest：截图要摆三种状态，每种都建一个
 * QApplication 级对话框，写在测试里会干扰其它用例的窗口状态。
 */
#include <QApplication>
#include <QDir>
#include <QFileInfo>

#include "viewer/style_sheet.h"
#include "viewer/theme.h"
#include "viewer/update_dialog.h"
#include "viewer/update_feed.h"

namespace {

const char* kReleaseJson = R"({
  "tag_name": "v0.2.0",
  "name": "0.2.0",
  "body": "### 这一版有什么\n- 启动时自动检查更新，发现新版本会在状态栏提示\n- 一键更新：下载、校验、替换、自动重启\n- 3D 面板改为稠密重建快照，帧率从 13 提到 20 以上\n- 修了数据集对话框长路径把徽章挤掉的问题\n",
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

int main(int argc, char* argv[]) {
  QApplication application(argc, argv);
  application.setStyleSheet(sfc_slam::viewer::applicationStyleSheet());

  const QString outputPath = argc > 1 ? QString::fromLocal8Bit(argv[1])
                                      : QStringLiteral("update_dialog.png");
  const QString mode = argc > 2 ? QString::fromLocal8Bit(argv[2]) : QStringLiteral("update");

  sfc_slam::viewer::UpdatePresentation presentation;
  presentation.currentVersion = QStringLiteral("0.1.0");
  presentation.packaged = true;
  presentation.hasUpdate = true;
  presentation.release =
      sfc_slam::viewer::parseReleaseJson(QByteArray(kReleaseJson));
  if (mode == QStringLiteral("up-to-date")) {
    presentation.hasUpdate = false;
    presentation.currentVersion = presentation.release.version;
  } else if (mode == QStringLiteral("error")) {
    presentation.error = QStringLiteral("网络不通：Host api.github.com not found");
  }

  sfc_slam::viewer::UpdateDialog dialog(presentation);
  dialog.show();
  application.processEvents();
  QDir().mkpath(QFileInfo(outputPath).absolutePath());
  const bool saved = dialog.grab().save(outputPath);
  return saved ? 0 : 1;
}
