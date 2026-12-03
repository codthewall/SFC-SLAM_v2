/**
 * @file viewer_main.cpp
 * @brief 查看器入口：套样式、开主窗口。
 *
 * 这里刻意不做任何业务初始化：System 的构造、数据集打开、线程启动都在后续
 * 任务里由 `SlamWorker` 负责（交接 §7）。入口越薄，越不容易出现「启动顺序
 * 变了导致首帧丢失」这类问题。
 */

#include <QApplication>
#include <QFont>
#include <QIcon>

#include "viewer/main_window.h"
#include "viewer/style_sheet.h"
#include "viewer/theme.h"

// `main` 在全局命名空间，这里用别名而不是 `using namespace`：入口文件只用到
// 三个名字，别名能一眼看出它们来自 viewer 层。
namespace viewer = sfc_slam::viewer;
namespace theme = sfc_slam::viewer::theme;

int main(int argc, char* argv[]) {
  QApplication app(argc, argv);

  QApplication::setApplicationName(QStringLiteral("sfc_viewer"));
  QApplication::setApplicationDisplayName(QStringLiteral("SFC-SLAM 可视化调试器"));
  QApplication::setOrganizationName(QStringLiteral("SFC-SLAM"));

  // 字体族在 QSS 里已声明，这里再设一次是为了让自绘控件（画布上的叠层文字）
  // 有正确的默认字体，不必在每个 paintEvent 里重设。
  QFont defaultFont(theme::fontFamily());
  defaultFont.setPixelSize(theme::bodyPixelSize());
  QApplication::setFont(defaultFont);

  app.setStyleSheet(viewer::applicationStyleSheet());

  viewer::MainWindow window;
  window.show();

  // 可选的位置参数：把数据集目录直接传进来，省掉每次点「打开数据集」。
  // 命令行参数在 show() 之后送：worker 线程已经起好，数据集会在首帧事件循环里打开。
  const QStringList arguments = QCoreApplication::arguments();
  if (arguments.size() > 1) {
    window.openDataset(arguments.at(1));
  }

  return app.exec();
}
