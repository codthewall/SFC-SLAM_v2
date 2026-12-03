/**
 * @file test_viewer_main.cpp
 * @brief 测试进程自己的 `main`：先建 `QApplication`，再跑 gtest。
 *
 * 对话框与画布都是 QWidget，没有 QApplication 时构造即中止，所以这里不能再用
 * `GTest::gtest_main`。窗口全程不 show()，也就不需要把任何东西画到屏幕上。
 */
#include <QApplication>

#include <gtest/gtest.h>

#include "viewer/style_sheet.h"

int main(int argc, char** argv) {
  QApplication application(argc, argv);
  // 与 viewer_main.cpp 一样铺上全局样式：否则 `QWidget::grab()` 拿到的截图是
  // Qt 默认外观，看不出配色和圆角对不对（测试断言不依赖样式，这里只是为了让
  // 导出的截图能当验收依据）。
  application.setStyleSheet(sfc_slam::viewer::applicationStyleSheet());
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
