#pragma once

/**
 * @file style_sheet.h
 * @brief 全局 QSS 的唯一入口。
 *
 * 为什么不是一堆零散的 `setStyleSheet`：设计稿的观感靠三样东西撑住——底色层次
 * （底/面板/工具栏三级）、统一的描边与圆角、以及「开/关」两种胶囊按钮。这三样
 * 是**全局语言**，散落到各个控件的 `setStyleSheet` 里就一定会出现「这个按钮边框
 * 2px、那个 1px」。
 *
 * 模板里用 `@token` 占位再由 `theme.h` 的值替换，而不是 `QString::arg`：
 * QSS 里本来就有 `%` 风格的东西（虽然不多），`arg` 链一旦顺序错位就是静默替换；
 * `@token` 具名且可重复替换，改一个名字不会有连锁风险。
 */

#include <QString>

namespace sfc_slam::viewer {

/**
 * @brief 构建应用级 QSS。
 *
 * 只依赖 `theme.h`，无状态、可在 `QApplication` 构造后任意时刻调用。
 */
[[nodiscard]] QString applicationStyleSheet();

}  // namespace sfc_slam::viewer
