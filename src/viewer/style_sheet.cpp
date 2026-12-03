#include "viewer/style_sheet.h"

#include "viewer/theme.h"

namespace sfc_slam::viewer {

namespace {

/// 把模板里的 `@token` 换成实际值。`token` 必须带前导 `@`。
void substitute(QString& text, const char* token, const QString& value) {
  text.replace(QString::fromLatin1(token), value);
}

void substitute(QString& text, const char* token, int value) {
  substitute(text, token, QString::number(value));
}

}  // namespace

QString applicationStyleSheet() {
  // 说明：QSS 只负责「能声明的部分」（背景、描边、圆角、字体、间距）。
  // 卡片阴影（设计稿 dy=4 / stdDeviation=8 / opacity 0.04）QSS 表达不了，
  // 由 `panel_widget.h` 用 QGraphicsDropShadowEffect 施加——注意不能套在
  // QOpenGLWidget 的父级上（交接 §8），3D 面板因此没有阴影。
  QString qss = QStringLiteral(R"(
QWidget {
  background: @canvas;
  color: @text;
  font-family: "@font";
  font-size: @body px;
}

QMainWindow, QDialog {
  background: @canvas;
}

/* ---------- 卡片 ---------- */

QFrame#Card {
  background: @panel;
  border: 1px solid @border;
  border-radius: @radius px;
}

QLabel#CardTitle {
  background: transparent;
  color: @text;
  font-size: @title px;
  font-weight: 600;
}

QLabel#CardHint {
  background: transparent;
  color: @muted;
  font-size: @caption px;
}

/* 监控面板里的「标签 + 数值」：标签在左、数值右对齐 */
QLabel#MetricLabel {
  background: transparent;
  color: @muted;
  font-size: @caption px;
}

QLabel#MetricValue {
  background: transparent;
  color: @text;
  font-size: @body px;
  font-weight: 600;
}

QLabel#MetricUnit {
  background: transparent;
  color: @muted;
  font-size: @caption px;
}

/* 大号数字（帧率） */
QLabel#MetricValueLarge {
  background: transparent;
  color: @text;
  font-size: @numeric px;
  font-weight: 600;
}

/* 监控面板里的「解释性」一行：耗时分布、后台 BA。数字小、颜色淡，不跟主指标抢眼。 */
QLabel#MetricHint {
  background: transparent;
  color: @muted;
  font-size: @caption px;
}

/* 后台正在算的时候换成强调色：这一行存在的意义就是让人注意到「位姿可能还会变」。 */
QLabel#MetricHint[busy="true"] {
  color: @onBrand;
  font-weight: 600;
}

/* ---------- 工具栏胶囊按钮 ---------- */

QPushButton[pill="true"] {
  background: @panel;
  color: @muted;
  border: 1px solid @border;
  border-radius: @pill px;
  padding: 6px 14px;
  font-size: @caption px;
}

QPushButton[pill="true"]:hover {
  background: @brandLighter;
  color: @onBrand;
}

QPushButton[pill="true"]:checked {
  background: @brandLight;
  color: @onBrand;
  border: 1px solid @brand;
  font-weight: 600;
}

/* ---------- 普通按钮（播放条） ---------- */

QPushButton[flat="viewer"] {
  background: transparent;
  border: none;
  border-radius: @buttonRadius px;
  padding: 6px 10px;
  color: @text;
}

QPushButton[flat="viewer"]:hover {
  background: @brandLighter;
}

QPushButton[flat="viewer"]:pressed {
  background: @brandLight;
}

QPushButton[flat="viewer"]:disabled {
  color: @groove;
}

/* ---------- 状态徽章 ---------- */

QLabel[badge="true"] {
  background: @badge;
  color: @onBrand;
  border-radius: @buttonRadius px;
  padding: 3px 10px;
  font-size: @caption px;
  font-weight: 600;
}

QLabel[badge="error"] {
  background: @danger;
  color: @panel;
  border-radius: @buttonRadius px;
  padding: 3px 10px;
  font-size: @caption px;
  font-weight: 600;
}

/* 「当前正在运行」徽章：描边而不是实心，免得和可用/不可用的实心徽章抢注意力。 */
QLabel[badge="current"] {
  background: transparent;
  color: @onBrand;
  border: 1px solid @brand;
  border-radius: @buttonRadius px;
  padding: 2px 8px;
  font-size: @caption px;
  font-weight: 600;
}

/* ---------- 进度条 / 滑杆 ---------- */

QSlider::groove:horizontal {
  background: @groove;
  height: 6px;
  border-radius: 3px;
}

QSlider::sub-page:horizontal {
  background: @brand;
  height: 6px;
  border-radius: 3px;
}

QSlider::handle:horizontal {
  background: @panel;
  border: 2px solid @brand;
  width: 12px;
  height: 12px;
  margin: -4px 0;
  border-radius: 8px;
}

QSlider::handle:horizontal:hover {
  border-color: @onBrand;
}

QSlider:disabled::sub-page:horizontal {
  background: @border;
}

/* ---------- 状态栏 ---------- */

QWidget#StatusBar {
  background: @toolbar;
  border-top: 1px solid @border;
}

QLabel#StatusText {
  background: transparent;
  color: @muted;
  font-size: @caption px;
}

/* ---------- 工具栏容器 ---------- */

QWidget#ToolBar {
  background: @toolbar;
  border-bottom: 1px solid @border;
}

/* ---------- 日志面板 ---------- */

QPlainTextEdit#LogView {
  background: @panel;
  border: 1px solid @border;
  border-radius: @radius px;
  color: @muted;
  font-family: "Consolas", "@font";
  font-size: @caption px;
}

/* ---------- 弹窗：选择数据集 / 参数调整 ---------- */

/* 列表行里的数据集名称：比正文略重，但不用标题级字号，否则一行挤不下路径。 */
QLabel#RowTitle {
  background: transparent;
  color: @text;
  font-size: @body px;
  font-weight: 600;
}

QListWidget#DatasetList {
  background: @panel;
  border: 1px solid @border;
  border-radius: @radius px;
  outline: none;
}

QListWidget#DatasetList::item {
  background: transparent;
  border-bottom: 1px solid @border;
}

QListWidget#DatasetList::item:selected {
  /* 选中底色交给行控件自己的 QSS 画，否则会和 [selected="true"] 叠成两层色。 */
  background: transparent;
}

/* 数据集行：选中态要一眼看出来——整行浅绿底 + 左侧 3px 色条。 */
QWidget#DatasetRow {
  background: transparent;
  border-left: 3px solid transparent;
}

QWidget#DatasetRow[selected="true"] {
  background: @brandLight;
  /* 4px 深绿竖条：只靠底色的话，浅绿在米色面板上不够「一眼看出」。 */
  border-left: 4px solid @onBrand;
}

QWidget#DatasetRow[selected="true"] QLabel#RowTitle {
  color: @onBrand;
}

QTabWidget#ParameterTabs::pane {
  background: @panel;
  border: 1px solid @border;
  border-radius: @radius px;
}

QTabWidget#ParameterTabs QTabBar::tab {
  background: @toolbar;
  color: @muted;
  border: 1px solid @border;
  border-bottom: none;
  border-top-left-radius: 8px;
  border-top-right-radius: 8px;
  padding: 6px 14px;
  margin-right: 4px;
  font-size: @caption px;
}

QTabWidget#ParameterTabs QTabBar::tab:selected {
  background: @panel;
  color: @text;
  font-weight: 600;
}

/* 只读参数值是「看起来像文字、实际可选中复制」的输入框。 */
QTabWidget#ParameterTabs QLineEdit {
  background: transparent;
  border: none;
  color: @text;
  font-size: @body px;
}

/* 弹窗底部按钮与工具栏胶囊同一形态，省得两套按钮样式各说各话。 */
QDialogButtonBox QPushButton {
  background: @panel;
  border: 1px solid @border;
  border-radius: @pill px;
  padding: 6px 16px;
  color: @text;
  font-size: @caption px;
}

QDialogButtonBox QPushButton:hover {
  background: @brandLighter;
}

QDialogButtonBox QPushButton:default {
  background: @brandLight;
  border-color: @brand;
  color: @onBrand;
  font-weight: 600;
}

QDialogButtonBox QPushButton:disabled {
  background: @toolbar;
  color: @muted;
  border-color: @border;
}

/* 状态栏里的「检查更新」：平时像文本，不要跟工具栏抢注意力。 */
QPushButton#StatusAction {
  background: transparent;
  border: none;
  color: @muted;
  font-size: @caption px;
  padding: 1px 4px;
}

QPushButton#StatusAction:hover {
  color: @onBrand;
  text-decoration: underline;
}

QPushButton#StatusAction:disabled {
  color: @border;
}

/* 更新对话框：米色底 + 等宽的变更说明，和主界面同一套卡片语言。 */
QDialog#UpdateDialog {
  background: @canvas;
}

QPlainTextEdit#UpdateNotes {
  background: @panel;
  border: 1px solid @border;
  border-radius: @radius px;
  padding: 10px;
  color: @text;
}

QProgressBar#UpdateProgress {
  background: @groove;
  border: none;
  border-radius: 3px;
  max-height: 8px;
  text-align: center;
  color: @muted;
  font-size: @caption px;
}

QProgressBar#UpdateProgress::chunk {
  background: @brand;
  border-radius: 3px;
}

QPushButton#PrimaryAction {
  background: @brandLight;
  border: 1px solid @brand;
  border-radius: @pill px;
  padding: 7px 20px;
  color: @onBrand;
  font-size: @body px;
  font-weight: 600;
}

QPushButton#PrimaryAction:hover {
  background: @brand;
}

QPushButton#PrimaryAction:disabled {
  background: @toolbar;
  border-color: @border;
  color: @muted;
  font-weight: 400;
})");

  substitute(qss, "@canvas", theme::canvas());
  substitute(qss, "@panel", theme::panel());
  substitute(qss, "@toolbar", theme::toolbar());
  substitute(qss, "@border", theme::border());
  substitute(qss, "@text", theme::textPrimary());
  substitute(qss, "@muted", theme::textMuted());
  // 顺序要紧：`@brand` 是 `@brandLight`/`@brandLighter` 的前缀，先替换它会把后两者
  // 变成 `#A8D8B9Light` 这种非法色值——QSS 解析器只会静默丢掉那一行声明，
  // 表现为「开着的开关没有绿底」，极难定位。所以长 token 先替换。
  substitute(qss, "@brandLighter", theme::brandLighter());
  substitute(qss, "@brandLight", theme::brandLight());
  substitute(qss, "@brand", theme::brand());
  substitute(qss, "@onBrand", theme::onBrand());
  substitute(qss, "@badge", theme::badge());
  substitute(qss, "@danger", theme::danger());
  substitute(qss, "@groove", theme::groove());
  substitute(qss, "@font", theme::fontFamily());

  substitute(qss, "@title", theme::titlePixelSize());
  substitute(qss, "@body", theme::bodyPixelSize());
  substitute(qss, "@caption", theme::captionPixelSize());
  substitute(qss, "@numeric", theme::numericPixelSize());
  substitute(qss, "@radius", theme::cardRadius());
  substitute(qss, "@buttonRadius", theme::buttonRadius());
  substitute(qss, "@pill", theme::pillRadius());
  substitute(qss, "@padding", theme::cardPadding());

  return qss;
}

}  // namespace sfc_slam::viewer
