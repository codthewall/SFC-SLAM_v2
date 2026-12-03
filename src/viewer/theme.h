#pragma once

/**
 * @file theme.h
 * @brief 视觉常量的**唯一**来源：颜色、字号、圆角、间距。
 *
 * R-017：`src/viewer/` 下任何其它文件都不许出现十六进制色值、像素字号、圆角数字。
 * 理由不是洁癖——设计稿（`UI示意图.svg`）是按 F3 逐项贴合的，散落的字面量会让
 * 「把主色从 #A8D8B9 调成 #A5D5B6」这种改动变成全目录搜索，且必然漏掉几处，
 * 于是同一块面板出现两种绿。
 *
 * 取值全部来自设计稿的样式定义（交接 §3）：UI 底色 #F5F1E8、面板 #FCFAF4、
 * 工具栏 #FAF6ED、描边 #E6E0D2。
 *
 * 为什么是函数而不是 `const char*` 常量：QSS 拼接要 `QString`，`QColor` 构造也要
 * `QString`；用函数局部静态量既避免每个调用点各写一次 `QString::fromLatin1`，
 * 也避免全局 `QString` 的静态初始化顺序问题（它们第一次被用到时才构造）。
 */

#include <QColor>
#include <QString>

namespace sfc_slam::viewer::theme {

// ---------- 颜色 ----------

/// 窗口底色（画布最外层）。
inline const QString& canvas() {
  static const QString value = QStringLiteral("#F5F1E8");
  return value;
}

/// 卡片/面板底色。
inline const QString& panel() {
  static const QString value = QStringLiteral("#FCFAF4");
  return value;
}

/// 工具栏底色。
inline const QString& toolbar() {
  static const QString value = QStringLiteral("#FAF6ED");
  return value;
}

/// 面板描边。
inline const QString& border() {
  static const QString value = QStringLiteral("#E6E0D2");
  return value;
}

/// 主文字。
inline const QString& textPrimary() {
  static const QString value = QStringLiteral("#3B3A35");
  return value;
}

/// 次要文字/单位/说明。
inline const QString& textMuted() {
  static const QString value = QStringLiteral("#8C877A");
  return value;
}

/// 品牌绿：主按钮、进度条已完成段。
inline const QString& brand() {
  static const QString value = QStringLiteral("#A8D8B9");
  return value;
}

/// 浅绿：开关处于“开”时的底。
inline const QString& brandLight() {
  static const QString value = QStringLiteral("#C6E9D3");
  return value;
}

/// 更浅的绿：悬停。
inline const QString& brandLighter() {
  static const QString value = QStringLiteral("#D7EDDF");
  return value;
}

/// 绿底上的文字色（对比度足够，别用 textPrimary）。
inline const QString& onBrand() {
  static const QString value = QStringLiteral("#2F5D45");
  return value;
}

/// 状态徽章底。
inline const QString& badge() {
  static const QString value = QStringLiteral("#C8E6D2");
  return value;
}

/// 强调红：失败/丢失。
inline const QString& danger() {
  static const QString value = QStringLiteral("#E0605F");
  return value;
}

/// 深红：红色文字。
inline const QString& dangerText() {
  static const QString value = QStringLiteral("#C44D4C");
  return value;
}

/// 青绿：次要数据（内存、深度）。
inline const QString& teal() {
  static const QString value = QStringLiteral("#79B5A4");
  return value;
}

/// 蓝：地图点云。
inline const QString& blue() {
  static const QString value = QStringLiteral("#5B8DB8");
  return value;
}

/// 匹配线颜色（比点云蓝更淡，避免盖住点）。
inline const QString& matchLine() {
  static const QString value = QStringLiteral("#9BB8D6");
  return value;
}

/// 琥珀：关键帧。
inline const QString& amber() {
  static const QString value = QStringLiteral("#F5C452");
  return value;
}

/// 进度条凹槽。
inline const QString& groove() {
  static const QString value = QStringLiteral("#EFEAE0");
  return value;
}

/// 视频区底色（图像还没到时看到的东西）。
inline const QString& videoBackground() {
  static const QString value = QStringLiteral("#E7E3D8");
  return value;
}

/// 3D 区底色。
inline const QString& mapBackground() {
  static const QString value = QStringLiteral("#F8F5EE");
  return value;
}

/// 参考轨迹（GT）颜色。
inline const QString& referenceTrajectory() {
  static const QString value = QStringLiteral("#B9B3A6");
  return value;
}

/// 把颜色常量转成 `QColor`，供自绘控件使用。
[[nodiscard]] inline QColor color(const QString& hex) { return QColor(hex); }

// ---------- 字体 ----------

/// 字体族：设计稿是 PingFang SC，Windows 上退到微软雅黑（两者字宽接近）。
inline const QString& fontFamily() {
  static const QString value = QStringLiteral("Microsoft YaHei");
  return value;
}

/// 面板标题（「运行状态与资源监控」）。
inline int titlePixelSize() { return 15; }

/// 正文/标签。
inline int bodyPixelSize() { return 13; }

/// 小字：单位、说明、时间戳。
inline int captionPixelSize() { return 12; }

/// 大号数字：帧率、内点数。
inline int numericPixelSize() { return 20; }

// ---------- 圆角与间距 ----------

/// 卡片圆角。
inline int cardRadius() { return 14; }

/// 按钮/开关圆角。
inline int buttonRadius() { return 10; }

/// 标签胶囊圆角。
inline int pillRadius() { return 16; }

/// 卡片内边距。
inline int cardPadding() { return 16; }

/// 卡片之间的间距（也是窗口外边距）。
inline int gap() { return 16; }

// ---------- 主要尺寸（来自设计稿 1600×940，交接 §2/§3） ----------

/// 窗口初始尺寸。
inline int windowWidth() { return 1600; }
inline int windowHeight() { return 940; }

/// 窗口最小尺寸：再窄面板就会挤掉数字的小数位。
inline int minimumWindowWidth() { return 1280; }
inline int minimumWindowHeight() { return 800; }

/// 工具栏高度。
inline int toolbarHeight() { return 64; }

/// 状态栏高度。
inline int statusBarHeight() { return 41; }

/// 右侧栏宽度（监控面板与 3D 面板同宽）。
inline int sidePanelWidth() { return 472; }

/// 右侧监控面板高度；3D 面板吃掉剩余高度。
inline int monitorPanelHeight() { return 320; }

}  // namespace sfc_slam::viewer::theme
