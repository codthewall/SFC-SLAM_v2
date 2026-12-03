#pragma once

/**
 * @file log_panel.h
 * @brief 日志面板：把 `LogStore` 里的行按等级过滤后铺到一个只读文本框上。
 *
 * 独立于 `MainWindow` 是有意的：`MainWindow` 已经 500 多行（R-012 限 400 行），
 * 日志的过滤、自动滚动、清空这些「纯界面」逻辑放在这里，主窗口只负责摆放和喂数据。
 *
 * 面板**不**持有 `spdlog` sink：sink 的生死由 `MainWindow` 管（要先让 SLAM 线程
 * 退出），面板只读 `LogStore`。
 */

#include <cstdint>
#include <deque>

#include <QWidget>

#include "viewer/log_store.h"

class QComboBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;

namespace sfc_slam::viewer {

class LogPanel final : public QWidget {
  Q_OBJECT

 public:
  explicit LogPanel(LogStore* store, QWidget* parent = nullptr);

  /// 把 store 里的新行取过来。由 `MainWindow` 的轮询定时器驱动，
  /// 面板隐藏时它直接返回，避免看不见的控件还在排版。
  void refresh();

  /// 面板上会累积多少行（超过就丢掉最旧的）。
  static constexpr std::size_t kMaxLines = LogStore::kCapacity;

 signals:
  /// 用户点了「清空」。
  void clearRequested();

 private:
  void rebuildView();
  void onFilterChanged();
  void onClear();
  [[nodiscard]] LogLevel minimumLevel() const;

  LogStore* mStore = nullptr;
  QComboBox* mFilter = nullptr;
  QPlainTextEdit* mView = nullptr;
  QLabel* mCount = nullptr;
  QPushButton* mClear = nullptr;
  /// 已经取到的条目。改等级过滤时靠它重排，不必回读 store。
  std::deque<LogEntry> mEntries;
  std::uint64_t mVersion = 0;
};

}  // namespace sfc_slam::viewer
