#include "viewer/log_panel.h"

#include <QComboBox>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QVBoxLayout>

#include "viewer/theme.h"

namespace sfc_slam::viewer {

LogPanel::LogPanel(LogStore* store, QWidget* parent) : QWidget(parent), mStore(store) {
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(0, 0, 0, 0);
  layout->setSpacing(6);

  auto* header = new QHBoxLayout();
  header->setContentsMargins(theme::cardPadding(), 0, theme::cardPadding(), 0);
  header->setSpacing(8);

  // 标题由所在 QDockWidget 提供，这里不再重复一个「运行日志」——两行同名标题看着像 Bug。
  mFilter = new QComboBox(this);
  // 顺序与 LogLevel 的数值一致，onFilterChanged() 直接用它换算最低等级。
  mFilter->addItem(QStringLiteral("信息及以上"));
  mFilter->addItem(QStringLiteral("警告及以上"));
  mFilter->addItem(QStringLiteral("错误"));
  mFilter->addItem(QStringLiteral("全部（含 debug）"));
  mFilter->setCurrentIndex(0);
  mFilter->setToolTip(QStringLiteral("只影响显示。全局日志级别由 SLAM 侧设定，面板不改它。"));

  mCount = new QLabel(QStringLiteral("0 条"), this);
  mCount->setObjectName(QStringLiteral("StatusText"));

  mClear = new QPushButton(QStringLiteral("清空"), this);
  mClear->setProperty("pill", QStringLiteral("true"));
  mClear->setChecked(true);

  header->addStretch(1);
  header->addWidget(mCount);
  header->addWidget(mFilter);
  header->addWidget(mClear);

  mView = new QPlainTextEdit(this);
  mView->setObjectName(QStringLiteral("LogView"));
  mView->setReadOnly(true);
  mView->setMaximumBlockCount(static_cast<int>(kMaxLines));
  mView->setLineWrapMode(QPlainTextEdit::NoWrap);
  // 日志用等宽字体：时间戳与缩进对齐后，扫一列比读一段快。
  QFont mono = QFontDatabase::systemFont(QFontDatabase::FixedFont);
  mono.setPixelSize(theme::captionPixelSize());
  mView->setFont(mono);

  layout->addLayout(header);
  layout->addWidget(mView, 1);

  connect(mFilter, &QComboBox::currentIndexChanged, this, [this](int) { onFilterChanged(); });
  connect(mClear, &QPushButton::clicked, this, &LogPanel::onClear);
}

LogLevel LogPanel::minimumLevel() const {
  switch (mFilter->currentIndex()) {
    case 1:
      return LogLevel::kWarn;
    case 2:
      return LogLevel::kError;
    case 3:
      return LogLevel::kTrace;
    case 0:
    default:
      return LogLevel::kInfo;
  }
}

void LogPanel::refresh() {
  if (mStore == nullptr || !isVisible()) {
    return;
  }
  const std::vector<LogEntry> fresh = mStore->takeSince(mVersion);
  if (fresh.empty()) {
    return;
  }

  bool appended = false;
  const LogLevel minimum = minimumLevel();
  QString block;
  for (const LogEntry& entry : fresh) {
    mEntries.push_back(entry);
    if (static_cast<int>(entry.level) < static_cast<int>(minimum)) {
      continue;
    }
    if (!block.isEmpty()) {
      block += QLatin1Char('\n');
    }
    block += QString::fromStdString(entry.text);
    appended = true;
  }
  while (mEntries.size() > kMaxLines) {
    mEntries.pop_front();
  }

  if (appended) {
    // 跟着底部走：调试时最关心刚发生的事。用户手动上滚时不强拽——Qt 的
    // QPlainTextEdit 在光标位于末尾时才会自动滚，所以这里显式把光标放末尾。
    QTextCursor cursor = mView->textCursor();
    cursor.movePosition(QTextCursor::End);
    mView->setTextCursor(cursor);
    mView->appendPlainText(block);
  }
  mCount->setText(QStringLiteral("%1 条").arg(mEntries.size()));
}

void LogPanel::rebuildView() {
  const LogLevel minimum = minimumLevel();
  QString text;
  for (const LogEntry& entry : mEntries) {
    if (static_cast<int>(entry.level) < static_cast<int>(minimum)) {
      continue;
    }
    if (!text.isEmpty()) {
      text += QLatin1Char('\n');
    }
    text += QString::fromStdString(entry.text);
  }
  mView->setPlainText(text);
  QTextCursor cursor = mView->textCursor();
  cursor.movePosition(QTextCursor::End);
  mView->setTextCursor(cursor);
}

void LogPanel::onFilterChanged() { rebuildView(); }

void LogPanel::onClear() {
  mEntries.clear();
  mView->clear();
  mCount->setText(QStringLiteral("0 条"));
  emit clearRequested();
}

}  // namespace sfc_slam::viewer
