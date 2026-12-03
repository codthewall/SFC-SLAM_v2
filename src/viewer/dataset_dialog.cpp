#include "viewer/dataset_dialog.h"

#include <QDialogButtonBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QPainter>
#include <QPushButton>
#include <QSizePolicy>
#include <QStyle>
#include <QVBoxLayout>
#include <QWidget>

#include "viewer/dataset_registry.h"
#include "viewer/theme.h"
#include "viewer/viewer_paths.h"

namespace sfc_slam::viewer {

namespace {

/// 弹窗尺寸与设计稿一致（Modal B：600×620）。
constexpr int kDialogWidth = 600;
constexpr int kDialogHeight = 620;
/// 每一行的高度：三行文字（名称/路径/格式）刚好放得下，又不至于松垮。
constexpr int kRowHeight = 72;
/// 路径标签的最小宽度：够看清是哪一级目录，又不至于把徽章挤没了。
constexpr int kPathMinimumWidth = 260;

/// 一行的可用性结论。
struct Availability {
  bool available = false;
  QString message;
};

/// 徽章文字：可用 / 不可用。
QString badgeText(bool available) { return available ? QStringLiteral("可用") : QStringLiteral("不可用"); }

/**
 * @brief 会按控件宽度做中间省略的标签。
 *
 * 数据集路径通常比列表宽。要么它把右边的徽章挤成一条缝，要么被裁掉尾巴、看不出
 * 是哪个目录。`QLabel` 自己没有省略功能，所以这里只重写绘制：文字照旧放进去
 * （无障碍与复制都能拿到完整内容），画的时候按可用宽度 `Qt::ElideMiddle`。
 */
class ElidedLabel final : public QLabel {
 public:
  ElidedLabel(const QString& text, QWidget* parent) : QLabel(parent), mFullText(text) {
    setText(text);
    setToolTip(text);
  }

 protected:
  void paintEvent(QPaintEvent* event) override {
    Q_UNUSED(event);
    QPainter painter(this);
    const QRect box = contentsRect();
    const QString elided = fontMetrics().elidedText(mFullText, Qt::ElideMiddle, box.width());
    painter.setPen(palette().color(foregroundRole()));
    painter.drawText(box, Qt::AlignLeft | Qt::AlignVCenter, elided);
  }

 private:
  QString mFullText;
};

}  // namespace

DatasetDialog::DatasetDialog(const QString& currentPath, QWidget* parent)
    : DatasetDialog(currentPath, dataset_registry::load(), parent) {}

DatasetDialog::DatasetDialog(const QString& currentPath, QVector<dataset_registry::Entry> entries,
                             QWidget* parent)
    : QDialog(parent), mEntries(std::move(entries)), mCurrentPath(currentPath) {
  setWindowTitle(QStringLiteral("选择数据集"));
  setModal(true);
  setFixedSize(kDialogWidth, kDialogHeight);

  auto* root = new QVBoxLayout(this);
  root->setContentsMargins(theme::cardPadding(), theme::cardPadding(), theme::cardPadding(),
                           theme::cardPadding());
  root->setSpacing(theme::gap());
  buildHeader();
  buildList();
  buildFooter();

  reloadList();
}

void DatasetDialog::buildHeader() {
  auto* layout = qobject_cast<QVBoxLayout*>(this->layout());
  auto* title = new QLabel(QStringLiteral("数据集"), this);
  title->setObjectName(QStringLiteral("CardTitle"));
  layout->addWidget(title);

  auto* hint = new QLabel(
      QStringLiteral("登记过的数据集都在下面。标记为不可用的通常是路径移动了，或者目录选到了外层"
                     "（TUM 的 rgb.txt 在内层同名目录里）。"),
      this);
  hint->setObjectName(QStringLiteral("StatusText"));
  hint->setWordWrap(true);
  layout->addWidget(hint);
}

void DatasetDialog::buildList() {
  auto* layout = qobject_cast<QVBoxLayout*>(this->layout());
  mList = new QListWidget(this);
  mList->setObjectName(QStringLiteral("DatasetList"));
  mList->setSelectionMode(QAbstractItemView::SingleSelection);
  mList->setAlternatingRowColors(false);
  connect(mList, &QListWidget::itemSelectionChanged, this, &DatasetDialog::updateSelectionButtons);
  connect(mList, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem*) { acceptSelection(); });
  layout->addWidget(mList, 1);
}

void DatasetDialog::buildFooter() {
  auto* layout = qobject_cast<QVBoxLayout*>(this->layout());
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel, this);
  buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));

  auto* addButton = buttons->addButton(QStringLiteral("+ 添加新数据集"), QDialogButtonBox::ActionRole);
  connect(addButton, &QPushButton::clicked, this, &DatasetDialog::addDatasetViaDialog);

  mCheckAgain = buttons->addButton(QStringLiteral("重新检查"), QDialogButtonBox::ActionRole);
  connect(mCheckAgain, &QPushButton::clicked, this, &DatasetDialog::recheckAll);

  mRemove = buttons->addButton(QStringLiteral("删除"), QDialogButtonBox::DestructiveRole);
  mRemove->setToolTip(QStringLiteral("从登记表里移掉这一行，不删除磁盘上的数据"));
  connect(mRemove, &QPushButton::clicked, this, &DatasetDialog::removeSelectedDataset);

  mConfirm = buttons->addButton(QStringLiteral("确认选择"), QDialogButtonBox::AcceptRole);
  connect(mConfirm, &QPushButton::clicked, this, &DatasetDialog::acceptSelection);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

  layout->addWidget(buttons);
}

void DatasetDialog::reloadList() {
  mList->clear();
  const QVector<dataset_registry::Entry>& entries = mEntries;
  int currentRow = -1;
  for (const dataset_registry::Entry& entry : entries) {
    auto* item = new QListWidgetItem(mList);
    item->setSizeHint(QSize(0, kRowHeight));
    item->setData(Qt::UserRole, entry.path);

    const std::optional<QString> failure = dataset_registry::checkAvailability(entry.path);
    const Availability availability{failure.has_value() == false,
                                    failure.has_value() ? *failure : QString()};

    auto* row = new QWidget(mList);
    // 行背景与左侧色条由 QSS 的 `QWidget#DatasetRow[selected="true"]` 决定，见
    // `style_sheet.cpp`；选中态由 `applyRowHighlight()` 在选中变化时刷新。
    row->setObjectName(QStringLiteral("DatasetRow"));
    row->setProperty("selected", false);
    auto* rowLayout = new QHBoxLayout(row);
    rowLayout->setContentsMargins(theme::gap(), 6, theme::gap(), 6);
    rowLayout->setSpacing(theme::gap());

    auto* textLayout = new QVBoxLayout();
    textLayout->setSpacing(2);

    auto* name = new QLabel(entry.name.isEmpty() ? entry.path : entry.name, row);
    name->setObjectName(QStringLiteral("RowTitle"));
    auto* path = new ElidedLabel(entry.path, row);
    // 路径可以很长。给它一个固定的最小宽度（弹窗宽 600，扣掉徽章还绰绰有余），
    // 超出部分由 ElidedLabel 画成中间省略号，右边两个徽章也拿得到自然宽度。
    path->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    path->setMinimumWidth(kPathMinimumWidth);
    path->setObjectName(QStringLiteral("StatusText"));
    auto* kind = new QLabel(QStringLiteral("RGB-D · TUM 格式"), row);
    kind->setObjectName(QStringLiteral("StatusText"));

    textLayout->addWidget(name);
    textLayout->addWidget(path);
    textLayout->addWidget(kind);
    rowLayout->addLayout(textLayout, 1);

    // 「当前」徽章：正在跑的那个数据集要一眼能认出来，否则删错行、选错行都可能。
    const bool isCurrent = !mCurrentPath.isEmpty() && entry.path == mCurrentPath;
    if (isCurrent) {
      auto* current = new QLabel(QStringLiteral("当前"), row);
      current->setProperty("badge", QStringLiteral("current"));
      current->setToolTip(QStringLiteral("正在运行的数据集"));
      rowLayout->addWidget(current, 0, Qt::AlignVCenter);
    }

    auto* badge = new QLabel(badgeText(availability.available), row);
    badge->setProperty("badge", availability.available ? QStringLiteral("true")
                                                      : QStringLiteral("error"));
    badge->setToolTip(availability.available ? QStringLiteral("可以打开")
                                             : availability.message);
    rowLayout->addWidget(badge, 0, Qt::AlignVCenter);

    mList->setItemWidget(item, row);
    // 不可用的行也允许选中（方便看 tooltip 里为什么不可用），但确认按钮会拦住。

    if (!mCurrentPath.isEmpty() && entry.path == mCurrentPath) {
      currentRow = mList->row(item);
    }
  }

  if (currentRow >= 0) {
    mList->setCurrentRow(currentRow);
  } else if (mList->count() > 0) {
    mList->setCurrentRow(0);
  }
  updateSelectionButtons();
}

void DatasetDialog::recheckAll() {
  // 只重算徽章，不重新读登记表：用户点「重新检查」是想知道刚才修好的路径现在能不能用。
  for (int row = 0; row < mList->count(); ++row) {
    QListWidgetItem* item = mList->item(row);
    const QString path = item->data(Qt::UserRole).toString();
    QWidget* rowWidget = mList->itemWidget(item);
    if (rowWidget == nullptr) {
      continue;
    }
    auto* badge = rowWidget->findChild<QLabel*>();
    // findChild 会先命中名称标签；用属性过滤拿到徽章本身。
    const QList<QLabel*> labels = rowWidget->findChildren<QLabel*>();
    for (QLabel* label : labels) {
      if (label->property("badge").isValid()) {
        badge = label;
        break;
      }
    }
    if (badge == nullptr) {
      continue;
    }
    const std::optional<QString> failure = dataset_registry::checkAvailability(path);
    badge->setText(badgeText(!failure.has_value()));
    badge->setProperty("badge", failure.has_value() ? QStringLiteral("error") : QStringLiteral("true"));
    badge->setToolTip(failure.has_value() ? *failure : QStringLiteral("可以打开"));
    // 改了属性要重新 polish 一次，否则 QSS 的 [badge="error"] 不会重新求值。
    badge->style()->unpolish(badge);
    badge->style()->polish(badge);
  }
  updateSelectionButtons();
}

void DatasetDialog::addDatasetViaDialog() {
  const QString directory = QFileDialog::getExistingDirectory(
      this, QStringLiteral("选择 TUM RGB-D 数据集目录"), lastDatasetDirectory());
  if (directory.isEmpty()) {
    return;
  }
  rememberDatasetDirectory(directory);
  const QString name = dataset_registry::suggestName(directory);
  dataset_registry::add(name, directory);
  mEntries.push_back(dataset_registry::Entry{name, directory});
  reloadList();
  // 选中刚加的那一行。
  for (int row = 0; row < mList->count(); ++row) {
    if (mList->item(row)->data(Qt::UserRole).toString() == directory) {
      mList->setCurrentRow(row);
      break;
    }
  }
  updateSelectionButtons();
}

void DatasetDialog::updateSelectionButtons() {
  QListWidgetItem* item = mList->currentItem();
  bool canConfirm = false;
  if (item != nullptr) {
    const QString path = item->data(Qt::UserRole).toString();
    canConfirm = !dataset_registry::checkAvailability(path).has_value();
  }
  if (mConfirm != nullptr) {
    mConfirm->setEnabled(canConfirm);
    mConfirm->setToolTip(canConfirm ? QStringLiteral("打开这个数据集")
                                    : QStringLiteral("这一行不可用，先修好路径或换一行"));
  }
  if (mRemove != nullptr) {
    mRemove->setEnabled(item != nullptr);
  }
  applyRowHighlight();
}

void DatasetDialog::applyRowHighlight() {
  const int selectedRow = mList->currentRow();
  for (int row = 0; row < mList->count(); ++row) {
    QWidget* rowWidget = mList->itemWidget(mList->item(row));
    if (rowWidget == nullptr) {
      continue;
    }
    const bool selected = row == selectedRow;
    if (rowWidget->property("selected").toBool() == selected) {
      continue;
    }
    rowWidget->setProperty("selected", selected);
    // 属性变了不会自动重算样式，必须手工 unpolish/polish 一次。
    rowWidget->style()->unpolish(rowWidget);
    rowWidget->style()->polish(rowWidget);
  }
}

void DatasetDialog::removeSelectedDataset() {
  QListWidgetItem* item = mList->currentItem();
  if (item == nullptr) {
    return;
  }
  const QString path = item->data(Qt::UserRole).toString();
  for (int index = 0; index < mEntries.size(); ++index) {
    if (mEntries.at(index).path == path) {
      mEntries.remove(index);
      break;
    }
  }
  // 只动登记表，不碰磁盘上的数据：删一行是「不想再看到」，不是「删库」。
  dataset_registry::store(mEntries);
  const int previousRow = mList->currentRow();
  reloadList();
  if (mList->count() > 0) {
    mList->setCurrentRow(qMin(previousRow, mList->count() - 1));
  }
  updateSelectionButtons();
}

void DatasetDialog::acceptSelection() {
  QListWidgetItem* item = mList->currentItem();
  if (item == nullptr) {
    return;
  }
  const QString path = item->data(Qt::UserRole).toString();
  if (dataset_registry::checkAvailability(path).has_value()) {
    return;
  }
  mSelectedPath = path;
  dataset_registry::touch(path);
  accept();
}

}  // namespace sfc_slam::viewer
