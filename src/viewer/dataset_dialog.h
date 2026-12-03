#ifndef SFC_SLAM_VIEWER_DATASET_DIALOG_H
#define SFC_SLAM_VIEWER_DATASET_DIALOG_H

#include <QDialog>
#include <QString>

// 前置声明必须留在全局命名空间：写进 `sfc_slam::viewer` 里会声明出一个
// 同名的「viewer::QListWidget」，此后该命名空间里所有 QListWidget 都会解析到
// 这个空壳上，报 `C2027: 使用了未定义类型`。
#include "viewer/dataset_registry.h"

class QListWidget;
class QPushButton;

namespace sfc_slam::viewer {

/// 「选择数据集」对话框（设计稿 Modal B，600×620）。
///
/// 列表里是登记过的数据集，每行给出名称、路径、格式与可用性徽章；
/// 「重新检查」重跑一次可用性探测，「添加新数据集」选目录后立刻探测。
/// 只有可用的行才能确认——不可用的行点得动但「确认选择」是灰的。
class DatasetDialog final : public QDialog {
  Q_OBJECT

 public:
  explicit DatasetDialog(const QString& currentPath, QWidget* parent = nullptr);

  /// 用调用方给的登记项构造：测试用它注入临时目录，生产代码走上面那个重载。
  /// 对话框因此**不直接读全局 QSettings**，这也是它可测的原因。
  DatasetDialog(const QString& currentPath, QVector<dataset_registry::Entry> entries,
                QWidget* parent = nullptr);

  /// 用户确认的目录；对话框被取消时是空串。
  [[nodiscard]] QString selectedPath() const { return mSelectedPath; }

 private:
  void buildHeader();
  void buildList();
  void buildFooter();
  /// 用登记项重建整张列表，并重算每行的可用性徽章。
  void reloadList();
  /// 复查所有行（不重新读取登记表），用于「重新检查」。
  void recheckAll();
  void addDatasetViaDialog();
  /// 从登记表里删掉当前选中的那一行。
  void removeSelectedDataset();
  void updateSelectionButtons();
  /// 选中行的视觉状态：背景、左侧色条由 QSS 的 `[selected="true"]` 决定，
  /// 这里只负责改属性并重新 polish（Qt 不会为属性变化自动重算样式）。
  void applyRowHighlight();
  void acceptSelection();

  QVector<dataset_registry::Entry> mEntries;
  QString mCurrentPath;
  QString mSelectedPath;
  QListWidget* mList = nullptr;
  QPushButton* mCheckAgain = nullptr;
  QPushButton* mRemove = nullptr;
  QPushButton* mConfirm = nullptr;
};

}  // namespace sfc_slam::viewer

#endif  // SFC_SLAM_VIEWER_DATASET_DIALOG_H
