#ifndef SFC_SLAM_VIEWER_PARAMETER_DIALOG_H
#define SFC_SLAM_VIEWER_PARAMETER_DIALOG_H

#include <QDialog>
#include <QString>

#include <optional>

#include "io/settings.h"

class QGridLayout;
class QTabWidget;
class QVBoxLayout;
class QWidget;

namespace sfc_slam::viewer {

/// 参数调整对话框（设计稿 Modal A，720×760）。
///
/// 本版**只读**：把当前真正生效的 `Settings` 摊开给人看，值可选可复制，但改不了。
/// 改参数要重建 `System`（`io::Settings` 是值对象、没有 setter），那条路在下一步交付，
/// 所以底部只有「恢复默认」（把界面滚回打开时的值，提示文案说明它不改磁盘）与「关闭」。
class ParameterDialog final : public QDialog {
  Q_OBJECT

 public:
  explicit ParameterDialog(const io::Settings& settings, QWidget* parent = nullptr);

  /// 打开时的那份参数，供测试与「恢复默认」比对。
  [[nodiscard]] const io::Settings& settings() const { return mSettings; }

 private:
  void buildHeader();
  void buildTabs();
  void buildFooter();
  /// 四个页签各建一页；每页都是「名称 → 值」的两列网格。
  [[nodiscard]] QWidget* buildCameraTab();
  [[nodiscard]] QWidget* buildExtractorTab();
  [[nodiscard]] QWidget* buildTrackingTab();
  [[nodiscard]] QWidget* buildBackendTab();
  /// 往网格里加一行只读值，返回该行占用的行号。
  int addRow(QGridLayout* grid, int row, const QString& name, const QString& value,
             const QString& tooltip = QString());
  void scrollToTop();

  io::Settings mSettings;
  QVBoxLayout* mRoot = nullptr;
  QTabWidget* mTabs = nullptr;
};

/// 把浮点数写成「人能读」的形式：整数不带小数点，其余保留到有效位。
[[nodiscard]] QString formatNumber(double value);
/// 布尔量统一写成「开 / 关」，不用 true/false。
[[nodiscard]] QString formatSwitch(bool value);

}  // namespace sfc_slam::viewer

#endif  // SFC_SLAM_VIEWER_PARAMETER_DIALOG_H
