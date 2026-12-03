#ifndef SFC_SLAM_VIEWER_DATASET_REGISTRY_H
#define SFC_SLAM_VIEWER_DATASET_REGISTRY_H

#include <QString>
#include <QVector>

#include <optional>

/// 「选择数据集」对话框背后的清单。
///
/// 存的是「用户登记过的数据集」，不是「扫描磁盘找到的数据集」——后者对 TUM 这种
/// 目录结构不可靠（`rgb.txt` 可能在任意深度）。清单落在 `QSettings`
/// （与 `viewer_paths.h` 同一个组织名/应用名），卸载重装不丢。
namespace sfc_slam::viewer::dataset_registry {

/// 一条登记项。`name` 只用于显示，可以重名；`path` 是判重键。
struct Entry {
  QString name;
  QString path;
};

/// 读全部登记项，按加入顺序。
[[nodiscard]] QVector<Entry> load();

/// 覆盖写入。
void store(const QVector<Entry>& entries);

/// 追加一条（`path` 已存在时只更新名字，不产生重复行）。
void add(const QString& name, const QString& path);

/// 追加或把已有项提到最前——最近用过的数据集排在列表首位。
void touch(const QString& path);

/// 检查一个目录能不能作为 RGB-D 数据集打开：成功返回 `std::nullopt`，
/// 失败返回一句人话（用于徽章 tooltip）。
[[nodiscard]] std::optional<QString> checkAvailability(const QString& path);

/// 给新登记项起个默认名字：取目录名；目录名是 `rgbd_dataset_xxx` 这类
/// 与外层同名的重复结构时，向上退一级取父目录名，否则列表里会出现
/// 两行一模一样的名字。
[[nodiscard]] QString suggestName(const QString& path);

}  // namespace sfc_slam::viewer::dataset_registry

#endif  // SFC_SLAM_VIEWER_DATASET_REGISTRY_H
