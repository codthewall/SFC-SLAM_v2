#pragma once
/**
 * @file viewer_paths.h
 * @brief 查看器的路径约定：默认配置文件位置、上次用过的数据集目录。
 *
 * ## 为什么默认配置路径是编译期常量
 * 这是一个开发者调试工具，它的正确用法就是「在源码树里跑」。把
 * `config/tum_freiburg1_desk2.yaml` 的绝对路径烧进二进制，比在运行时猜
 * 「可执行文件往上第几层是源码根」可靠得多，也不用给命令行加参数。
 * 需要换配置时用环境变量 `SFC_SLAM_SETTINGS` 覆盖即可。
 *
 * `SFC_VIEWER_DEFAULT_SETTINGS` 由 CMake 注入（见根 `CMakeLists.txt` 的
 * `SFC_BUILD_VIEWER` 块）；单测和 `sfc_viewer_core` 之外的目标不会用到它。
 */
#include <QDir>
#include <QString>
#include <QSettings>

namespace sfc_slam::viewer {

/// 默认的 SLAM 配置文件路径：先看环境变量，再回落到编译期常量。
[[nodiscard]] inline QString defaultSettingsPath() {
  const QString override = qEnvironmentVariable("SFC_SLAM_SETTINGS");
  if (!override.isEmpty()) {
    return override;
  }
  return QStringLiteral(SFC_VIEWER_DEFAULT_SETTINGS);
}

/// 「打开数据集」对话框的起始目录：记住上次选的，没有就用用户主目录。
[[nodiscard]] inline QString lastDatasetDirectory() {
  QSettings settings(QStringLiteral("SFC-SLAM"), QStringLiteral("viewer"));
  const QString remembered = settings.value(QStringLiteral("datasetDirectory")).toString();
  if (!remembered.isEmpty() && QDir(remembered).exists()) {
    return remembered;
  }
  return QDir::homePath();
}

/// 记住本次选择的数据集目录。下次打开对话框直接落在这里。
inline void rememberDatasetDirectory(const QString& directory) {
  QSettings settings(QStringLiteral("SFC-SLAM"), QStringLiteral("viewer"));
  settings.setValue(QStringLiteral("datasetDirectory"), directory);
}

}  // namespace sfc_slam::viewer
