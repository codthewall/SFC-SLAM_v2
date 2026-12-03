#pragma once
/**
 * @file update_installer.h
 * @brief 「一键更新」落地所需的路径与脚本生成，纯字符串处理，不下载、不执行。
 *
 * Windows 上不能替换一个正在运行的可执行文件，所以自更新的套路是：
 *   1. 新版本下载并解压到安装目录旁边的 `.update\staging`；
 *   2. 写一个批处理 `apply_update.bat`，它先等本进程退出，再用 robocopy 覆盖，
 *      最后重启 exe 并删掉自己；
 *   3. 主程序 `QProcess::startDetached` 拉起这个批处理，然后自己关窗。
 *
 * 这里只负责 1、2 两件事，第 3 件在窗口里做——这样脚本内容可以在测试里逐行断言。
 */
#include <QString>

namespace sfc_slam::viewer {

/// 一次安装的目录布局。全部是绝对路径，便于直接写进批处理。
struct InstallLayout {
  QString installDir;   ///< exe 所在目录（被覆盖的目标）
  QString stagingDir;   ///< `<installDir>/.update/staging`，新版本解压到这里
  QString applyScript;  ///< `<installDir>/.update/apply_update.bat`
  QString executable;   ///< 要重启的 exe 绝对路径
  bool packaged = false;  ///< 是否是分发包形态（不是源码树里的构建目录）
};

/**
 * @brief 从 exe 路径推出安装布局。
 *
 * `packaged` 的判断依据是安装目录里有没有 `运行说明.txt`——那是
 * `scripts/package-viewer.ps1` 生成的标记文件。源码树的 `build/msvc-release/`
 * 里同样有 Qt6*.dll，光看 DLL 分不出「用户装的」和「开发者编的」，而这两者的
 * 更新方式完全不同（后者该用 `git pull`）。
 */
InstallLayout resolveInstallLayout(const QString& executablePath);

/**
 * @brief 生成 `apply_update.bat` 的内容。
 *
 * 约定：脚本只用 ASCII，避免 cmd 在 GBK/UTF-8 之间扯皮；换行用 CRLF，因为记事本
 * 之外的编辑器不保证，而 cmd 对 LF-only 的批处理偶尔会漏掉最后一行。
 *
 * @param layout   安装布局
 * @param parentPid 当前进程 PID，脚本靠它判断「主程序是否已经退出」
 */
QString buildApplyScript(const InstallLayout& layout, qint64 parentPid);

/// 把纯文本转成 CRLF 行尾的批处理文本（导出给测试与写盘用）。
QString toCrlf(const QString& text);

}  // namespace sfc_slam::viewer
