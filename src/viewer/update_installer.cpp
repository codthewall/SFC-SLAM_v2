#include "viewer/update_installer.h"

#include <QDir>
#include <QFileInfo>
#include <QStringList>

namespace sfc_slam::viewer {
namespace {

/// 分发包的标记文件，由 `scripts/package-viewer.ps1` 写进安装目录。
constexpr auto kPackagedMarker = "运行说明.txt";

/// 批处理里引用路径一律加引号，但路径本身不能再带引号，先统一成干净形式。
QString cleanPath(const QString& path) {
  return QDir::toNativeSeparators(QDir::cleanPath(path));
}

}  // namespace

QString toCrlf(const QString& text) {
  QString normalized = text;
  normalized.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
  normalized.replace(QLatin1Char('\n'), QStringLiteral("\r\n"));
  return normalized;
}

InstallLayout resolveInstallLayout(const QString& executablePath) {
  InstallLayout layout;
  const QFileInfo executableInfo(executablePath);
  layout.executable = cleanPath(executableInfo.absoluteFilePath());
  layout.installDir = cleanPath(executableInfo.absolutePath());
  const QString updateRoot = QDir(layout.installDir).filePath(QStringLiteral(".update"));
  layout.stagingDir = QDir(updateRoot).filePath(QStringLiteral("staging"));
  layout.applyScript = QDir(updateRoot).filePath(QStringLiteral("apply_update.bat"));
  layout.packaged = QFileInfo::exists(QDir(layout.installDir).filePath(QString::fromUtf8(kPackagedMarker)));
  return layout;
}

QString buildApplyScript(const InstallLayout& layout, qint64 parentPid) {
  // 说明：
  //  * `tasklist /FI "PID eq N"` 找自己：主程序退出前，这个 PID 一直存在。
  //  * robocopy 的退出码 < 8 都算成功（1 = 拷了文件，2 = 有多余文件，3 = 两者），
  //    所以只在 >= 8 时才提示失败，别用 errorlevel 判等于 0。
  //  * `(goto) 2>nul & del "%~f0"` 是删除自身的老写法，单独一行 del 会因文件占用失败。
  QStringList lines;
  lines << QStringLiteral("@echo off");
  lines << QStringLiteral("setlocal enableextensions");
  lines << QStringLiteral("chcp 65001 >nul");
  lines << QStringLiteral("set \"TARGET=__TARGET__\"");
  lines << QStringLiteral("set \"SOURCE=__SOURCE__\"");
  lines << QStringLiteral("set \"EXE=__EXE__\"");
  lines << QStringLiteral("set \"PID=__PID__\"").replace(QStringLiteral("__PID__"), QString::number(parentPid));
  lines << QStringLiteral("");
  lines << QStringLiteral(":wait");
  lines << QStringLiteral("tasklist /FI \"PID eq %PID%\" 2>nul | find \"%PID%\" >nul");
  lines << QStringLiteral("if not errorlevel 1 (");
  lines << QStringLiteral("  timeout /t 1 /nobreak >nul");
  lines << QStringLiteral("  goto wait");
  lines << QStringLiteral(")");
  lines << QStringLiteral("");
  lines << QStringLiteral("robocopy \"%SOURCE%\" \"%TARGET%\" /E /NFL /NDL /NJH /NJS /NP >nul");
  lines << QStringLiteral("if errorlevel 8 (");
  lines << QStringLiteral("  echo Update failed, starting the previous version.");
  lines << QStringLiteral(")");
  lines << QStringLiteral("");
  lines << QStringLiteral("rmdir /s /q \"%SOURCE%\" >nul 2>nul");
  lines << QStringLiteral("start \"\" \"%EXE%\" --updated");
  lines << QStringLiteral("(goto) 2>nul & del \"%~f0\"");

  QString script = lines.join(QLatin1Char('\n'));
  // cmd 里的路径统一用反斜杠：robocopy 对正斜杠也能跑，但 `cd`/`start` 混用两种
  // 分隔符时行为会不一致，索性在写进脚本前就归一。
  script.replace(QStringLiteral("__TARGET__"), QDir::toNativeSeparators(layout.installDir));
  script.replace(QStringLiteral("__SOURCE__"), QDir::toNativeSeparators(layout.stagingDir));
  script.replace(QStringLiteral("__EXE__"), QDir::toNativeSeparators(layout.executable));
  return toCrlf(script) + QStringLiteral("\r\n");
}

}  // namespace sfc_slam::viewer
