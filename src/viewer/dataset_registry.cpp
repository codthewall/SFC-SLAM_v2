#include "viewer/dataset_registry.h"

#include <QDir>
#include <QFileInfo>
#include <QSettings>
#include <QStringList>

#include "io/tum_dataset.h"

namespace sfc_slam::viewer::dataset_registry {

namespace {

constexpr char kSettingsOrganization[] = "SFC-SLAM";
constexpr char kSettingsApplication[] = "viewer";
constexpr char kDatasetsKey[] = "datasets";

/// 一条登记项的存储形态：`名字|路径`。用竖线而不是 JSON，是为了在
/// `QSettings` 的 INI 后端里仍然是一行可读文本，出问题时能手改。
constexpr char kSeparator = '|';

QSettings openSettings() {
  return QSettings(QString::fromLatin1(kSettingsOrganization),
                   QString::fromLatin1(kSettingsApplication));
}

QString encode(const Entry& entry) {
  return entry.name + QLatin1Char(kSeparator) + entry.path;
}

Entry decode(const QString& line) {
  const int separator = line.indexOf(QLatin1Char(kSeparator));
  if (separator < 0) {
    // 没有分隔符就不是登记项（手改坏的行的典型形态），整条丢掉而不是猜。
    return Entry{};
  }
  return Entry{line.left(separator), line.mid(separator + 1)};
}

}  // namespace

QVector<Entry> load() {
  QSettings settings = openSettings();
  const QStringList lines = settings.value(QString::fromLatin1(kDatasetsKey)).toStringList();
  QVector<Entry> entries;
  entries.reserve(lines.size());
  for (const QString& line : lines) {
    const Entry entry = decode(line);
    if (!entry.path.isEmpty()) {
      entries.push_back(entry);
    }
  }
  return entries;
}

void store(const QVector<Entry>& entries) {
  QStringList lines;
  lines.reserve(entries.size());
  for (const Entry& entry : entries) {
    if (!entry.path.isEmpty()) {
      lines.push_back(encode(entry));
    }
  }
  QSettings settings = openSettings();
  settings.setValue(QString::fromLatin1(kDatasetsKey), lines);
}

void add(const QString& name, const QString& path) {
  if (path.isEmpty()) {
    return;
  }
  QVector<Entry> entries = load();
  for (Entry& entry : entries) {
    if (entry.path == path) {
      entry.name = name;
      store(entries);
      return;
    }
  }
  entries.push_back(Entry{name, path});
  store(entries);
}

void touch(const QString& path) {
  if (path.isEmpty()) {
    return;
  }
  QVector<Entry> entries = load();
  Entry moved;
  bool found = false;
  for (int index = 0; index < entries.size(); ++index) {
    if (entries[index].path == path) {
      moved = entries[index];
      entries.remove(index);
      found = true;
      break;
    }
  }
  if (!found) {
    moved = Entry{suggestName(path), path};
  }
  entries.prepend(moved);
  store(entries);
}

std::optional<QString> checkAvailability(const QString& path) {
  if (path.isEmpty()) {
    return QStringLiteral("路径为空");
  }
  const QFileInfo info(path);
  if (!info.exists() || !info.isDir()) {
    return QStringLiteral("目录不存在");
  }

  io::TumRgbdSourceConfig config;
  config.datasetPath = path.toStdString();
  std::variant<std::unique_ptr<io::TumDataset>, io::FrameSourceErrors> opened =
      io::TumDataset::open(config);
  if (auto* errors = std::get_if<io::FrameSourceErrors>(&opened)) {
    if (errors->empty()) {
      return QStringLiteral("无法打开");
    }
    // 只报第一条：对话框的 tooltip 是一行，堆十几条等于什么都读不到。
    return QString::fromStdString(errors->front().describe());
  }
  return std::nullopt;
}

QString suggestName(const QString& path) {
  // 空串交给 QDir 会得到 "."，列表里就出现一行叫「.」的数据集。
  const QString trimmed = path.trimmed();
  if (trimmed.isEmpty()) {
    return QStringLiteral("未命名数据集");
  }
  const QDir directory(trimmed);
  const QString name = directory.dirName();
  if (name.isEmpty() || name == QStringLiteral(".")) {
    return QStringLiteral("未命名数据集");
  }
  return name;
}

}  // namespace sfc_slam::viewer::dataset_registry
