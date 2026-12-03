#include "viewer/update_feed.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QStringList>

namespace sfc_slam::viewer {
namespace {

/// 从 assets 里挑 zip：优先名字里带 `viewer` 的，其次第一个 `.zip`。
UpdateAsset pickAsset(const QJsonArray& assets) {
  UpdateAsset fallback;
  for (const QJsonValue& value : assets) {
    const QJsonObject object = value.toObject();
    const QString name = object.value(QStringLiteral("name")).toString();
    if (!name.endsWith(QStringLiteral(".zip"), Qt::CaseInsensitive)) {
      continue;
    }
    UpdateAsset candidate;
    candidate.name = name;
    candidate.downloadUrl = object.value(QStringLiteral("browser_download_url")).toString();
    candidate.sizeBytes = static_cast<qint64>(object.value(QStringLiteral("size")).toDouble());
    if (name.contains(QStringLiteral("viewer"), Qt::CaseInsensitive)) {
      return candidate;
    }
    if (!fallback.valid()) {
      fallback = candidate;
    }
  }
  return fallback;
}

/// 拆出版本号里的数字段，非数字段直接丢掉。
QList<int> numericParts(const QString& version) {
  QList<int> parts;
  const QStringList pieces = version.split(QLatin1Char('.'), Qt::SkipEmptyParts);
  for (const QString& piece : pieces) {
    QString digits;
    for (const QChar character : piece) {
      if (!character.isDigit()) {
        break;
      }
      digits.append(character);
    }
    if (digits.isEmpty()) {
      break;
    }
    parts.append(digits.toInt());
  }
  return parts;
}

}  // namespace

QString normalizeVersion(const QString& tag) {
  QString trimmed = tag.trimmed();
  if (trimmed.startsWith(QLatin1Char('v'), Qt::CaseInsensitive)) {
    trimmed.remove(0, 1);
  }
  return trimmed;
}

int compareVersions(const QString& left, const QString& right) {
  const QList<int> leftParts = numericParts(normalizeVersion(left));
  const QList<int> rightParts = numericParts(normalizeVersion(right));
  const int count = qMax(leftParts.size(), rightParts.size());
  for (int index = 0; index < count; ++index) {
    const int leftValue = index < leftParts.size() ? leftParts.at(index) : 0;
    const int rightValue = index < rightParts.size() ? rightParts.at(index) : 0;
    if (leftValue != rightValue) {
      return leftValue > rightValue ? 1 : -1;
    }
  }
  return 0;
}

ReleaseInfo parseReleaseJson(const QByteArray& json) {
  ReleaseInfo info;
  QJsonParseError error{};
  const QJsonDocument document = QJsonDocument::fromJson(json, &error);
  if (error.error != QJsonParseError::NoError || !document.isObject()) {
    return info;
  }
  const QJsonObject root = document.object();
  // 草稿与预发布不参与自动更新：别人还没打算让所有人升。
  if (root.value(QStringLiteral("draft")).toBool() ||
      root.value(QStringLiteral("prerelease")).toBool()) {
    return info;
  }
  info.tag = root.value(QStringLiteral("tag_name")).toString();
  info.version = normalizeVersion(info.tag);
  if (info.version.isEmpty()) {
    return info;
  }
  info.title = root.value(QStringLiteral("name")).toString();
  info.notes = root.value(QStringLiteral("body")).toString();
  info.htmlUrl = root.value(QStringLiteral("html_url")).toString();
  info.publishedAt =
      QDateTime::fromString(root.value(QStringLiteral("published_at")).toString(), Qt::ISODate);
  info.asset = pickAsset(root.value(QStringLiteral("assets")).toArray());
  info.valid = true;
  return info;
}

QString plainTextNotes(const QString& markdown) {
  QStringList lines;
  const QStringList rawLines = markdown.split(QLatin1Char('\n'));
  for (QString line : rawLines) {
    line = line.trimmed();
    if (line.isEmpty()) {
      continue;
    }
    // `### 标题` → `标题`；`- 条目` / `* 条目` → `· 条目`。
    while (line.startsWith(QLatin1Char('#'))) {
      line.remove(0, 1);
    }
    line = line.trimmed();
    if (line.startsWith(QStringLiteral("- ")) || line.startsWith(QStringLiteral("* "))) {
      line = QStringLiteral("· ") + line.mid(2);
    }
    line.remove(QLatin1Char('`'));
    lines.append(line);
  }
  return lines.join(QLatin1Char('\n'));
}

}  // namespace sfc_slam::viewer
