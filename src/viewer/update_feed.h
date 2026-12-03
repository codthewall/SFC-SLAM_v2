#pragma once
/**
 * @file update_feed.h
 * @brief 更新源的解析与版本比较：不碰网络、不碰界面，纯函数，方便直接测。
 *
 * 更新源就是一个 GitHub Release（`/repos/<owner>/<repo>/releases/latest`）。这里
 * 只回答三个问题：这次发布说的是哪个版本、变更说明是什么、要下载哪个 zip。
 */
#include <QDateTime>
#include <QString>

namespace sfc_slam::viewer {

/// Release 里带的一个附件（我们只用打包好的 zip）。
struct UpdateAsset {
  QString name;
  QString downloadUrl;
  qint64 sizeBytes = 0;
  bool valid() const { return !downloadUrl.isEmpty(); }
};

/// 一次发布。
struct ReleaseInfo {
  QString tag;                 ///< 原始 tag，例如 `v0.2.0`
  QString version;             ///< 去掉 `v` 前缀后的版本，例如 `0.2.0`
  QString title;               ///< 发布标题（可能为空）
  QString notes;               ///< 变更说明（Markdown 原文）
  QString htmlUrl;             ///< 在浏览器里打开的地址
  QDateTime publishedAt;
  UpdateAsset asset;           ///< 找到的 zip 附件；没有则为空
  bool valid = false;          ///< 解析成功且不是草稿/预发布
};

/**
 * @brief 解析 GitHub Release 的 JSON。
 *
 * 容错优先：字段缺失、`assets` 里没有 zip、`draft`/`prerelease` 为真，都返回
 * `valid == false` 而不是抛异常——调这个函数的是启动路径，不能因为别人发了个
 * 草稿就让窗口起不来。
 */
ReleaseInfo parseReleaseJson(const QByteArray& json);

/**
 * @brief 比较两个语义化版本，返回 -1 / 0 / 1。
 *
 * 只按数字段比较（`0.10.0` 大于 `0.9.0`），忽略 `v` 前缀与 `-beta` 之类的后缀，
 * 段数不同时短的补 0。够用就好：这个项目的版本号是手写的 `主.次.修订`。
 */
int compareVersions(const QString& left, const QString& right);

/// 去掉 `v`/`V` 前缀并裁掉空白。
QString normalizeVersion(const QString& tag);

/// 把 Markdown 变更说明压成纯文本：去标题井号、去列表符号、去行内强调。
/// 不用富文本渲染器，预览对话框里用等宽字体显示就够了。
QString plainTextNotes(const QString& markdown);

}  // namespace sfc_slam::viewer
