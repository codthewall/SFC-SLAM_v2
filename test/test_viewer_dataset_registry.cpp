/**
 * @file test_viewer_dataset_registry.cpp
 * @brief 数据集登记表：名字推断、去重、置顶与持久化往返。
 *
 * 登记表落在 `QSettings("SFC-SLAM","viewer")` 的 `datasets` 键里。测试不去动
 * 真实用户配置：能拿到 `Entry` 的纯函数直接测，涉及 QSettings 的部分先存一份
 * 旧值、跑完再写回去。
 */
#include <gtest/gtest.h>

#include <QDir>
#include <QSettings>
#include <QStringList>

#include "viewer/dataset_registry.h"
#include "viewer_registry_fixture.h"

namespace sfc_slam::viewer {
namespace {

TEST(DatasetRegistryTest, FallsBackForEmptyPaths) {
  // 空路径不能返回空名字，否则列表里会出现一行看不见标题的记录。
  EXPECT_EQ(dataset_registry::suggestName(QString()), QStringLiteral("未命名数据集"));
}

TEST(DatasetRegistryTest, StoresAndLoadsRoundTrip) {
  test::RegistrySandbox sandbox;
  dataset_registry::add(QStringLiteral("甲"), QStringLiteral("E:/data/a"));
  dataset_registry::add(QStringLiteral("乙"), QStringLiteral("E:/data/b"));

  const QVector<dataset_registry::Entry> entries = dataset_registry::load();
  ASSERT_EQ(entries.size(), 2);
  EXPECT_EQ(entries.at(0).name, QStringLiteral("甲"));
  EXPECT_EQ(entries.at(1).path, QStringLiteral("E:/data/b"));
}

TEST(DatasetRegistryTest, AddingTheSamePathTwiceKeepsOneRow) {
  test::RegistrySandbox sandbox;
  dataset_registry::add(QStringLiteral("甲"), QStringLiteral("E:/data/a"));
  dataset_registry::add(QStringLiteral("甲改名"), QStringLiteral("E:/data/a"));

  const QVector<dataset_registry::Entry> entries = dataset_registry::load();
  ASSERT_EQ(entries.size(), 1);
  EXPECT_EQ(entries.at(0).name, QStringLiteral("甲改名"));
}

TEST(DatasetRegistryTest, TouchMovesTheEntryToTheFront) {
  test::RegistrySandbox sandbox;
  dataset_registry::add(QStringLiteral("甲"), QStringLiteral("E:/data/a"));
  dataset_registry::add(QStringLiteral("乙"), QStringLiteral("E:/data/b"));
  dataset_registry::touch(QStringLiteral("E:/data/a"));

  const QVector<dataset_registry::Entry> entries = dataset_registry::load();
  ASSERT_EQ(entries.size(), 2);
  EXPECT_EQ(entries.at(0).path, QStringLiteral("E:/data/a"));
}

TEST(DatasetRegistryTest, LoadingIgnoresMalformedLines) {
  test::RegistrySandbox sandbox;
  QSettings settings(QStringLiteral("SFC-SLAM"), QStringLiteral("viewer"));
  settings.setValue(QStringLiteral("datasets"),
                    QStringList{QStringLiteral("只有名字没有管道"),
                                QStringLiteral("|"),
                                QStringLiteral("丙|E:/data/c")});

  const QVector<dataset_registry::Entry> entries = dataset_registry::load();
  ASSERT_EQ(entries.size(), 1);
  EXPECT_EQ(entries.at(0).name, QStringLiteral("丙"));
}

TEST(DatasetRegistryTest, ReportsWhyAPathIsUnavailable) {
  const QString missing = QDir::temp().filePath(QStringLiteral("sfc_slam_no_such_dataset_dir"));
  const std::optional<QString> failure = dataset_registry::checkAvailability(missing);
  ASSERT_TRUE(failure.has_value());
  EXPECT_FALSE(failure->isEmpty());
}

}  // namespace
}  // namespace sfc_slam::viewer
