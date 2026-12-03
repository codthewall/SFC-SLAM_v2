/**
 * @file test_viewer_dialogs.cpp
 * @brief 参数对话框与选择数据集对话框的结构性验证。
 *
 * 这里不截图、不点鼠标：截图在无头环境里不可靠（前台有别的窗口时抓到的
 * 是桌面），而对话框真正的契约是「字段对不对、只读有没有生效、不可用的行
 * 能不能被确认」。这些都能在进程内断言。
 */
#include <gtest/gtest.h>

#include <QTemporaryDir>
#include <QDir>
#include <QFile>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QTabWidget>
#include <QTextStream>
#include <QWidget>
#include <QLayout>


#include "io/settings.h"
#include "viewer/dataset_dialog.h"
#include "viewer/dataset_registry.h"
#include "viewer/parameter_dialog.h"
#include "viewer/viewer_paths.h"
#include "viewer_registry_fixture.h"

namespace sfc_slam::viewer {
namespace {

/// 需要看界面对不对时，`SFC_VIEWER_DIALOG_SHOTS=<目录>` 跑一次测试就能拿到
/// 两张 PNG：`QWidget::grab()` 自绘到 pixmap，不依赖屏幕、不抢前台窗口。
/// 截图用：优先读仓库里那份真实配置（fx 458.654 之类），读不到就退回默认值。
/// 断言不看具体数值，所以两种来源都能跑；但人看截图时全 0 的参数没有参考价值。
io::Settings demoOrDefaultSettings() {
  const QString path = defaultSettingsPath();
  if (!path.isEmpty() && QFile::exists(path)) {
    const io::SettingsResult loaded = io::loadSettings(path.toStdString());
    if (const auto* settings = std::get_if<io::Settings>(&loaded)) {
      return *settings;
    }
  }
  return io::Settings{};
}

void dumpShotIfRequested(QWidget& widget, const QString& fileName) {  const QString directory = qEnvironmentVariable("SFC_VIEWER_DIALOG_SHOTS");
  if (directory.isEmpty()) {
    return;
  }
  widget.ensurePolished();
  if (widget.layout() != nullptr) {
    widget.layout()->activate();
  }
  QDir().mkpath(directory);
  widget.grab().save(QDir(directory).filePath(fileName));
}

/// 造一个最小的可用 TUM 数据集目录：`TumDataset::open` 只认这几个文件。
QString makeFakeDataset(const QTemporaryDir& directory) {  const QString root = QDir(directory.path()).filePath(QStringLiteral("fr1_fake"));
  QDir().mkpath(root);
  const auto writeLines = [](const QString& path, const QStringList& lines) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
      return;
    }
    QTextStream stream(&file);
    for (const QString& line : lines) {
      stream << line << '\n';
    }
  };
  writeLines(QDir(root).filePath(QStringLiteral("rgb.txt")),
             {QStringLiteral("# timestamp filename"),
              QStringLiteral("1305031102.175  rgb/1305031102.175.png")});
  writeLines(QDir(root).filePath(QStringLiteral("depth.txt")),
             {QStringLiteral("# timestamp filename"),
              QStringLiteral("1305031102.160  depth/1305031102.160.png")});
  writeLines(QDir(root).filePath(QStringLiteral("associations.txt")), {});
  QDir().mkpath(QDir(root).filePath(QStringLiteral("rgb")));
  QDir().mkpath(QDir(root).filePath(QStringLiteral("depth")));
  return root;
}

TEST(ParameterDialogTest, ShowsEveryTabFromTheDesign) {
  const io::Settings settings = demoOrDefaultSettings();
  ParameterDialog dialog(settings);

  const QTabWidget* tabs = dialog.findChild<QTabWidget*>();
  ASSERT_NE(tabs, nullptr);
  ASSERT_EQ(tabs->count(), 4);
  EXPECT_EQ(tabs->tabText(0), QStringLiteral("相机内参"));
  EXPECT_EQ(tabs->tabText(1), QStringLiteral("特征提取"));
  EXPECT_EQ(tabs->tabText(2), QStringLiteral("跟踪与匹配"));
  EXPECT_EQ(tabs->tabText(3), QStringLiteral("后端优化"));
  dumpShotIfRequested(dialog, QStringLiteral("dialog_parameters.png"));
}

TEST(ParameterDialogTest, KeepsTheSettingsItWasGiven) {
  io::Settings settings;
  settings.orbExtractor.nFeatures = 1234;
  ParameterDialog dialog(settings);
  EXPECT_EQ(dialog.settings().orbExtractor.nFeatures, 1234U);
}

TEST(ParameterDialogTest, EveryValueIsReadOnly) {
  // 只读是这一版的全部承诺：能看、能复制，改不了。
  const io::Settings settings;
  ParameterDialog dialog(settings);
  const QList<QLineEdit*> edits = dialog.findChildren<QLineEdit*>();
  ASSERT_FALSE(edits.isEmpty());
  for (const QLineEdit* edit : edits) {
    EXPECT_TRUE(edit->isReadOnly()) << edit->text().toStdString();
  }
}

TEST(ParameterDialogTest, PrintsIntrinsicsFromSettings) {
  io::Settings settings;
  settings.camera.intrinsics.fx = 458.654;
  settings.camera.intrinsics.cx = 367.215;
  ParameterDialog dialog(settings);

  bool sawFx = false;
  bool sawCx = false;
  for (const QLineEdit* edit : dialog.findChildren<QLineEdit*>()) {
    sawFx = sawFx || edit->text() == QStringLiteral("458.654");
    sawCx = sawCx || edit->text() == QStringLiteral("367.215");
  }
  EXPECT_TRUE(sawFx);
  EXPECT_TRUE(sawCx);
}

TEST(DatasetDialogTest, ListsInjectedEntriesWithAvailabilityBadges) {
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString usable = makeFakeDataset(temporary);
  const QString missing = QDir(temporary.path()).filePath(QStringLiteral("does_not_exist"));

  DatasetDialog dialog(usable, {dataset_registry::Entry{QStringLiteral("可用项"), usable},
                                dataset_registry::Entry{QStringLiteral("丢失项"), missing}});

  const QListWidget* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  ASSERT_EQ(list->count(), 2);
  EXPECT_EQ(list->item(0)->data(Qt::UserRole).toString(), usable);
  EXPECT_EQ(list->item(1)->data(Qt::UserRole).toString(), missing);
  dumpShotIfRequested(dialog, QStringLiteral("dialog_datasets.png"));
}

TEST(DatasetDialogTest, ConfirmIsDisabledForAnUnavailableSelection) {
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString missing = QDir(temporary.path()).filePath(QStringLiteral("does_not_exist"));

  DatasetDialog dialog(QString(), {dataset_registry::Entry{QStringLiteral("丢失项"), missing}});
  auto* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  list->setCurrentRow(0);

  QPushButton* confirm = nullptr;
  for (QPushButton* button : dialog.findChildren<QPushButton*>()) {
    if (button->text() == QStringLiteral("确认选择")) {
      confirm = button;
    }
  }
  ASSERT_NE(confirm, nullptr);
  EXPECT_FALSE(confirm->isEnabled());
  // 取消永远可用：用户得有条退路。
  bool sawCancel = false;
  for (const QPushButton* button : dialog.findChildren<QPushButton*>()) {
    sawCancel = sawCancel || button->text() == QStringLiteral("取消");
  }
  EXPECT_TRUE(sawCancel);
}

TEST(DatasetDialogTest, SelectionSurvivesRecheckWhenThePathIsStillThere) {
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString usable = makeFakeDataset(temporary);

  DatasetDialog dialog(usable, {dataset_registry::Entry{QStringLiteral("可用项"), usable}});
  auto* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  list->setCurrentRow(0);

  QPushButton* recheck = nullptr;
  for (QPushButton* button : dialog.findChildren<QPushButton*>()) {
    if (button->text() == QStringLiteral("重新检查")) {
      recheck = button;
    }
  }
  ASSERT_NE(recheck, nullptr);
  recheck->click();

  ASSERT_EQ(list->count(), 1);
  EXPECT_EQ(list->item(0)->data(Qt::UserRole).toString(), usable);
}

TEST(DatasetDialogTest, SelectedRowIsMarkedForStyling) {
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString first = makeFakeDataset(temporary);
  const QString second = QDir(temporary.path()).filePath(QStringLiteral("second"));
  QDir().mkpath(second);
  dataset_registry::add(QStringLiteral("第二"), second);

  DatasetDialog dialog(QString(), {dataset_registry::Entry{QStringLiteral("第一"), first},
                                   dataset_registry::Entry{QStringLiteral("第二"), second}});
  auto* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  ASSERT_EQ(list->count(), 2);

  list->setCurrentRow(1);
  // 行控件靠 [selected="true"] 上色，所以属性必须跟着选中行走。
  EXPECT_FALSE(list->itemWidget(list->item(0))->property("selected").toBool());
  EXPECT_TRUE(list->itemWidget(list->item(1))->property("selected").toBool());

  list->setCurrentRow(0);
  EXPECT_TRUE(list->itemWidget(list->item(0))->property("selected").toBool());
  EXPECT_FALSE(list->itemWidget(list->item(1))->property("selected").toBool());
}

TEST(DatasetDialogTest, CurrentDatasetCarriesACurrentBadge) {
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString running = makeFakeDataset(temporary);
  const QString other = QDir(temporary.path()).filePath(QStringLiteral("other"));
  QDir().mkpath(other);

  DatasetDialog dialog(running, {dataset_registry::Entry{QStringLiteral("跑着的"), running},
                                 dataset_registry::Entry{QStringLiteral("别的"), other}});
  auto* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  ASSERT_EQ(list->count(), 2);

  // 一行可以有多个徽章：可用/不可用 + 「当前」。所以收集成集合再断言。
  const auto badgesOf = [&](int row) {
    QStringList badges;
    for (const QLabel* label : list->itemWidget(list->item(row))->findChildren<QLabel*>()) {
      if (label->property("badge").isValid()) {
        badges.append(label->property("badge").toString());
      }
    }
    return badges;
  };
  EXPECT_TRUE(badgesOf(0).contains(QStringLiteral("current")));
  EXPECT_TRUE(badgesOf(0).contains(QStringLiteral("true")));
  // 第二行是空目录：可用性徽章是「不可用」，但绝不该挂「当前」。
  EXPECT_FALSE(badgesOf(1).contains(QStringLiteral("current")));
  EXPECT_TRUE(badgesOf(1).contains(QStringLiteral("error")));
}

TEST(DatasetDialogTest, RemoveButtonDropsTheSelectedRowFromTheRegistry) {
  test::RegistrySandbox sandbox;
  QTemporaryDir temporary;
  ASSERT_TRUE(temporary.isValid());
  const QString keep = makeFakeDataset(temporary);
  const QString drop = QDir(temporary.path()).filePath(QStringLiteral("drop_me"));
  QDir().mkpath(drop);
  dataset_registry::add(QStringLiteral("留着"), keep);
  dataset_registry::add(QStringLiteral("要删"), drop);

  DatasetDialog dialog(QString(), {dataset_registry::Entry{QStringLiteral("留着"), keep},
                                   dataset_registry::Entry{QStringLiteral("要删"), drop}});
  auto* list = dialog.findChild<QListWidget*>(QStringLiteral("DatasetList"));
  ASSERT_NE(list, nullptr);
  ASSERT_EQ(list->count(), 2);
  list->setCurrentRow(1);

  QPushButton* remove = nullptr;
  for (QPushButton* button : dialog.findChildren<QPushButton*>()) {
    if (button->text() == QStringLiteral("删除")) {
      remove = button;
    }
  }
  ASSERT_NE(remove, nullptr);
  EXPECT_TRUE(remove->isEnabled());
  remove->click();

  ASSERT_EQ(list->count(), 1);
  EXPECT_EQ(list->item(0)->data(Qt::UserRole).toString(), keep);

  // 登记表也要少一行，否则关掉对话框再打开它又回来了。
  const QVector<dataset_registry::Entry> persisted = dataset_registry::load();
  ASSERT_EQ(persisted.size(), 1);
  EXPECT_EQ(persisted.at(0).path, keep);
  // 磁盘上的目录当然还在：删除只动登记表。
  EXPECT_TRUE(QDir(drop).exists());
}

}  // namespace
}  // namespace sfc_slam::viewer
