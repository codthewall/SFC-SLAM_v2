#pragma once
/**
 * @file viewer_registry_fixture.h
 * @brief 数据集登记表的测试隔离。
 *
 * 登记表落在 `QSettings("SFC-SLAM","viewer")` 的 `datasets` 键里，那是真实用户
 * 配置。测试不能把它写坏：构造时先备份并清空，析构时原样写回。
 */
#include <QSettings>
#include <QString>
#include <QVariant>

namespace sfc_slam::test {

class RegistrySandbox {
 public:
  RegistrySandbox() : mSettings(QStringLiteral("SFC-SLAM"), QStringLiteral("viewer")) {
    mHadBackup = mSettings.contains(QStringLiteral("datasets"));
    mBackup = mSettings.value(QStringLiteral("datasets"));
    mSettings.remove(QStringLiteral("datasets"));
  }

  RegistrySandbox(const RegistrySandbox&) = delete;
  RegistrySandbox& operator=(const RegistrySandbox&) = delete;

  ~RegistrySandbox() {
    if (mHadBackup) {
      mSettings.setValue(QStringLiteral("datasets"), mBackup);
    } else {
      mSettings.remove(QStringLiteral("datasets"));
    }
  }

 private:
  QSettings mSettings;
  QVariant mBackup;
  bool mHadBackup = false;
};

}  // namespace sfc_slam::test
