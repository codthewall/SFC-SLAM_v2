#include "system/system.h"

#include <spdlog/spdlog.h>

#include <stdexcept>
#include <utility>

namespace sfc_slam::system {

namespace {
constexpr const char* kVersion = "0.1.0";
}  // namespace

System::System(std::string settingsPath) : mSettingsPath(std::move(settingsPath)) {
  if (mSettingsPath.empty()) {
    throw std::invalid_argument("System: 配置路径不能为空");
  }
  spdlog::info("SFC-SLAM_v2 {} 初始化，配置：{}", kVersion, mSettingsPath);
}

System::~System() {
  if (!mShutdown) {
    spdlog::warn("System 未显式 shutdown 即析构，资源按默认顺序释放");
  }
}

bool System::trackNext() {
  // P0 阶段：数据源尚未接入，直接判定为耗尽。
  return false;
}

void System::shutdown() {
  if (mShutdown) {
    return;
  }
  mShutdown = true;
  spdlog::info("SFC-SLAM_v2 已关闭");
}

std::string System::version() const {
  return kVersion;
}

}  // namespace sfc_slam::system
