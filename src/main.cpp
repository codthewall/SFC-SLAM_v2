#include <spdlog/spdlog.h>

#include <exception>

#include "system/system.h"

int main(int argc, char** argv) {
  if (argc < 2) {
    spdlog::error("用法：sfc_slam_run <settings.yaml>");
    return 1;
  }

  try {
    sfc_slam::system::System slam{argv[1]};
    spdlog::info("系统版本 {}", slam.version());

    while (slam.trackNext()) {
      // P6 阶段在此推进逐帧跟踪。
    }

    slam.shutdown();
    return 0;
  } catch (const std::exception& e) {
    spdlog::error("运行失败：{}", e.what());
    return 1;
  }
}
