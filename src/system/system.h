#pragma once

/**
 * @file system.h
 * @brief 系统编排入口：串起 FrameSource → Tracking → LocalMapping。
 *
 * P0 阶段只有骨架：能构造、能查询版本、能优雅退出。真正的跟踪与建图在
 * P6 / P7 阶段接入，本类的方法签名在此阶段即为最终形态，避免后续返工。
 */

#include <string>

namespace sfc_slam::system {

/**
 * @brief SLAM 系统总入口。
 *
 * 生命周期：构造（加载配置）→ 逐帧调用 trackNext() → shutdown()。
 * 所有耗时资源（地图、优化器）由本类持有，外部只看到这一层。
 */
class System {
 public:
  /**
   * @brief 用配置文件路径构造系统。
   * @param settingsPath YAML 配置文件路径。
   * @return 构造成功返回 System 实例；配置非法时抛出带原因的异常。
   */
  explicit System(std::string settingsPath);

  ~System();

  System(const System&) = delete;
  System& operator=(const System&) = delete;

  /**
   * @brief 处理下一帧。
   * @return 还有帧可处理返回 true；数据源耗尽返回 false。
   */
  bool trackNext();

  /**
   * @brief 释放资源并写出轨迹。
   */
  void shutdown();

  /**
   * @brief 返回当前系统版本串，用于冒烟验证。
   */
  [[nodiscard]] std::string version() const;

 private:
  std::string mSettingsPath;
  bool mShutdown = false;
};

}  // namespace sfc_slam::system
