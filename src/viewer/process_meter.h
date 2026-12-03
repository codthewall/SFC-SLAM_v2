#pragma once

/**
 * @file process_meter.h
 * @brief 本进程的 CPU 占用与常驻内存读数（Win32）。
 *
 * 只做一件事：把两个 Win32 计数器读成两个可以显示的百分比/MiB 数字。
 * 不做定时、不做格式化——什么时候采、怎么显示由调用方决定。
 *
 * CPU 口径是「占满一个核 = 100%」，与任务管理器把多核加总的口径不同：
 * 设计稿里这根条只用来判断「是不是卡在算上了」，单核口径更直观，也不会因为
 * 机器核数不同而让人误判（16 核机器上 6% 到底是忙还是闲，一眼看不出来）。
 */

namespace sfc_slam::viewer {

class ProcessMeter final {
 public:
  ProcessMeter();

  /// 采一次样。首次调用只建立基线（CPU 读数保持 0），之后按两次采样的时间差算占用。
  void sample();

  /// 相对上一次采样窗口的 CPU 占用百分比（占满一个核 = 100）。
  [[nodiscard]] double cpuPercent() const { return mCpuPercent; }

  /// 进程工作集（常驻内存）大小，单位 MiB。
  [[nodiscard]] double memoryMegabytes() const { return mMemoryMegabytes; }

 private:
  bool mHasBaseline = false;
  /// 上一次采样时进程累计的 CPU 时间（内核态 + 用户态），单位 100ns。
  unsigned long long mLastCpuTime100ns = 0;
  /// 上一次采样时的墙上时间，单位 100ns（与 CPU 时间同单位，方便直接相除）。
  unsigned long long mLastWallTime100ns = 0;
  double mCpuPercent = 0.0;
  double mMemoryMegabytes = 0.0;
};

}  // namespace sfc_slam::viewer
