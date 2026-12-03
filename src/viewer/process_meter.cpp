#include "viewer/process_meter.h"

// WIN32_LEAN_AND_MEAN / NOMINMAX 必须在 windows.h 之前定义：Qt 头会间接拉进
// windows.h，一旦先被拉过这两个宏就失效，`min`/`max` 宏会污染整个编译单元。
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef PSAPI_VERSION
// psapi.h 默认导出 K32* 系列；显式指定 2 才能拿到 64 位下的进程内存计数结构。
#define PSAPI_VERSION 2
#endif

#include <windows.h>

#include <psapi.h>

namespace sfc_slam::viewer {

namespace {

/// FILETIME（1601 起的 100ns 计数）拼成 64 位整数。
[[nodiscard]] unsigned long long toHundredNanoseconds(const FILETIME& fileTime) {
  ULARGE_INTEGER value;
  value.LowPart = fileTime.dwLowDateTime;
  value.HighPart = fileTime.dwHighDateTime;
  return value.QuadPart;
}

}  // namespace

ProcessMeter::ProcessMeter() = default;

void ProcessMeter::sample() {
  const HANDLE process = GetCurrentProcess();

  // 内存：拿不到就显示「—」，不抛不崩——资源读数失败不该影响调试工具本身。
  PROCESS_MEMORY_COUNTERS_EX memory = {};
  memory.cb = sizeof(memory);
  if (GetProcessMemoryInfo(process, reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory),
                           sizeof(memory)) != 0) {
    mMemoryMegabytes = static_cast<double>(memory.WorkingSetSize) / (1024.0 * 1024.0);
  }

  FILETIME creationTime = {};
  FILETIME exitTime = {};
  FILETIME kernelTime = {};
  FILETIME userTime = {};
  if (GetProcessTimes(process, &creationTime, &exitTime, &kernelTime, &userTime) == 0) {
    return;
  }

  const unsigned long long cpuTime100ns =
      toHundredNanoseconds(kernelTime) + toHundredNanoseconds(userTime);
  const unsigned long long wallTime100ns = GetTickCount64() * 10000ULL;

  if (!mHasBaseline || wallTime100ns <= mLastWallTime100ns) {
    mLastCpuTime100ns = cpuTime100ns;
    mLastWallTime100ns = wallTime100ns;
    mHasBaseline = true;
    return;
  }

  const unsigned long long cpuDelta = cpuTime100ns - mLastCpuTime100ns;
  const unsigned long long wallDelta = wallTime100ns - mLastWallTime100ns;
  mCpuPercent = 100.0 * static_cast<double>(cpuDelta) / static_cast<double>(wallDelta);

  mLastCpuTime100ns = cpuTime100ns;
  mLastWallTime100ns = wallTime100ns;
}

}  // namespace sfc_slam::viewer
