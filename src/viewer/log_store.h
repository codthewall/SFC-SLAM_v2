#pragma once

/**
 * @file log_store.h
 * @brief 线程安全的环形日志缓冲：把 `spdlog` 的输出攒起来给界面看。
 *
 * ## 为什么不是直接写 `QPlainTextEdit`
 * `spdlog` 的调用方分散在 SLAM 线程、后台 BA 线程、稠密重建线程与 UI 线程。
 * 从其中任何一个线程直接碰 Qt 控件都是未定义行为。所以这里只做「存 + 取」：
 * 写方任何线程都可以 `append()`，读方在 UI 线程按版本号增量取走。
 *
 * ## 为什么在这里再过滤一次等级
 * `spdlog` 的 `set_level` 是全局开关，System 在初始化时会把它设成 `info`。
 * 调试器需要「debug 细节平时不刷屏，但排查时能看见」，所以 sink 端不设阈值，
 * 缓冲照收；界面侧的等级过滤是**显示**过滤，不改变全局日志级别。
 */

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace sfc_slam::viewer {

/// 日志等级。数值与 `spdlog::level::level_enum` 对齐，避免两套枚举互转时出错。
enum class LogLevel : int { kTrace = 0, kDebug = 1, kInfo = 2, kWarn = 3, kError = 4, kCritical = 5 };

/// 缓冲里的一条日志。
struct LogEntry {
  LogLevel level = LogLevel::kInfo;
  /// 完整一行（`spdlog` 已带时间戳与来源），末尾无换行。
  std::string text;
};

class LogStore final {
 public:
  /// 缓冲上限。一条日志几十字节，2000 条不到 100 KB；再长就该靠文件日志了。
  static constexpr std::size_t kCapacity = 2000;

  LogStore() = default;
  LogStore(const LogStore&) = delete;
  LogStore& operator=(const LogStore&) = delete;

  /// 追加一条。任意线程可调用。
  void append(LogLevel level, std::string text);

  /// 取回版本号 `version` 之后的新条目，并把 `version` 推进到当前版本。
  /// 这里**不**按等级过滤：过滤是显示层的事（面板自己留一份条目，改过滤时重排），
  /// 过滤放在这里会让「把等级调低」看不到之前被滤掉的行。
  std::vector<LogEntry> takeSince(std::uint64_t& version) const;

  /// 当前版本号（每追加一条 +1）。UI 用它判断「有没有新东西」。
  [[nodiscard]] std::uint64_t version() const;
  [[nodiscard]] std::size_t size() const;
  void clear();

 private:
  mutable std::mutex mMutex;
  std::deque<LogEntry> mEntries;
  std::uint64_t mVersion = 0;
};

[[nodiscard]] const char* logLevelName(LogLevel level);

}  // namespace sfc_slam::viewer
