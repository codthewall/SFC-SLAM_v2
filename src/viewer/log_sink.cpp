#include "viewer/log_sink.h"

#include <algorithm>
#include <string>
#include <vector>

#include <spdlog/sinks/base_sink.h>
#include <spdlog/spdlog.h>

namespace sfc_slam::viewer {

namespace {

/// 把 `spdlog` 的一条消息搬进 `LogStore`。
///
/// `base_sink<std::mutex>` 会帮我们把 `sink_it_` 串行化，所以这里可以直接写 store；
/// store 自己也带锁，两把锁不嵌套（sink 锁在外、store 锁在内，没有反向获取）。
class StoreSink final : public spdlog::sinks::base_sink<std::mutex> {
 public:
  explicit StoreSink(LogStore* store) : mStore(store) {}

 protected:
  void sink_it_(const spdlog::details::log_msg& message) override {
    if (mStore == nullptr) {
      return;
    }
    // 用 spdlog 的 formatter 生成与文件日志一致的一行（时间戳、等级、logger 名）。
    spdlog::memory_buf_t formatted;
    formatter_->format(message, formatted);
    std::string line(formatted.data(), formatted.size());
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
      line.pop_back();
    }
    mStore->append(toLogLevel(message.level), std::move(line));
  }

  void flush_() override {}

 private:
  static LogLevel toLogLevel(spdlog::level::level_enum level) {
    switch (level) {
      case spdlog::level::trace:
        return LogLevel::kTrace;
      case spdlog::level::debug:
        return LogLevel::kDebug;
      case spdlog::level::warn:
        return LogLevel::kWarn;
      case spdlog::level::err:
        return LogLevel::kError;
      case spdlog::level::critical:
        return LogLevel::kCritical;
      case spdlog::level::info:
      case spdlog::level::off:
      case spdlog::level::n_levels:
        return LogLevel::kInfo;
    }
    return LogLevel::kInfo;
  }

  LogStore* mStore = nullptr;
};

/// 当前挂在默认 logger 上的 sink（未挂时为空）。全局唯一，因为界面只有一个日志面板。
std::shared_ptr<StoreSink>& installedSink() {
  static std::shared_ptr<StoreSink> sink;
  return sink;
}

}  // namespace

std::shared_ptr<spdlog::sinks::sink> attachLogSink(LogStore* store) {
  if (store == nullptr) {
    return nullptr;
  }
  std::shared_ptr<StoreSink>& sink = installedSink();
  if (sink != nullptr) {
    return sink;
  }
  sink = std::make_shared<StoreSink>(store);
  spdlog::default_logger()->sinks().push_back(sink);
  return sink;
}

void detachLogSink() {
  std::shared_ptr<StoreSink>& sink = installedSink();
  if (sink == nullptr) {
    return;
  }
  std::vector<std::shared_ptr<spdlog::sinks::sink>>& sinks =
      spdlog::default_logger()->sinks();
  sinks.erase(std::remove(sinks.begin(), sinks.end(), sink), sinks.end());
  sink.reset();
}

}  // namespace sfc_slam::viewer
