#include "viewer/log_store.h"

#include <utility>

namespace sfc_slam::viewer {

void LogStore::append(LogLevel level, std::string text) {
  const std::lock_guard<std::mutex> lock(mMutex);
  mEntries.push_back(LogEntry{level, std::move(text)});
  ++mVersion;
  while (mEntries.size() > kCapacity) {
    mEntries.pop_front();
  }
}

std::vector<LogEntry> LogStore::takeSince(std::uint64_t& version) const {
  const std::lock_guard<std::mutex> lock(mMutex);
  std::vector<LogEntry> fresh;
  if (version >= mVersion) {
    version = mVersion;
    return fresh;
  }

  // 版本号等于「累计追加条数」，因此「版本 v 之后」对应下标 v - 已经丢掉的条数。
  // 缓冲被裁剪过时这个偏移会失效，所以按尾部对齐来定位：最新的一条下标必是 size-1。
  const std::uint64_t dropped = mVersion > mEntries.size() ? mVersion - mEntries.size() : 0;
  const std::uint64_t start = version < dropped ? 0 : version - dropped;
  fresh.reserve(static_cast<std::size_t>(mEntries.size() - start));
  for (std::uint64_t index = start; index < mEntries.size(); ++index) {
    fresh.push_back(mEntries[static_cast<std::size_t>(index)]);
  }
  version = mVersion;
  return fresh;
}

std::uint64_t LogStore::version() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mVersion;
}

std::size_t LogStore::size() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mEntries.size();
}

void LogStore::clear() {
  const std::lock_guard<std::mutex> lock(mMutex);
  mEntries.clear();
}

const char* logLevelName(LogLevel level) {
  switch (level) {
    case LogLevel::kTrace:
      return "trace";
    case LogLevel::kDebug:
      return "debug";
    case LogLevel::kInfo:
      return "info";
    case LogLevel::kWarn:
      return "warn";
    case LogLevel::kError:
      return "error";
    case LogLevel::kCritical:
      return "critical";
  }
  return "info";
}

}  // namespace sfc_slam::viewer
