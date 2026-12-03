#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "viewer/log_store.h"

namespace sfc_slam::viewer {
namespace {

TEST(LogStore, StartsEmpty) {
  LogStore store;
  EXPECT_EQ(store.size(), 0U);
  EXPECT_EQ(store.version(), 0U);
  std::uint64_t version = 0;
  EXPECT_TRUE(store.takeSince(version).empty());
}

TEST(LogStore, TakeSinceReturnsOnlyNewEntries) {
  LogStore store;
  store.append(LogLevel::kInfo, "first");
  store.append(LogLevel::kWarn, "second");

  std::uint64_t version = 0;
  const std::vector<LogEntry> firstRead = store.takeSince(version);
  ASSERT_EQ(firstRead.size(), 2U);
  EXPECT_EQ(firstRead[0].text, "first");
  EXPECT_EQ(firstRead[0].level, LogLevel::kInfo);
  EXPECT_EQ(firstRead[1].text, "second");
  EXPECT_EQ(firstRead[1].level, LogLevel::kWarn);
  EXPECT_EQ(version, 2U);

  // 同版本再取一次应当什么都没有——界面每 16 ms 轮询，重复投递会刷屏。
  EXPECT_TRUE(store.takeSince(version).empty());

  store.append(LogLevel::kError, "third");
  const std::vector<LogEntry> secondRead = store.takeSince(version);
  ASSERT_EQ(secondRead.size(), 1U);
  EXPECT_EQ(secondRead[0].text, "third");
}

TEST(LogStore, CapacityDropsOldestButKeepsRecentReads) {
  LogStore store;
  const std::size_t total = LogStore::kCapacity + 50;
  for (std::size_t index = 0; index < total; ++index) {
    store.append(LogLevel::kInfo, "line " + std::to_string(index));
  }
  EXPECT_EQ(store.size(), LogStore::kCapacity);

  // 从 0 取：被裁掉的已经拿不到了，但**不能崩**，且必须给出仍在缓冲里的尾部。
  std::uint64_t version = 0;
  const std::vector<LogEntry> fresh = store.takeSince(version);
  ASSERT_EQ(fresh.size(), LogStore::kCapacity);
  EXPECT_EQ(fresh.back().text, "line " + std::to_string(total - 1));
  EXPECT_EQ(version, total);
}

TEST(LogStore, TakeFromMiddleAfterTrimmingIsAligned) {
  LogStore store;
  const std::size_t overflow = 10;
  for (std::size_t index = 0; index < LogStore::kCapacity + overflow; ++index) {
    store.append(LogLevel::kInfo, "line " + std::to_string(index));
  }
  // 界面读到过第 overflow 条之后的内容：那一批已经因为裁剪失效，只能从现存第一条起。
  std::uint64_t version = overflow;
  const std::vector<LogEntry> fresh = store.takeSince(version);
  ASSERT_FALSE(fresh.empty());
  EXPECT_EQ(fresh.front().text, "line " + std::to_string(overflow));
  EXPECT_EQ(fresh.size(), LogStore::kCapacity - 0U);
}

TEST(LogStore, ClearEmptiesBuffer) {
  LogStore store;
  store.append(LogLevel::kInfo, "something");
  store.clear();
  EXPECT_EQ(store.size(), 0U);
  std::uint64_t version = 0;
  EXPECT_TRUE(store.takeSince(version).empty());
}

TEST(LogStore, ConcurrentAppendsAreAllCounted) {
  LogStore store;
  constexpr int kThreads = 4;
  constexpr int kPerThread = 250;
  std::vector<std::thread> threads;
  threads.reserve(kThreads);
  for (int thread = 0; thread < kThreads; ++thread) {
    threads.emplace_back([&store, thread] {
      for (int index = 0; index < kPerThread; ++index) {
        store.append(LogLevel::kDebug, "t" + std::to_string(thread) + " #" + std::to_string(index));
      }
    });
  }
  for (std::thread& thread : threads) {
    thread.join();
  }
  EXPECT_EQ(store.size(), static_cast<std::size_t>(kThreads * kPerThread));
  EXPECT_EQ(store.version(), static_cast<std::uint64_t>(kThreads * kPerThread));
}

TEST(LogStore, LevelNamesCoverEveryLevel) {
  EXPECT_STREQ(logLevelName(LogLevel::kTrace), "trace");
  EXPECT_STREQ(logLevelName(LogLevel::kDebug), "debug");
  EXPECT_STREQ(logLevelName(LogLevel::kInfo), "info");
  EXPECT_STREQ(logLevelName(LogLevel::kWarn), "warn");
  EXPECT_STREQ(logLevelName(LogLevel::kError), "error");
  EXPECT_STREQ(logLevelName(LogLevel::kCritical), "critical");
}

}  // namespace
}  // namespace sfc_slam::viewer
