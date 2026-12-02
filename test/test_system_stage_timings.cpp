#include "system/stage_timings.h"

#include <chrono>
#include <thread>

#include <gtest/gtest.h>

namespace sfc_slam {
namespace {

using system::ScopedStageTimer;
using system::StageTimings;

constexpr double kSleptMilliseconds = 2.0;
/// 睡眠的实测耗时不会小于请求值，留出调度抖动以外的下界即可判定「计时生效」。
constexpr double kMinCountedMilliseconds = 1.0;

TEST(StageTimings, TotalIncludesEveryStage) {
  StageTimings timings;
  timings.ioMillis = 1.0;
  timings.extractMillis = 2.0;
  timings.lineMillis = 3.0;
  timings.trackMillis = 4.0;
  timings.fuseMillis = 5.0;
  timings.triangulateMillis = 6.0;
  timings.baMillis = 7.0;
  timings.cullMillis = 8.0;
  timings.loopMillis = 9.0;

  // 少算任何一段都会让「没埋点的时间」被低估，分段占比随之失真。
  EXPECT_DOUBLE_EQ(timings.totalMillis(), 45.0);
}

TEST(StageTimings, EmptyTimingsSumToZero) {
  const StageTimings timings;
  EXPECT_DOUBLE_EQ(timings.totalMillis(), 0.0);
}

TEST(StageTimings, ScopedTimerAddsElapsedToTarget) {
  double bucket = 0.5;
  {
    const ScopedStageTimer stage(bucket);
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(kSleptMilliseconds)));
  }
  EXPECT_GT(bucket, 0.5 + kMinCountedMilliseconds)
      << "累加器没有拿到这次计时的增量：" << bucket;
}

TEST(StageTimings, ScopedTimerAccumulatesAcrossScopes) {
  double bucket = 0.0;
  for (int repeat = 0; repeat < 3; ++repeat) {
    const ScopedStageTimer stage(bucket);
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(kSleptMilliseconds)));
  }
  // 三次作用域必须累加，而不是只留最后一次。
  EXPECT_GT(bucket, 3.0 * kMinCountedMilliseconds) << "累加器被覆盖成单次耗时：" << bucket;
}

}  // namespace
}  // namespace sfc_slam
