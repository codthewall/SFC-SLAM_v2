#include "io/prefetch_frame_source.h"

#include <spdlog/spdlog.h>

#include <exception>
#include <stdexcept>
#include <utility>

namespace sfc_slam::io {

PrefetchFrameSource::PrefetchFrameSource(std::unique_ptr<FrameSource> source,
                                         std::size_t capacity)
    : mSource(std::move(source)), mCapacity(capacity == 0 ? 1 : capacity) {
  if (mSource == nullptr) {
    throw std::invalid_argument("PrefetchFrameSource: 被包装的帧源为空");
  }
  spdlog::info("Prefetch: 预读线程启动（队列上限 {} 帧，源：{}）", mCapacity, mSource->name());
  mWorker = std::thread([this] { produce(); });
}

PrefetchFrameSource::~PrefetchFrameSource() {
  requestStop();
  if (mWorker.joinable()) {
    mWorker.join();
  }
}

void PrefetchFrameSource::requestStop() {
  {
    const std::lock_guard<std::mutex> lock(mMutex);
    mStop = true;
  }
  mConsumed.notify_all();
  mProduced.notify_all();
}

void PrefetchFrameSource::produce() {
  try {
    while (true) {
      {
        std::unique_lock<std::mutex> lock(mMutex);
        mConsumed.wait(lock, [this] {
          return mStop || mQueue.size() < mCapacity;
        });
        if (mStop) break;
      }
      // 解码发生在锁外：这一步是整段预读的全部意义，抱着锁读盘等于没预读。
      std::optional<Frame> frame;
      bool failed = false;
      try {
        frame = mSource->next();
      } catch (...) {
        const std::lock_guard<std::mutex> lock(mMutex);
        mFailure = std::current_exception();
        failed = true;
      }
      {
        const std::lock_guard<std::mutex> lock(mMutex);
        if (failed) {
          mProducing = false;
        } else {
          mQueue.push_back(Entry{std::move(frame)});
          if (!mQueue.back().frame.has_value()) mProducing = false;
        }
      }
      mProduced.notify_one();
      if (failed || !mProducing) break;
    }
  } catch (...) {
    // 到达这里说明锁或容器本身出了问题（如 std::bad_alloc）：同样交给消费者重抛，
    // 绝不静默退出——静默退出会让 next() 永远等下去（R-019）。
    const std::lock_guard<std::mutex> lock(mMutex);
    mFailure = std::current_exception();
    mProducing = false;
    mProduced.notify_all();
  }
}

std::optional<Frame> PrefetchFrameSource::next() {
  std::unique_lock<std::mutex> lock(mMutex);
  mProduced.wait(lock, [this] { return !mQueue.empty() || (!mProducing && mQueue.empty()); });
  if (mFailure != nullptr) {
    const std::exception_ptr failure = mFailure;
    lock.unlock();
    std::rethrow_exception(failure);
  }
  if (mQueue.empty()) {
    return std::nullopt;
  }
  std::optional<Frame> frame = std::move(mQueue.front().frame);
  mQueue.pop_front();
  lock.unlock();
  mConsumed.notify_one();
  return frame;
}

bool PrefetchFrameSource::isDone() const {
  const std::lock_guard<std::mutex> lock(mMutex);
  return mQueue.empty() && !mProducing;
}

std::size_t PrefetchFrameSource::size() const { return mSource->size(); }

std::string PrefetchFrameSource::name() const {
  return mSource->name() + "（预读）";
}

std::size_t PrefetchFrameSource::skippedFrames() const {
  // 接口上没有这个虚函数，只有具体类型有；这里按具体类型探测，未实现时返回 0。
  if (const auto* tum = dynamic_cast<const TumRgbdSource*>(mSource.get())) {
    return tum->skippedFrames();
  }
  return 0;
}

}  // namespace sfc_slam::io
