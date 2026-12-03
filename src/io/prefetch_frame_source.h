#pragma once

/**
 * @file prefetch_frame_source.h
 * @brief 后台预读包装：把一个同步帧源变成「解码与消费并行」的帧源。
 *
 * ## 为什么需要它
 * `TumRgbdSource::next()` 每帧要同步 `cv::imread` 两张 PNG，实测 24.8 ms/帧（fr2_desk，
 * 冷缓存口径，见 `docs/aegis/analysis/2026-12-03-p0-p1-baseline-and-time-sync.md`），
 * 而前端真正在做事的 extract + track 只有 42 ms。也就是说读盘期间 CPU 有近 4 成时间
 * 在等 IO，而且这段时间完全无法与其他阶段重叠。
 *
 * 预读不改变任何数值：帧的取值、顺序、时间戳与原帧源逐位一致，只是把「解码发生在
 * `next()` 调用里」改成「解码发生在调用之前」。因此它可以作为纯性能改动验收
 * （轨迹逐字节一致）。
 *
 * ## 顺序为什么必须严格 FIFO
 * R-028 要求 TUM 关联按 rgb 升序逐帧贪心，帧源给出的顺序就是关联顺序。多线程解码
 * 若不按序交付，下游看到的时间戳序列会变，轨迹随之改变——那就不是性能改动了。
 * 这里的实现是「单生产者 + 有界队列 + 单消费者」，天然按序，不需要重排逻辑。
 *
 * ## 内存上限
 * 队列长度 N 帧 × 640×480×(3+4) 字节 ≈ N × 2.1 MB。默认 N=8（≈17 MB），
 * 相对管线现有的地图与关键帧缓存可以忽略。
 *
 * ## 与线程安全的边界
 * 本类只保证「一个消费者线程调用 `next()`」；多个消费者并发取帧会打乱顺序，
 * 接口语义上也不支持。生产线程只调用被包装帧源的方法，不与消费者共享别的状态。
 */

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "io/frame_source.h"

namespace sfc_slam::io {

/**
 * @brief 用后台线程预读的帧源包装。
 *
 * 构造即启动生产线程；析构会通知线程退出并 join，保证不会有线程在对象销毁后
 * 仍访问成员。被包装帧源的所有权转移给本对象。
 */
class PrefetchFrameSource final : public FrameSource {
 public:
  /// 默认队列长度：8 帧约 17 MB，足够盖住 extract + track（≈42 ms）与一次解码（≈25 ms）的差。
  static constexpr std::size_t kDefaultCapacity = 8;

  /**
   * @brief 包装一个帧源并立即开始预读。
   * @param source 被包装的帧源，所有权转移；为空时构造失败。
   * @param capacity 队列上限（帧数），0 视为 1。
   * @throws std::invalid_argument `source` 为空。
   */
  explicit PrefetchFrameSource(std::unique_ptr<FrameSource> source,
                               std::size_t capacity = kDefaultCapacity);

  ~PrefetchFrameSource() override;

  PrefetchFrameSource(const PrefetchFrameSource&) = delete;
  PrefetchFrameSource& operator=(const PrefetchFrameSource&) = delete;
  PrefetchFrameSource(PrefetchFrameSource&&) = delete;
  PrefetchFrameSource& operator=(PrefetchFrameSource&&) = delete;

  /**
   * @brief 取下一帧（阻塞到有帧可交付）。
   * @return 下一帧；队列排空且生产者结束返回 `std::nullopt`。
   * @throws 生产线程里发生的异常（原样重抛，保留上下文，不吞掉）。
   */
  [[nodiscard]] std::optional<Frame> next() override;

  /// 队列已空且生产者结束才算取完（不允许「还有排队帧却报完成」）。
  [[nodiscard]] bool isDone() const override;

  [[nodiscard]] std::size_t size() const override;
  [[nodiscard]] std::string name() const override;

  /// 因文件读取失败被跳过的帧数（交给被包装帧源回答；不支持时返回 0）。
  [[nodiscard]] std::size_t skippedFrames() const;

 private:
  /// 队列条目：正常帧，或「生产者已结束」的终止标记。
  struct Entry {
    std::optional<Frame> frame;
  };

  void produce();
  void requestStop();

  std::unique_ptr<FrameSource> mSource;
  const std::size_t mCapacity;
  mutable std::mutex mMutex;
  std::condition_variable mConsumed;  ///< 队列腾出空位时唤醒生产者
  std::condition_variable mProduced;  ///< 有新条目或生产者结束时唤醒消费者
  std::deque<Entry> mQueue;
  bool mProducing = true;   ///< 生产者还在跑
  bool mStop = false;       ///< 要求生产者退出
  std::exception_ptr mFailure;  ///< 生产线程里捕获的异常，交给 next() 重抛
  std::thread mWorker;
};

}  // namespace sfc_slam::io
