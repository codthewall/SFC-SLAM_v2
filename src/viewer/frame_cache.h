#pragma once

/**
 * @file frame_cache.h
 * @brief 已显示过的帧的环形缓存，让「上一帧」与拖回历史帧立刻响应。
 *
 * ## 为什么需要它
 * `System` 不可回滚：`replayTo(n)` 只能重建 `System` 再空跑 n 帧，拖回第 300 帧
 * 要等二十多秒。而调试时最高频的动作恰恰是「往回退一帧看看那个点为什么丢了」。
 * 所以把**已经看过的东西**留在内存里：往回走只读缓存，SLAM 一动不动。
 *
 * ## 只缓存观测与图像，不缓存地图
 * 地图快照（`MapSnapshot`）动辄几十万点的 shared_ptr，缓存 600 份没有意义——
 * 回看历史帧时 3D 面板停留在**当前** SLAM 状态即可，这是交接 §6.3 明确接受
 * 的折中（「回放中」提示要如实写出这一点，不能让用户以为 SLAM 也退回去了）。
 *
 * ## 图像用 JPEG 存，不存 QImage
 * 640×480 的 `Format_RGB32` 是 1.2 MB，600 帧要 720 MB。同样一张 JPEG 质量 85
 * 约 40 KB，600 帧约 24 MB；解码一次几毫秒，而它只在用户点「上一帧」时发生。
 */

#include <cstddef>
#include <deque>
#include <optional>

#include <QByteArray>
#include <QImage>
#include <QString>

#include "system/system_observation.h"

namespace sfc_slam::viewer {

/// 缓存里的一帧：观测（特征点、状态、位姿）+ 压缩后的图像。
struct CachedFrame {
  std::size_t frameIndex = 0;
  double timestamp = 0.0;
  system::FrameObservation observation;
  QImage image;
};

class FrameCache final {
 public:
  /// 缓存容量（帧）。633 帧的 fr1_desk2 全部装得下；更长序列丢最旧的。
  static constexpr std::size_t kCapacity = 600;
  /// JPEG 质量。85 在 640×480 上肉眼看不出压缩痕迹，再高只涨内存。
  static constexpr int kJpegQuality = 85;

  /// 清空缓存（换数据集时必须调用：帧号在另一个数据集里没有意义）。
  void reset();

  /// 记录一帧。`frameIndex` 必须严格递增；重复帧号会覆盖尾部那一条。
  /// `image` 为空（例如读帧失败）时只存观测，`frameAt()` 返回的图是空的。
  void append(const system::FrameObservation& observation, const QImage& image);

  /// 取缓存帧；不在缓存里返回 `nullopt`（调用方据此决定走「重建 System 重放」）。
  [[nodiscard]] std::optional<CachedFrame> frameAt(std::size_t frameIndex) const;

  [[nodiscard]] bool contains(std::size_t frameIndex) const;

  /// 缓存的帧数，以及其中最旧/最新帧号（空缓存时 `firstFrameIndex()` 返回 0）。
  [[nodiscard]] std::size_t size() const { return mEntries.size(); }
  [[nodiscard]] std::size_t firstFrameIndex() const;
  [[nodiscard]] std::size_t lastFrameIndex() const;

 private:
  /// 二分定位；`contains()` 与 `frameAt()` 共用，避免为了「有没有」去解一张 JPEG。
  [[nodiscard]] std::optional<std::size_t> findIndex(std::size_t frameIndex) const;

  struct Entry {
    std::size_t frameIndex = 0;
    double timestamp = 0.0;
    system::FrameObservation observation;
    QByteArray jpeg;
  };

  std::deque<Entry> mEntries;
};

}  // namespace sfc_slam::viewer
