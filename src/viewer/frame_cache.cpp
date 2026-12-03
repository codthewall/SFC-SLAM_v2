#include "viewer/frame_cache.h"

#include <QBuffer>
#include <QImageWriter>

#include <utility>

#include <cstdio>

namespace sfc_slam::viewer {

namespace {

/// 把一帧图像压成 JPEG；JPEG 不可用时退回 PNG（Qt6 的 PNG 编解码内建，不依赖插件）。
/// 在 UI 线程执行：640×480 压一次约 2–4 ms，按 23 Hz 计算约占单帧预算的 10%，
/// 而换来的是「上一帧」零等待——这笔账划算。图像为空时返回空字节数组。
QByteArray encodeImage(const QImage& image) {
  if (image.isNull()) {
    return {};
  }
  const std::pair<const char*, int> attempts[] = {
      {"jpeg", FrameCache::kJpegQuality},  // 首选：600 帧约 24 MB
      {"png", -1},                         // 兜底：内建编解码，无插件也能跑（约 150 KB/帧）
  };
  for (const auto& attempt : attempts) {
    QByteArray bytes;
    QBuffer buffer(&bytes);
    if (!buffer.open(QIODevice::WriteOnly)) {
      continue;
    }
    QImageWriter writer(&buffer, attempt.first);
    if (attempt.second > 0) {
      writer.setQuality(attempt.second);
    }
    if (writer.write(image) && !bytes.isEmpty()) {
      return bytes;
    }
    // 只在 JPEG 失败时提示一次：测试进程里没有 Qt 插件路径，JPEG 插件加载不到，
    // 这时静默退回 PNG，不打扰用户；但记一行，免得以后误以为压缩没生效。
    std::fprintf(stderr, "[frame_cache] %s encode failed (%s), falling back\n", attempt.first,
                 qPrintable(writer.errorString()));
  }
  return {};
}

}  // namespace

void FrameCache::reset() { mEntries.clear(); }

void FrameCache::append(const system::FrameObservation& observation, const QImage& image) {
  const std::size_t frameIndex = observation.frameIndex;
  // 同一帧被再次发布时（例如换数据集后重放又从 0 开始、或稠密快照让同一帧二次进入），
  // 直接替换尾部那条，避免缓存里出现两个同号帧让 frameAt() 的二分查找失效。
  if (!mEntries.empty() && mEntries.back().frameIndex >= frameIndex) {
    if (mEntries.back().frameIndex == frameIndex) {
      mEntries.pop_back();
    } else {
      // 帧号倒退说明换了数据集或重放了，旧内容全部作废。
      mEntries.clear();
    }
  }

  Entry entry;
  entry.frameIndex = frameIndex;
  entry.timestamp = observation.timestamp;
  entry.observation = observation;
  entry.jpeg = encodeImage(image);
  mEntries.push_back(std::move(entry));

  while (mEntries.size() > kCapacity) {
    mEntries.pop_front();
  }
}

std::optional<std::size_t> FrameCache::findIndex(std::size_t frameIndex) const {
  // 帧号严格递增，可以二分；缓存最多 600 条，即使线性也只是 600 次比较，
  // 但二分写起来同样简单，就没有理由留一个 O(n) 的热点。
  std::size_t low = 0;
  std::size_t high = mEntries.size();
  while (low < high) {
    const std::size_t middle = low + (high - low) / 2;
    if (mEntries[middle].frameIndex == frameIndex) {
      return middle;
    }
    if (mEntries[middle].frameIndex < frameIndex) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  return std::nullopt;
}

std::optional<CachedFrame> FrameCache::frameAt(std::size_t frameIndex) const {
  const std::optional<std::size_t> position = findIndex(frameIndex);
  if (!position.has_value()) {
    return std::nullopt;
  }
  const Entry& entry = mEntries[*position];
  CachedFrame cached;
  cached.frameIndex = entry.frameIndex;
  cached.timestamp = entry.timestamp;
  cached.observation = entry.observation;
  cached.image = QImage::fromData(entry.jpeg, "jpeg");
  return cached;
}

bool FrameCache::contains(std::size_t frameIndex) const { return findIndex(frameIndex).has_value(); }

std::size_t FrameCache::firstFrameIndex() const {
  return mEntries.empty() ? 0 : mEntries.front().frameIndex;
}

std::size_t FrameCache::lastFrameIndex() const {
  return mEntries.empty() ? 0 : mEntries.back().frameIndex;
}

}  // namespace sfc_slam::viewer
