#include <cstddef>

#include <gtest/gtest.h>

#include <QImage>

#include "system/system_observation.h"
#include "viewer/frame_cache.h"

namespace sfc_slam::viewer {
namespace {

/// 造一条最小可用的观测：只填缓存真正会读的字段。
/// 其余字段留默认值——缓存不做任何几何计算，填多了反而掩盖「哪个字段被读过」。
system::FrameObservation makeObservation(std::size_t frameIndex, double timestamp) {
  system::FrameObservation observation;
  observation.frameIndex = frameIndex;
  observation.timestamp = timestamp;
  observation.detectedFeatures = 42;
  observation.inlierCount = 7;
  observation.mapPointsTotal = 1000 + frameIndex;
  return observation;
}

/// 造一张纯色图：写缓存再读回来时用它验证图像确实往返了。
QImage makeImage(int width, int height, QRgb color) {
  QImage image(width, height, QImage::Format_RGB32);
  image.fill(color);
  return image;
}

TEST(FrameCache, EmptyCacheReportsNothing) {
  const FrameCache cache;
  EXPECT_EQ(cache.size(), 0U);
  EXPECT_FALSE(cache.contains(0));
  EXPECT_FALSE(cache.frameAt(0).has_value());
}

TEST(FrameCache, AppendThenLookupReturnsSameFrame) {
  FrameCache cache;
  cache.append(makeObservation(3, 1305031102.5), makeImage(8, 6, qRgb(10, 20, 30)));

  EXPECT_TRUE(cache.contains(3));
  EXPECT_EQ(cache.size(), 1U);
  EXPECT_EQ(cache.firstFrameIndex(), 3U);
  EXPECT_EQ(cache.lastFrameIndex(), 3U);

  const std::optional<CachedFrame> cached = cache.frameAt(3);
  ASSERT_TRUE(cached.has_value());
  EXPECT_EQ(cached->frameIndex, 3U);
  EXPECT_DOUBLE_EQ(cached->timestamp, 1305031102.5);
  EXPECT_EQ(cached->observation.detectedFeatures, 42U);
  EXPECT_EQ(cached->observation.mapPointsTotal, 1003U);
  ASSERT_FALSE(cached->image.isNull());
  EXPECT_EQ(cached->image.width(), 8);
  EXPECT_EQ(cached->image.height(), 6);
}

TEST(FrameCache, ImageSurvivesCompressionRoundTrip) {
  FrameCache cache;
  const QImage source = makeImage(32, 24, qRgb(200, 80, 40));
  cache.append(makeObservation(0, 1.0), source);

  const std::optional<CachedFrame> cached = cache.frameAt(0);
  ASSERT_TRUE(cached.has_value());
  ASSERT_FALSE(cached->image.isNull());
  // JPEG 是有损的：不逐像素比相等，只要求「还是同一个颜色」——
  // 缓存是给人看的，差三五个色阶无所谓；但整体偏色（例如 BGR/RGB 搞反）必须能被抓到。
  const QRgb center = cached->image.pixel(16, 12);
  EXPECT_NEAR(static_cast<int>(qRed(center)), 200, 8);
  EXPECT_NEAR(static_cast<int>(qGreen(center)), 80, 8);
  EXPECT_NEAR(static_cast<int>(qBlue(center)), 40, 8);
}

TEST(FrameCache, MissingFrameIsReportedNotGuessed) {
  FrameCache cache;
  cache.append(makeObservation(10, 1.0), makeImage(4, 4, qRgb(1, 2, 3)));
  cache.append(makeObservation(11, 1.1), makeImage(4, 4, qRgb(1, 2, 3)));

  EXPECT_FALSE(cache.contains(9));
  EXPECT_FALSE(cache.contains(12));
  EXPECT_FALSE(cache.frameAt(9).has_value());
  EXPECT_FALSE(cache.frameAt(12).has_value());
}

TEST(FrameCache, EvictsOldestBeyondCapacity) {
  FrameCache cache;
  const std::size_t total = FrameCache::kCapacity + 100;
  for (std::size_t index = 0; index < total; ++index) {
    cache.append(makeObservation(index, static_cast<double>(index)), QImage());
  }

  EXPECT_EQ(cache.size(), FrameCache::kCapacity);
  EXPECT_FALSE(cache.contains(0));
  EXPECT_FALSE(cache.contains(99));
  EXPECT_TRUE(cache.contains(100));
  EXPECT_TRUE(cache.contains(total - 1));
  EXPECT_EQ(cache.firstFrameIndex(), 100U);
  EXPECT_EQ(cache.lastFrameIndex(), total - 1);
}

TEST(FrameCache, RepublishingSameFrameReplacesIt) {
  FrameCache cache;
  cache.append(makeObservation(5, 1.0), QImage());
  cache.append(makeObservation(5, 2.0), QImage());

  EXPECT_EQ(cache.size(), 1U);
  const std::optional<CachedFrame> cached = cache.frameAt(5);
  ASSERT_TRUE(cached.has_value());
  EXPECT_DOUBLE_EQ(cached->timestamp, 2.0);
}

TEST(FrameCache, FrameIndexGoingBackwardsClearsStaleEntries) {
  FrameCache cache;
  for (std::size_t index = 0; index < 10; ++index) {
    cache.append(makeObservation(index, static_cast<double>(index)), QImage());
  }
  // 换了数据集（或重放到更早的帧）时帧号会倒退：旧内容必须整体作废，
  // 否则「第 3 帧」会取到上一个数据集的第 3 帧。
  cache.append(makeObservation(0, 99.0), QImage());

  EXPECT_EQ(cache.size(), 1U);
  EXPECT_EQ(cache.firstFrameIndex(), 0U);
  const std::optional<CachedFrame> cached = cache.frameAt(0);
  ASSERT_TRUE(cached.has_value());
  EXPECT_DOUBLE_EQ(cached->timestamp, 99.0);
}

TEST(FrameCache, ResetClearsEverything) {
  FrameCache cache;
  cache.append(makeObservation(0, 1.0), QImage());
  cache.reset();

  EXPECT_EQ(cache.size(), 0U);
  EXPECT_FALSE(cache.contains(0));
  EXPECT_EQ(cache.firstFrameIndex(), 0U);
  EXPECT_EQ(cache.lastFrameIndex(), 0U);
}

}  // namespace
}  // namespace sfc_slam::viewer
