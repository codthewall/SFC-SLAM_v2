/**
 * @file test_line_extractor.cpp
 * @brief LineExtractor 的行为与边界测试。
 *
 * 合成图上的可判定事实：画一条已知端点、已知角度的白线，检查提取结果的位置、
 * 长度与方向是否对得上。这里不追求「LSD 的精度有多高」（那是 OpenCV 的事），
 * 只盯住本模块自己负责的四件事：
 *  1. `enabled == false` 时必须零开销返回空（关掉的通道不能有副作用）；
 *  2. 短于 `minLengthPixels` 的线段被丢；
 *  3. `maxSegments` 真的截断；
 *  4. 端点必须能去畸变，落在有效域外的整条线段被丢。
 */

#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "camera/pinhole_rgbd_camera.h"
#include "features/line_extractor.h"

namespace sfc_slam {
namespace {

using camera::CameraIntrinsics;
using camera::PinholeRgbdCamera;
using features::LineExtractor;
using features::LineExtractorConfig;

constexpr int kWidth = 640;
constexpr int kHeight = 480;

/// 无畸变的「理想」相机：640x480、f=500、主点居中。
CameraIntrinsics idealIntrinsics() {
  CameraIntrinsics intrinsics;
  intrinsics.fx = 500.0;
  intrinsics.fy = 500.0;
  intrinsics.cx = 319.5;
  intrinsics.cy = 239.5;
  intrinsics.width = kWidth;
  intrinsics.height = kHeight;
  return intrinsics;
}

/**
 * @brief 强径向畸变相机：k2 为大负值时去畸变有效域明显小于图像。
 *
 * 取 TUM fr1 的 k1 = -0.283、k2 = -0.9531 这一组（正是 PinholeRgbdCamera 文档里
 * 举的例子），用它能构造出「在图像矩形内、但 unproject 返回 nullopt」的像素。
 */
CameraIntrinsics distortedIntrinsics() {
  CameraIntrinsics intrinsics = idealIntrinsics();
  intrinsics.k1 = -0.283;
  intrinsics.k2 = -0.9531;
  return intrinsics;
}

/// 黑底白线：p0 到 p1，线宽 thickness。
cv::Mat drawLine(const cv::Point& p0, const cv::Point& p1, int thickness = 3) {
  cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(0));
  cv::line(image, p0, p1, cv::Scalar(255), thickness);
  return image;
}

LineExtractorConfig enabledConfig() {
  LineExtractorConfig config;
  config.enabled = true;
  config.minLengthPixels = 30.0;
  config.maxSegments = 80;
  return config;
}

}  // namespace

TEST(LineExtractor, DisabledReturnsEmptyWithoutTouchingImage) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  LineExtractorConfig config;
  config.enabled = false;
  const LineExtractor extractor(camera, config);

  const cv::Mat image = drawLine({100, 100}, {500, 400});
  EXPECT_TRUE(extractor.extract(image).empty());
  // 空图也不该在任何路径上崩：关闭时压根不该碰图像。
  EXPECT_TRUE(extractor.extract(cv::Mat()).empty());
}

TEST(LineExtractor, EmptyImageReturnsEmpty) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, enabledConfig());
  EXPECT_TRUE(extractor.extract(cv::Mat()).empty());
}

TEST(LineExtractor, DetectsSingleLongSegment) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, enabledConfig());

  const cv::Mat image = drawLine({100, 200}, {500, 200});
  const features::LineFeatures lines = extractor.extract(image);

  ASSERT_FALSE(lines.empty()) << "一条 400 px 的水平线必须被检出";
  // 取最长的一条来比：LSD 在同一条线上可能给出相邻的多个片段。
  const auto longest = std::max_element(
      lines.segments.begin(), lines.segments.end(),
      [](const auto& lhs, const auto& rhs) { return lhs.lengthPixels < rhs.lengthPixels; });
  EXPECT_GT(longest->lengthPixels, 380.0) << "检出的线段明显短于画出来的那条";
  // 端点顺序由 LSD 决定，比较时按 x 归一。
  const double startX = std::min(longest->startPixel.x(), longest->endPixel.x());
  const double endX = std::max(longest->startPixel.x(), longest->endPixel.x());
  EXPECT_NEAR(startX, 100.0, 6.0);
  EXPECT_NEAR(endX, 500.0, 6.0);
  EXPECT_NEAR(longest->startPixel.y(), 200.0, 3.0);
  EXPECT_NEAR(longest->endPixel.y(), 200.0, 3.0);
}

TEST(LineExtractor, DirectionIsUnitVectorAlongSegment) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, enabledConfig());

  const cv::Mat image = drawLine({100, 100}, {400, 400});
  const features::LineFeatures lines = extractor.extract(image);
  ASSERT_FALSE(lines.empty());

  for (const features::LineSegment& segment : lines.segments) {
    const Eigen::Vector2d direction = segment.direction();
    EXPECT_NEAR(direction.norm(), 1.0, 1e-9);
    // 45° 线：|dx| 与 |dy| 相等。
    EXPECT_NEAR(std::abs(direction.x()), std::abs(direction.y()), 0.05);
    EXPECT_NEAR(segment.midpoint().x(), 0.5 * (segment.startPixel.x() + segment.endPixel.x()),
                1e-9);
  }
}

TEST(LineExtractor, RejectsSegmentShorterThanMinimum) {
  LineExtractorConfig config = enabledConfig();
  config.minLengthPixels = 200.0;
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, config);

  // 100 px 的线 < 200 px 的下限，必须一条都不剩。
  const cv::Mat image = drawLine({200, 200}, {300, 200});
  EXPECT_TRUE(extractor.extract(image).empty());
}

TEST(LineExtractor, RespectsMaxSegments) {
  LineExtractorConfig config = enabledConfig();
  config.maxSegments = 3;
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, config);

  cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(0));
  for (int row = 0; row < 8; ++row) {
    const int y = 60 + row * 40;
    cv::line(image, cv::Point(60, y), cv::Point(580, y), cv::Scalar(255), 2);
  }
  const features::LineFeatures lines = extractor.extract(image);
  EXPECT_LE(lines.size(), 3U) << "maxSegments 没有生效";
  EXPECT_FALSE(lines.empty()) << "八条长线里应当至少有若干条被保留";
}

TEST(LineExtractor, KeepsLongestSegmentsWhenTruncating) {
  LineExtractorConfig config = enabledConfig();
  config.maxSegments = 2;
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, config);

  cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(0));
  // 一条很短、两条很长：截断后留下的必须是长的那两条。
  cv::line(image, cv::Point(300, 60), cv::Point(340, 60), cv::Scalar(255), 2);
  cv::line(image, cv::Point(60, 200), cv::Point(580, 200), cv::Scalar(255), 2);
  cv::line(image, cv::Point(60, 380), cv::Point(580, 380), cv::Scalar(255), 2);

  const features::LineFeatures lines = extractor.extract(image);
  ASSERT_EQ(lines.size(), 2U);
  const double shortestKept = std::min(lines.segments[0].lengthPixels, lines.segments[1].lengthPixels);
  EXPECT_GT(shortestKept, 300.0) << "截断时留下了短线，说明没有按长度降序筛";
}

TEST(LineExtractor, RejectsSegmentsWithUndistortableEndpoints) {
  const PinholeRgbdCamera camera(distortedIntrinsics());
  LineExtractorConfig config = enabledConfig();
  config.minLengthPixels = 20.0;
  const LineExtractor extractor(camera, config);

  // 贴着四角画：大负 k2 的去畸变有效域比图像小，这些端点解不出唯一坐标。
  cv::Mat image(kHeight, kWidth, CV_8UC1, cv::Scalar(0));
  cv::line(image, cv::Point(4, 4), cv::Point(150, 4), cv::Scalar(255), 2);
  cv::line(image, cv::Point(kWidth - 5, kHeight - 5), cv::Point(kWidth - 150, kHeight - 5),
           cv::Scalar(255), 2);
  const features::LineFeatures lines = extractor.extract(image);
  for (const features::LineSegment& segment : lines.segments) {
    EXPECT_TRUE(camera.unproject(segment.startPixel).has_value())
        << "放进了无法去畸变的起点";
    EXPECT_TRUE(camera.unproject(segment.endPixel).has_value())
        << "放进了无法去畸变的终点";
  }
}

TEST(LineExtractor, BearingsAreConsistentWithUnproject) {
  const PinholeRgbdCamera camera(idealIntrinsics());
  const LineExtractor extractor(camera, enabledConfig());

  const cv::Mat image = drawLine({120, 150}, {480, 150});
  const features::LineFeatures lines = extractor.extract(image);
  ASSERT_FALSE(lines.empty());
  for (const features::LineSegment& segment : lines.segments) {
    const auto startBearing = camera.unproject(segment.startPixel);
    const auto endBearing = camera.unproject(segment.endPixel);
    ASSERT_TRUE(startBearing.has_value());
    ASSERT_TRUE(endBearing.has_value());
    EXPECT_NEAR((segment.startBearing - *startBearing).norm(), 0.0, 1e-12);
    EXPECT_NEAR((segment.endBearing - *endBearing).norm(), 0.0, 1e-12);
    EXPECT_NEAR(segment.startBearing.z(), 1.0, 1e-12);
    EXPECT_NEAR(segment.endBearing.z(), 1.0, 1e-12);
  }
}

TEST(LineExtractor, RejectsInvalidConfig) {
  const PinholeRgbdCamera camera(idealIntrinsics());

  LineExtractorConfig zeroLength = enabledConfig();
  zeroLength.minLengthPixels = 0.0;
  EXPECT_THROW(LineExtractor(camera, zeroLength), std::invalid_argument);

  LineExtractorConfig zeroSegments = enabledConfig();
  zeroSegments.maxSegments = 0;
  EXPECT_THROW(LineExtractor(camera, zeroSegments), std::invalid_argument);

  LineExtractorConfig badAngle = enabledConfig();
  badAngle.lsdAngleToleranceDeg = 180.0;
  EXPECT_THROW(LineExtractor(camera, badAngle), std::invalid_argument);

  LineExtractorConfig negativeMargin = enabledConfig();
  negativeMargin.edgeMarginPixels = -1;
  EXPECT_THROW(LineExtractor(camera, negativeMargin), std::invalid_argument);
}

}  // namespace sfc_slam
