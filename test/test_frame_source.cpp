/**
 * @file test_frame_source.cpp
 * @brief 深度换算、时间戳解析与关联的验收。
 *
 * 关注点是「纯函数」这一层：给什么输入、出什么输出、错了报哪个字段。
 * `TumRgbdSource` 的端到端行为（开目录、读图、跳过坏帧）在
 * test_tum_rgbd_source.cpp。临时目录与合成数据集夹具在 frame_source_fixture.h。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <string>
#include <variant>
#include <vector>

#include "frame_source_fixture.h"
#include "io/frame_source.h"

namespace sfc_slam::io {
namespace {

// ---------- convertDepthToMeters ----------

TEST(ConvertDepthToMeters, DividesQuantizedValueByScale) {
  // TUM: 5000 量化单位 = 1 米。
  cv::Mat raw(2, 2, CV_16UC1, cv::Scalar(5000));
  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0);

  ASSERT_EQ(meters.type(), CV_32FC1);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 1.0F);
}

TEST(ConvertDepthToMeters, KeepsDifferentValuesPerPixel) {
  cv::Mat raw(2, 2, CV_16UC1);
  raw.at<unsigned short>(0, 0) = 500;   // 0.1 m
  raw.at<unsigned short>(0, 1) = 1500;  // 0.3 m
  raw.at<unsigned short>(1, 0) = 2500;  // 0.5 m
  raw.at<unsigned short>(1, 1) = 5000;  // 1.0 m

  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 0.1F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 1), 0.3F);
  EXPECT_FLOAT_EQ(meters.at<float>(1, 0), 0.5F);
  EXPECT_FLOAT_EQ(meters.at<float>(1, 1), 1.0F);
}

TEST(ConvertDepthToMeters, AppliesCalibrationCorrectionAfterScaling) {
  // 标定系数乘在换算结果上：5000 量化单位 ÷ 5000 × 0.96 = 0.96 m。它必须作用在
  // 「已经是米」的数上，而不是又去改 depthScale——两者语义不同（见 frame.h 注释）。
  cv::Mat raw(1, 2, CV_16UC1);
  raw.at<unsigned short>(0, 0) = 5000;  // 1.0 m
  raw.at<unsigned short>(0, 1) = 2500;  // 0.5 m

  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0, 0.96);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 0.96F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 1), 0.48F);
}

TEST(ConvertDepthToMeters, RejectsNonPositiveCorrection) {
  cv::Mat raw(1, 1, CV_16UC1, cv::Scalar(5000));
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, 5000.0, 0.1, 10.0, 0.0)),
               std::invalid_argument);
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, 5000.0, 0.1, 10.0, -1.0)),
               std::invalid_argument);
}

TEST(ConvertDepthToMeters, ClipsValuesOutsideValidRangeToZero) {
  cv::Mat raw(1, 4, CV_16UC1);
  raw.at<unsigned short>(0, 0) = 0;      // 无深度
  raw.at<unsigned short>(0, 1) = 100;    // 0.02 m，低于下限
  raw.at<unsigned short>(0, 2) = 5000;   // 1.0 m，有效
  raw.at<unsigned short>(0, 3) = 60000;  // 12 m，高于上限

  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 0.0F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 1), 0.0F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 2), 1.0F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 3), 0.0F);
}

TEST(ConvertDepthToMeters, KeepsBoundaryValues) {
  // 闭区间：恰好等于上下限的值算有效，否则「标定好的量程」在边界上凭空白丢一层。
  cv::Mat raw(1, 2, CV_16UC1);
  raw.at<unsigned short>(0, 0) = 500;    // 0.1 m == depthMin
  raw.at<unsigned short>(0, 1) = 50000;  // 10.0 m == depthMax

  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 0.1F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 1), 10.0F);
}

TEST(ConvertDepthToMeters, TreatsFloatInputAsMetersAlready) {
  // 浮点输入按约定已经是米制：再除一次 depthScale 会得到 0.0002 m。
  cv::Mat raw(1, 2, CV_32FC1);
  raw.at<float>(0, 0) = 0.5F;
  raw.at<float>(0, 1) = 50.0F;

  const cv::Mat meters = convertDepthToMeters(raw, 5000.0, 0.1, 10.0);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 0), 0.5F);
  EXPECT_FLOAT_EQ(meters.at<float>(0, 1), 0.0F) << "超上限应被裁剪";
}

TEST(ConvertDepthToMeters, ReturnsEmptyForEmptyInput) {
  EXPECT_TRUE(convertDepthToMeters(cv::Mat(), 5000.0, 0.1, 10.0).empty());
}

TEST(ConvertDepthToMeters, RejectsNonPositiveScale) {
  cv::Mat raw(1, 1, CV_16UC1, cv::Scalar(1000));
  // static_cast<void> 是为了消掉 [[nodiscard]]：这里只关心是否抛异常。
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, 0.0, 0.1, 10.0)), std::invalid_argument);
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, -1.0, 0.1, 10.0)),
               std::invalid_argument);
}

TEST(ConvertDepthToMeters, RejectsInvertedRange) {
  cv::Mat raw(1, 1, CV_16UC1, cv::Scalar(1000));
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, 5000.0, 10.0, 0.1)),
               std::invalid_argument);
}

TEST(ConvertDepthToMeters, RejectsMultiChannelInput) {
  cv::Mat raw(1, 1, CV_16UC3, cv::Scalar(1000, 1000, 1000));
  EXPECT_THROW(static_cast<void>(convertDepthToMeters(raw, 5000.0, 0.1, 10.0)),
               std::invalid_argument);
}

// ---------- parseTimestampFile ----------

TEST(ParseTimestampFile, ParsesEntriesAndSkipsComments) {
  TempDir dir;
  const std::string path = dir.writeText("rgb.txt",
                                         "# a comment line\n"
                                         "\n"
                                         "1305031102.175304 rgb/1305031102.175304.png\n"
                                         "1305031102.211214 rgb/1305031102.211214.png\n");

  auto parsed = parseTimestampFile(path);
  ASSERT_TRUE(std::holds_alternative<std::vector<TimestampedEntry>>(parsed))
      << std::get<FrameSourceErrors>(parsed).front().describe();

  const auto& entries = std::get<std::vector<TimestampedEntry>>(parsed);
  ASSERT_EQ(entries.size(), std::size_t{2});
  EXPECT_DOUBLE_EQ(entries[0].timestamp, 1305031102.175304);
  EXPECT_EQ(entries[0].relativePath, "rgb/1305031102.175304.png");
}

TEST(ParseTimestampFile, ReportsMissingFile) {
  auto parsed = parseTimestampFile("definitely/not/here/rgb.txt");
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(parsed));
  EXPECT_FALSE(std::get<FrameSourceErrors>(parsed).empty());
}

TEST(ParseTimestampFile, ReportsMalformedLineWithLineNumber) {
  TempDir dir;
  const std::string path = dir.writeText("rgb.txt",
                                         "1305031102.175304 rgb/a.png\n"
                                         "only-one-field\n");

  auto parsed = parseTimestampFile(path);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(parsed));
  const auto& errors = std::get<FrameSourceErrors>(parsed);
  ASSERT_FALSE(errors.empty());
  EXPECT_NE(errors.front().message.find("第 2 行"), std::string::npos) << errors.front().describe();
}

TEST(ParseTimestampFile, ReportsNonNumericTimestamp) {
  TempDir dir;
  const std::string path = dir.writeText("rgb.txt", "not-a-number rgb/a.png\n");

  auto parsed = parseTimestampFile(path);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(parsed));
  EXPECT_NE(std::get<FrameSourceErrors>(parsed).front().message.find("不是合法数字"),
            std::string::npos);
}

TEST(ParseTimestampFile, ReportsFileWithoutEntries) {
  TempDir dir;
  const std::string path = dir.writeText("rgb.txt", "# only comments\n\n");
  auto parsed = parseTimestampFile(path);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(parsed));
}

// ---------- parseAssociationsFile ----------

TEST(ParseAssociationsFile, ParsesFourFieldLines) {
  TempDir dir;
  const std::string path = dir.writeText(
      "associations.txt",
      "# comment\n"
      "1305031102.175304 rgb/1.png 1305031102.160407 depth/1.png\n");

  auto parsed = parseAssociationsFile(path);
  ASSERT_TRUE(std::holds_alternative<std::vector<FramePair>>(parsed))
      << std::get<FrameSourceErrors>(parsed).front().describe();

  const auto& pairs = std::get<std::vector<FramePair>>(parsed);
  ASSERT_EQ(pairs.size(), std::size_t{1});
  EXPECT_DOUBLE_EQ(pairs[0].first.timestamp, 1305031102.175304);
  EXPECT_EQ(pairs[0].first.relativePath, "rgb/1.png");
  EXPECT_DOUBLE_EQ(pairs[0].second.timestamp, 1305031102.160407);
  EXPECT_EQ(pairs[0].second.relativePath, "depth/1.png");
}

TEST(ParseAssociationsFile, ReportsTooFewFields) {
  TempDir dir;
  const std::string path = dir.writeText("associations.txt", "1.0 rgb/a.png 2.0\n");
  auto parsed = parseAssociationsFile(path);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(parsed));
  EXPECT_NE(std::get<FrameSourceErrors>(parsed).front().message.find("不足 4 个"), std::string::npos);
}

// ---------- associateByTimestamp ----------

/// 造一组条目：给定时间戳，路径按时间戳生成。
std::vector<TimestampedEntry> entriesAt(const std::vector<double>& timestamps,
                                        const std::string& prefix) {
  std::vector<TimestampedEntry> entries;
  entries.reserve(timestamps.size());
  for (const double timestamp : timestamps) {
    entries.push_back(TimestampedEntry{timestamp, prefix + "/" + std::to_string(timestamp) + ".png"});
  }
  return entries;
}

TEST(AssociateByTimestamp, PairsNearestTimestamps) {
  const auto rgb = entriesAt({1.00, 2.00, 3.00}, "rgb");
  const auto depth = entriesAt({1.01, 2.02, 3.03}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.05);
  ASSERT_EQ(pairs.size(), std::size_t{3});
  EXPECT_DOUBLE_EQ(pairs[0].first.timestamp, 1.00);
  EXPECT_DOUBLE_EQ(pairs[0].second.timestamp, 1.01);
  EXPECT_DOUBLE_EQ(pairs[1].first.timestamp, 2.00);
  EXPECT_DOUBLE_EQ(pairs[1].second.timestamp, 2.02);
  EXPECT_DOUBLE_EQ(pairs[2].first.timestamp, 3.00);
  EXPECT_DOUBLE_EQ(pairs[2].second.timestamp, 3.03);
}

TEST(AssociateByTimestamp, HandlesDepthStreamLeadingRgb) {
  // TUM 实测形态：深度流比 RGB 流早 15 ms，且两路时间戳互相交叉。
  // 单遍指针不回退的配对会在这里丢掉首帧。
  const auto rgb = entriesAt({1.015, 2.015, 3.015}, "rgb");
  const auto depth = entriesAt({1.000, 2.000, 3.000}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.02);
  ASSERT_EQ(pairs.size(), std::size_t{3}) << "首帧不应被丢掉";
  EXPECT_DOUBLE_EQ(pairs[0].second.timestamp, 1.000);
  EXPECT_DOUBLE_EQ(pairs[1].second.timestamp, 2.000);
  EXPECT_DOUBLE_EQ(pairs[2].second.timestamp, 3.000);
}

TEST(AssociateByTimestamp, RejectsPairsBeyondTolerance) {
  const auto rgb = entriesAt({1.0, 2.0}, "rgb");
  const auto depth = entriesAt({1.5, 2.6}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.02);
  EXPECT_TRUE(pairs.empty()) << "容差 20ms 内没有任何配对";
}

TEST(AssociateByTimestamp, PicksMinimumDifferenceWhenCompeting) {
  // 一个 RGB 时间戳落在两个深度时间戳之间：必须配更近的那个，
  // 而不是「先遇到的那个」。
  const auto rgb = entriesAt({2.0}, "rgb");
  const auto depth = entriesAt({1.995, 2.004}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.02);
  ASSERT_EQ(pairs.size(), std::size_t{1});
  EXPECT_DOUBLE_EQ(pairs[0].second.timestamp, 2.004) << "应选时间差更小的 2.004（差 0.004）";
}

TEST(AssociateByTimestamp, NeverStealsDepthFromEarlierRgbFrame) {
  // TUM desk2 实测形态：深度流整体滞后约 10 ms，两路都以 30 Hz 采样。
  // 若把所有候选按 |Δt| 全局排序再认领，后一帧 rgb 会抢走前一帧的深度帧，
  // 结果是把靠前的 rgb 帧丢掉、配对在时间上不单调（实测丢了 1305031526.739）。
  const auto rgb = entriesAt({1.000, 1.017, 1.034}, "rgb");
  const auto depth = entriesAt({1.010, 1.027}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.02);
  ASSERT_EQ(pairs.size(), std::size_t{2});
  EXPECT_DOUBLE_EQ(pairs[0].first.timestamp, 1.000) << "首帧不应被后面的 rgb 抢走深度";
  EXPECT_DOUBLE_EQ(pairs[0].second.timestamp, 1.010);
  EXPECT_DOUBLE_EQ(pairs[1].first.timestamp, 1.017);
  EXPECT_DOUBLE_EQ(pairs[1].second.timestamp, 1.027);
}

TEST(AssociateByTimestamp, UsesEachEntryAtMostOnce) {  // 两个 RGB 抢同一个深度帧：只能成一个，另一个退出。
  const auto rgb = entriesAt({1.000, 1.001}, "rgb");
  const auto depth = entriesAt({1.0005}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.02);
  ASSERT_EQ(pairs.size(), std::size_t{1});
}

TEST(AssociateByTimestamp, ReturnsEmptyWhenEitherSideEmpty) {
  const auto rgb = entriesAt({1.0}, "rgb");
  EXPECT_TRUE(associateByTimestamp(rgb, {}, 0.02).empty());
  EXPECT_TRUE(associateByTimestamp({}, rgb, 0.02).empty());
}

TEST(AssociateByTimestamp, OutputIsSortedByRgbTimestamp) {
  const auto rgb = entriesAt({3.0, 1.0, 2.0}, "rgb");
  const auto depth = entriesAt({1.0, 2.0, 3.0}, "depth");

  const auto pairs = associateByTimestamp(rgb, depth, 0.05);
  ASSERT_EQ(pairs.size(), std::size_t{3});
  EXPECT_DOUBLE_EQ(pairs[0].first.timestamp, 1.0);
  EXPECT_DOUBLE_EQ(pairs[1].first.timestamp, 2.0);
  EXPECT_DOUBLE_EQ(pairs[2].first.timestamp, 3.0);
}

TEST(AssociateByTimestamp, IsDeterministicOnTies) {
  // 两个候选时间差完全相等时，结果必须稳定（否则测试会随排序实现漂移）。
  const auto rgb = entriesAt({5.0}, "rgb");
  const auto depth = entriesAt({4.99, 5.01}, "depth");

  const auto first = associateByTimestamp(rgb, depth, 0.02);
  const auto second = associateByTimestamp(rgb, depth, 0.02);
  ASSERT_EQ(first.size(), std::size_t{1});
  ASSERT_EQ(second.size(), std::size_t{1});
  EXPECT_DOUBLE_EQ(first[0].second.timestamp, second[0].second.timestamp);
}

TEST(AssociateByTimestamp, RejectsNegativeTolerance) {
  const auto rgb = entriesAt({1.0}, "rgb");
  EXPECT_THROW(static_cast<void>(associateByTimestamp(rgb, rgb, -0.02)), std::invalid_argument);
}

// ---------- FrameSourceError ----------

TEST(FrameSourceError, DescribeOmitsEmptyField) {
  // 花括号初始化里的逗号会被 EXPECT_EQ 宏当成参数分隔符，必须先构造再断言。
  const FrameSourceError fileLevel("", "整体性错误");
  const FrameSourceError fieldLevel("Camera.fx", "越界");
  EXPECT_EQ(fileLevel.describe(), "整体性错误");
  EXPECT_EQ(fieldLevel.describe(), "[Camera.fx] 越界");
}

}  // namespace
}  // namespace sfc_slam::io
