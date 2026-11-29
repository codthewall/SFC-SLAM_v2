/**
 * @file test_tum_rgbd_source.cpp
 * @brief `TumRgbdSource` 端到端验收：开目录、读图、跳过坏帧、报错带字段名。
 *
 * 与 test_frame_source.cpp 的分工：那边验纯函数（换算 / 解析 / 关联），
 * 这边验「真的去磁盘上读写一批文件」这条路径。共享夹具在 frame_source_fixture.h。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <variant>

#include "frame_source_fixture.h"
#include "io/frame_source.h"

namespace sfc_slam::io {
namespace {

/// 打开数据源并断言成功，失败时把错误文本打出来。
std::unique_ptr<TumRgbdSource> openOrFail(const TumRgbdSourceConfig& config) {
  auto opened = TumRgbdSource::open(config);
  if (std::holds_alternative<FrameSourceErrors>(opened)) {
    ADD_FAILURE() << std::get<FrameSourceErrors>(opened).front().describe();
    return nullptr;
  }
  return std::move(std::get<std::unique_ptr<TumRgbdSource>>(opened));
}

TEST(TumRgbdSource, OpensAndReadsAllFrames) {
  SyntheticDataset dataset;
  std::unique_ptr<TumRgbdSource> source = openOrFail(dataset.config());
  ASSERT_TRUE(source != nullptr);

  EXPECT_EQ(source->size(), std::size_t{2});
  EXPECT_FALSE(source->isDone());
  EXPECT_EQ(source->skippedFrames(), std::size_t{0});

  const auto first = source->next();
  ASSERT_TRUE(first.has_value());
  EXPECT_DOUBLE_EQ(first->timestamp, 1.0);
  EXPECT_EQ(first->color.type(), CV_8UC3);
  EXPECT_EQ(first->depthMeters.type(), CV_32FC1);
  EXPECT_FLOAT_EQ(first->depthMeters.at<float>(0, 0), 1.0F);
  EXPECT_FALSE(first->empty());

  const auto second = source->next();
  ASSERT_TRUE(second.has_value());
  EXPECT_DOUBLE_EQ(second->timestamp, 2.0);
  EXPECT_FLOAT_EQ(second->depthMeters.at<float>(0, 0), 0.5F) << "2500 / 5000 = 0.5 米";

  EXPECT_FALSE(source->next().has_value());
  EXPECT_TRUE(source->isDone()) << "取完后 isDone 必须为真";
}

TEST(TumRgbdSource, UsesAssociationsFileWhenProvided) {
  SyntheticDataset dataset;
  dataset.dir.writeText("associations.txt", "2.000000 rgb/2.0.png 1.990000 depth/1.99.png\n");

  TumRgbdSourceConfig config = dataset.config();
  config.associationsFile = "associations.txt";

  std::unique_ptr<TumRgbdSource> source = openOrFail(config);
  ASSERT_TRUE(source != nullptr);

  EXPECT_EQ(source->size(), std::size_t{1}) << "给了关联文件就只按它来，不再自动配对";
  const auto frame = source->next();
  ASSERT_TRUE(frame.has_value());
  EXPECT_DOUBLE_EQ(frame->timestamp, 2.0);
}

TEST(TumRgbdSource, SkipsUnreadableImagesButCountsThem) {
  SyntheticDataset dataset;
  // 第二帧的 RGB 指向一个不存在的文件。
  dataset.dir.writeText("rgb.txt",
                        "1.000000 rgb/1.0.png\n"
                        "2.000000 rgb/missing.png\n");

  std::unique_ptr<TumRgbdSource> source = openOrFail(dataset.config());
  ASSERT_TRUE(source != nullptr);

  const auto frame = source->next();
  ASSERT_TRUE(frame.has_value()) << "损坏帧应被跳过，继续给出下一帧";
  EXPECT_DOUBLE_EQ(frame->timestamp, 1.0);

  EXPECT_FALSE(source->next().has_value());
  EXPECT_EQ(source->skippedFrames(), std::size_t{1}) << "跳过的帧数必须可查，不能静默吞掉";
}

TEST(TumRgbdSource, ReportsMissingDatasetDirectory) {
  TumRgbdSourceConfig config;
  config.datasetPath = "definitely/not/a/dataset";
  auto opened = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(opened));
  EXPECT_NE(std::get<FrameSourceErrors>(opened).front().message.find("不存在"), std::string::npos);
}

TEST(TumRgbdSource, ReportsEmptyDatasetPath) {
  TumRgbdSourceConfig config;
  auto opened = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(opened));
}

TEST(TumRgbdSource, ReportsMissingTimestampFile) {
  TempDir dir;
  TumRgbdSourceConfig config;
  config.datasetPath = dir.path().string();
  auto opened = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(opened));
}

TEST(TumRgbdSource, ReportsInvalidDepthParameters) {
  TempDir dir;
  TumRgbdSourceConfig config;
  config.datasetPath = dir.path().string();
  config.depthScale = 0.0;
  auto opened = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(opened));

  const auto& errors = std::get<FrameSourceErrors>(opened);
  bool found = false;
  for (const auto& error : errors) {
    if (error.field == "Camera.depthScale") {
      found = true;
    }
  }
  EXPECT_TRUE(found) << "错误要指明是哪个字段，而不是只说「参数不对」";
}

TEST(TumRgbdSource, ReportsUnmatchableStreams) {
  // rgb.txt 与 depth.txt 时间差 5 秒，超出 20ms 容差。
  TempDir dir;
  writeColorImage(dir.path() / "rgb" / "1.0.png", 10);
  writeDepthImage(dir.path() / "depth" / "6.0.png", 5000);
  dir.writeText("rgb.txt", "1.000000 rgb/1.0.png\n");
  dir.writeText("depth.txt", "6.000000 depth/6.0.png\n");

  TumRgbdSourceConfig config;
  config.datasetPath = dir.path().string();
  auto opened = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(opened));
  EXPECT_NE(std::get<FrameSourceErrors>(opened).front().message.find("没有任何可配对"),
            std::string::npos);
}

}  // namespace
}  // namespace sfc_slam::io
