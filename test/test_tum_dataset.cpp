/**
 * @file test_tum_dataset.cpp
 * @brief `TumDataset` 验收：随机访问必须与顺序帧源读到**同一批帧**。
 *
 * 分三层：
 * 1. 纯接口行为（帧数、时间戳、越界不抛）；
 * 2. 等价性——`frameAt(i)` 与 `TumRgbdSource` 第 i 张 `next()` 逐像素相同。
 *    这是 T3 的核心断言：两条读取路径共用 `loadTumFrame`/`resolveTumPairs`，
 *    一旦有人把某条路径单独「优化」一下（改 imread 标志、改量程处理），
 *    查看器与跑批就会悄悄看到不同的图；
 * 3. 共享校验（目录不存在、深度量程非法时两条路径报同样的字段名）。
 *
 * 全部用 `SyntheticDataset`（frame_source_fixture.h）造数据，不依赖真实数据集。
 */

#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include <cmath>
#include <memory>
#include <string>
#include <variant>
#include <vector>

#include "frame_source_fixture.h"
#include "io/frame_source.h"
#include "io/tum_dataset.h"

namespace sfc_slam::io {
namespace {

/// 打开数据集并断言成功，失败时把错误文本打出来。
std::unique_ptr<TumDataset> openOrFail(const TumRgbdSourceConfig& config) {
  auto opened = TumDataset::open(config);
  if (std::holds_alternative<FrameSourceErrors>(opened)) {
    ADD_FAILURE() << std::get<FrameSourceErrors>(opened).front().describe();
    return nullptr;
  }
  return std::move(std::get<std::unique_ptr<TumDataset>>(opened));
}

/// 逐像素比较两帧：时间戳、彩色图、米制深度图都必须相同。
void expectSameFrame(const Frame& actual, const Frame& expected, const std::string& label) {
  EXPECT_DOUBLE_EQ(actual.timestamp, expected.timestamp) << label;

  ASSERT_EQ(actual.color.type(), expected.color.type()) << label;
  ASSERT_EQ(actual.color.size(), expected.color.size()) << label;
  EXPECT_EQ(cv::norm(actual.color, expected.color, cv::NORM_INF), 0.0)
      << label << " 彩色图不一致";

  ASSERT_EQ(actual.depthMeters.type(), expected.depthMeters.type()) << label;
  ASSERT_EQ(actual.depthMeters.size(), expected.depthMeters.size()) << label;
  EXPECT_EQ(cv::norm(actual.depthMeters, expected.depthMeters, cv::NORM_INF), 0.0)
      << label << " 深度图不一致";
}

TEST(TumDataset, OpensAndReportsSizeAndTimestamps) {
  SyntheticDataset dataset;
  std::unique_ptr<TumDataset> view = openOrFail(dataset.config());
  ASSERT_TRUE(view != nullptr);

  EXPECT_EQ(view->size(), std::size_t{2});
  EXPECT_DOUBLE_EQ(view->timestampAt(0).value(), 1.0);
  EXPECT_DOUBLE_EQ(view->timestampAt(1).value(), 2.0);
  EXPECT_NE(view->name().find("TumDataset"), std::string::npos);
}

TEST(TumDataset, RandomAccessMatchesSequentialSource) {
  SyntheticDataset dataset;

  std::unique_ptr<TumDataset> view = openOrFail(dataset.config());
  ASSERT_TRUE(view != nullptr);

  auto sequential = TumRgbdSource::open(dataset.config());
  ASSERT_TRUE(std::holds_alternative<std::unique_ptr<TumRgbdSource>>(sequential))
      << std::get<FrameSourceErrors>(sequential).front().describe();
  std::unique_ptr<TumRgbdSource> source = std::move(std::get<std::unique_ptr<TumRgbdSource>>(sequential));
  ASSERT_EQ(source->size(), view->size());

  for (std::size_t index = 0; index < view->size(); ++index) {
    const std::optional<Frame> fromView = view->frameAt(index);
    const std::optional<Frame> fromSource = source->next();
    ASSERT_TRUE(fromView.has_value()) << "第 " << index << " 帧读不到";
    ASSERT_TRUE(fromSource.has_value()) << "第 " << index << " 帧顺序读取读不到";
    expectSameFrame(*fromView, *fromSource, "第 " + std::to_string(index) + " 帧");
  }

  EXPECT_TRUE(source->isDone());
  EXPECT_EQ(source->skippedFrames(), std::size_t{0});
}

TEST(TumDataset, RandomAccessIsRepeatableAndOutOfOrder) {
  SyntheticDataset dataset;
  std::unique_ptr<TumDataset> view = openOrFail(dataset.config());
  ASSERT_TRUE(view != nullptr);

  // 先读末帧、再读首帧、再把末帧读一遍：任何一次缓存实现都必须给出同样的像素，
  // 且不能因为「读过一次」就改变后续读取的结果（不能有隐藏游标）。
  const std::optional<Frame> last = view->frameAt(1);
  const std::optional<Frame> first = view->frameAt(0);
  const std::optional<Frame> lastAgain = view->frameAt(1);
  ASSERT_TRUE(last.has_value());
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(lastAgain.has_value());

  expectSameFrame(*lastAgain, *last, "重复读取同一帧");
  EXPECT_FLOAT_EQ(first->depthMeters.at<float>(0, 0), 1.0F) << "5000 / 5000 = 1.0 米";
  EXPECT_FLOAT_EQ(last->depthMeters.at<float>(0, 0), 0.5F) << "2500 / 5000 = 0.5 米";
}

TEST(TumDataset, OutOfRangeIsNonThrowing) {
  SyntheticDataset dataset;
  std::unique_ptr<TumDataset> view = openOrFail(dataset.config());
  ASSERT_TRUE(view != nullptr);

  EXPECT_FALSE(view->frameAt(view->size()).has_value());
  EXPECT_FALSE(view->frameAt(9999).has_value());
  // 越界只能给空值，不能抛异常：播放条按帧号取时间戳，滚轮一滑就会越界一次。
  EXPECT_FALSE(view->timestampAt(view->size()).has_value());
  EXPECT_FALSE(view->timestampAt(9999).has_value());
}

TEST(TumDataset, UnreadableFrameYieldsNulloptAndSequentialSourceSkipsIt) {
  SyntheticDataset dataset;
  // 只把 rgb.txt 指向一个不存在的文件，depth.txt 仍指向真实深度图。
  dataset.dir.writeText("rgb.txt", "1.000000 rgb/does_not_exist.png\n");

  std::unique_ptr<TumDataset> view = openOrFail(dataset.config());
  ASSERT_TRUE(view != nullptr);
  EXPECT_EQ(view->size(), std::size_t{1});
  EXPECT_EQ(view->skippedFrames(), std::size_t{0});
  EXPECT_FALSE(view->frameAt(0).has_value()) << "读不到图时必须返回 nullopt，而不是抛异常";
  EXPECT_EQ(view->skippedFrames(), std::size_t{1}) << "坏帧要计数，viewer 靠它提示跳过了几帧";

  // 顺序路径必须照旧「跳过并计数」，这是 refactor 前后行为不变的证据。
  auto sequential = TumRgbdSource::open(dataset.config());
  ASSERT_TRUE(std::holds_alternative<std::unique_ptr<TumRgbdSource>>(sequential));
  std::unique_ptr<TumRgbdSource> source = std::move(std::get<std::unique_ptr<TumRgbdSource>>(sequential));
  EXPECT_FALSE(source->next().has_value());
  EXPECT_EQ(source->skippedFrames(), std::size_t{1});
}

TEST(TumDataset, ReportsSameConfigErrorsAsSequentialSource) {
  // 两条路径共用 `validateTumSourceConfig`：错误字段名必须一致，否则
  // 用户按查看器提示去改 yaml 时会改错地方。
  SyntheticDataset dataset;
  TumRgbdSourceConfig config = dataset.config();
  config.depthMax = 0.05;  // 小于 depthMin(0.1)

  auto view = TumDataset::open(config);
  auto sequential = TumRgbdSource::open(config);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(view));
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(sequential));
  EXPECT_EQ(std::get<FrameSourceErrors>(view).front().field,
            std::get<FrameSourceErrors>(sequential).front().field);
  EXPECT_NE(std::get<FrameSourceErrors>(view).front().field.find("depthMax"), std::string::npos);

  TumRgbdSourceConfig missingDirectory = dataset.config();
  missingDirectory.datasetPath = "definitely/not/a/dataset";
  auto rejected = TumDataset::open(missingDirectory);
  ASSERT_TRUE(std::holds_alternative<FrameSourceErrors>(rejected));
  EXPECT_NE(std::get<FrameSourceErrors>(rejected).front().message.find("不存在"), std::string::npos);
}

}  // namespace
}  // namespace sfc_slam::io
