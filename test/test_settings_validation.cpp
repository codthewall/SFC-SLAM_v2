/**
 * @file test_settings_validation.cpp
 * @brief 配置加载验收（二）：字段取值校验、枚举值、错误聚合。
 *
 * 正常加载与文件级错误在 test_settings.cpp。基准 YAML、临时文件与辅助函数
 * 在 settings_fixture.h，两个文件共用同一份 kValidConfig 构造变体。
 */

#include <gtest/gtest.h>

#include <string>
#include <utility>

#include "io/settings.h"
#include "settings_fixture.h"

namespace sfc_slam::io {
namespace {

// ---------- 取值非法 ----------

TEST(Settings, RejectsNonPositiveFocalLength) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  fx: 517.3", "  fx: 0.0");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.fx");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsNegativeFocalLength) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  fy: 516.5", "  fy: -516.5");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.fy"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsZeroDepthScale) {
  // depthScale = 0 会让「原始深度 / 5000」变成除零，深度全部变成 inf。
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  depthScale: 5000.0", "  depthScale: 0.0");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.depthScale");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsPrincipalPointOutsideImage) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  cx: 318.6", "  cx: 900.0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.cx"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsInvertedDepthRange) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  depthMax: 10.0", "  depthMax: 0.05");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.depthMax"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsNonPositiveImageSize) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  width: 640", "  width: 0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.width"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsOutOfRangeNnRatio) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  nnRatio: 0.7", "  nnRatio: 1.4");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "FeatureMatcher.nnRatio");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsMinFastThresholdAboveInitial) {
  // 最小阈值高于初始阈值意味着第二轮降阈值反而更严，逻辑上讲不通。
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  minThFAST: 7", "  minThFAST: 40");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "ORBExtractor.minThFAST"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsScaleFactorNotGreaterThanOne) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  scaleFactor: 1.2", "  scaleFactor: 1.0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "ORBExtractor.scaleFactor"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsTooFewMinInliers) {
  // 少于 4 个内点无法唯一确定 PnP 位姿。
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  minInliers: 30", "  minInliers: 2");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Tracking.minInliers"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsNegativeParallaxFloor) {
  // 负的视差下限等于「任何视差都不够」，插帧会被自己永远否掉。
  const std::string broken = replaceOnce(std::string(kValidConfig), "  keyFrameMinInlierCount: 20",
                                         "  keyFrameMinInlierCount: 20\n"
                                         "  keyFrameMinParallaxDeg: -1.0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Tracking.keyFrameMinParallaxDeg"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsRelaxedFastAboveInitialThreshold) {
  // 降级阈值比 iniThFAST 还高就成了「升级」：调参时会得到与预期相反的结果。
  const std::string broken = replaceOnce(std::string(kValidConfig), "  minThFAST: 7",
                                         "  minThFAST: 7\n  relaxedFAST: 24");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "ORBExtractor.relaxedFAST"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsNegativeLocalMapKeyFrames) {  // 0 合法（只用参考帧自己的点），负数没有意义。
  const std::string broken = replaceOnce(std::string(kValidConfig), "  keyFrameMinInlierCount: 20",
                                         "  keyFrameMinInlierCount: 20\n  localMapKeyFrames: -3");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Tracking.localMapKeyFrames"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsEmptyDatasetPath) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  datasetPath: \"data/rgbd_dataset_freiburg1_xyz\"",
                  "  datasetPath: \"\"");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "DataSource.datasetPath"), nullptr) << describeErrors(errors);
}

// ---------- 类型错误 ----------

TEST(Settings, ReportsWrongFieldType) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  fx: 517.3", "  fx: \"not-a-number\"");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.fx");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
  EXPECT_NE(error->message.find("类型不正确"), std::string::npos);
}

// ---------- 枚举值 ----------

TEST(Settings, RejectsUnsupportedCameraType) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  type: PinholeRGBD", "  type: Stereo");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.type");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kUnsupportedValue);
  EXPECT_NE(error->message.find("Stereo"), std::string::npos);
}

TEST(Settings, RejectsUnsupportedDataSourceType) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  type: TUM_RGBD", "  type: RealSense");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "DataSource.type"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsUnknownLogLevel) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  logLevel: info", "  logLevel: chatty");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Output.logLevel");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kUnsupportedValue);
}

// ---------- 闭环段校验 ----------

TEST(Settings, RejectsLoopInlierCountAboveCorrespondences) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "Output:",
                                          "LoopClosure:\n  minCorrespondences: 20\n  minInliers: 30\nOutput:");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "LoopClosure.minInliers"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsLoopDriftCeilingBelowTrigger) {
  const std::string broken = replaceOnce(
      std::string(kValidConfig), "Output:",
      "LoopClosure:\n  minDriftMeters: 0.5\n  maxDriftMeters: 0.2\nOutput:");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "LoopClosure.maxDriftMeters"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsOutOfRangeLoopRatios) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "Output:",
                                          "LoopClosure:\n  minInlierRatio: 1.5\nOutput:");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "LoopClosure.minInlierRatio"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsNonPositiveLoopRadius) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "Output:",
                                          "LoopClosure:\n  candidateRadiusMeters: 0.0\nOutput:");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "LoopClosure.candidateRadiusMeters"), nullptr) << describeErrors(errors);
}

// ---------- 错误聚合 ----------

TEST(Settings, AccumulatesAllErrorsInOnePass) {
  // 一次性改坏三处，三条错误都必须回来 —— 逐条试错修配置太慢。
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  fx: 517.3", "  fx: -1.0");
  broken = replaceOnce(std::move(broken), "  depthScale: 5000.0", "  depthScale: 0.0");
  broken = replaceOnce(std::move(broken), "  nnRatio: 0.7", "  nnRatio: 2.0");

  const SettingsErrors errors = loadErr(broken);
  EXPECT_GE(errors.size(), std::size_t{3}) << describeErrors(errors);
  EXPECT_NE(findError(errors, "Camera.fx"), nullptr);
  EXPECT_NE(findError(errors, "Camera.depthScale"), nullptr);
  EXPECT_NE(findError(errors, "FeatureMatcher.nnRatio"), nullptr);
}

}  // namespace
}  // namespace sfc_slam::io
