#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

#include "io/settings.h"

namespace sfc_slam::io {
namespace {

/// 一份最小可用配置，各字段取值与 P3.1 期望一致，便于逐字段断言。
constexpr std::string_view kValidConfig = R"(
Camera:
  type: PinholeRGBD
  fx: 517.3
  fy: 516.5
  cx: 318.6
  cy: 255.3
  k1: 0.2624
  k2: -0.9531
  p1: 0.0054
  p2: 0.0026
  k3: 0.0
  depthScale: 5000.0
  depthMin: 0.1
  depthMax: 10.0
  width: 640
  height: 480
  fps: 30.0
ORBExtractor:
  nFeatures: 1000
  nLevels: 8
  scaleFactor: 1.2
  iniThFAST: 20
  minThFAST: 7
  gridCellSize: 32
FeatureMatcher:
  nnRatio: 0.7
  maxHammingDistance: 64
  ransacThreshold: 3.0
  ransacMaxIterations: 1000
  ransacConfidence: 0.99
Tracking:
  motionModelWindow: 2
  pnpReprojectionError: 4.0
  pnpIterations: 200
  pnpConfidence: 0.99
  minInliers: 30
  minFramesBetweenKeyFrames: 20
  keyFrameMinTrackedRatio: 0.9
  keyFrameMinInlierRatio: 0.25
LocalMapping:
  minParallaxDeg: 1.0
  maxReprojectionError: 4.0
  minObservations: 2
  redundantKeyFrameRatio: 0.9
Optimization:
  maxIterations: 20
  convergenceThreshold: 0.001
  lambdaInitial: 0.00001
  verbose: false
DataSource:
  type: TUM_RGBD
  datasetPath: "data/rgbd_dataset_freiburg1_xyz"
  associationsFile: ""
  throttle: false
Output:
  trajectoryPath: "results/trajectory.txt"
  logPath: "results/logs"
  logLevel: info
)";

/// 把 YAML 文本写到临时文件并立刻加载，返回加载结果。
///
/// 用临时文件而不是内存字符串，因为 loadSettings 的对外契约就是「从路径读」，
/// 测内存解析会绕开真实入口（文件不存在/无权限等分支就测不到了）。
class TempYaml {
 public:
  explicit TempYaml(std::string_view content) {
    static int counter = 0;
    mPath = std::filesystem::temp_directory_path() /
            ("sfc_slam_settings_" + std::to_string(++counter) + ".yaml");
    std::ofstream stream(mPath, std::ios::binary);
    stream << content;
    stream.close();
  }

  ~TempYaml() {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  TempYaml(const TempYaml&) = delete;
  TempYaml& operator=(const TempYaml&) = delete;
  TempYaml(TempYaml&&) = delete;
  TempYaml& operator=(TempYaml&&) = delete;

  [[nodiscard]] std::string path() const { return mPath.string(); }

 private:
  std::filesystem::path mPath;
};

/// 加载一段 YAML 文本并断言成功，返回 Settings。
Settings loadOk(std::string_view content) {
  TempYaml file(content);
  SettingsResult result = loadSettings(file.path());
  EXPECT_TRUE(std::holds_alternative<Settings>(result))
      << (std::holds_alternative<SettingsErrors>(result)
              ? describeErrors(std::get<SettingsErrors>(result))
              : std::string{});
  return std::holds_alternative<Settings>(result) ? std::get<Settings>(result) : Settings{};
}

/// 加载一段 YAML 文本并断言失败，返回错误列表。
SettingsErrors loadErr(std::string_view content) {
  TempYaml file(content);
  SettingsResult result = loadSettings(file.path());
  EXPECT_TRUE(std::holds_alternative<SettingsErrors>(result)) << "本用例应当报错却加载成功";
  return std::holds_alternative<SettingsErrors>(result) ? std::get<SettingsErrors>(result)
                                                       : SettingsErrors{};
}

/// 在某条错误里找字段路径，找不到返回 nullptr。
const SettingsError* findError(const SettingsErrors& errors, std::string_view field) {
  for (const SettingsError& error : errors) {
    if (error.field == field) {
      return &error;
    }
  }
  return nullptr;
}

/// 把 kValidConfig 里的某段替换成给定文本，用于构造「缺字段」「错取值」的变体。
std::string replaceOnce(std::string text, std::string_view from, std::string_view to) {
  const std::size_t position = text.find(from);
  if (position != std::string::npos) {
    text.replace(position, from.size(), to);
  }
  return text;
}

// ---------- 正常加载 ----------

TEST(Settings, LoadsFullConfigWithExactValues) {
  const Settings settings = loadOk(kValidConfig);

  EXPECT_EQ(settings.camera.type, "PinholeRGBD");
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.fx, 517.3);
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.fy, 516.5);
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.cx, 318.6);
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.cy, 255.3);
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.k2, -0.9531);
  EXPECT_EQ(settings.camera.intrinsics.width, 640);
  EXPECT_EQ(settings.camera.intrinsics.height, 480);
  EXPECT_DOUBLE_EQ(settings.camera.depthScale, 5000.0);
  EXPECT_DOUBLE_EQ(settings.camera.depthMin, 0.1);
  EXPECT_DOUBLE_EQ(settings.camera.depthMax, 10.0);
  EXPECT_DOUBLE_EQ(settings.camera.fps, 30.0);

  EXPECT_EQ(settings.orbExtractor.nFeatures, 1000);
  EXPECT_EQ(settings.orbExtractor.nLevels, 8);
  EXPECT_DOUBLE_EQ(settings.orbExtractor.scaleFactor, 1.2);
  EXPECT_EQ(settings.orbExtractor.fastThreshold, 20);
  EXPECT_EQ(settings.orbExtractor.minFastThreshold, 7);
  EXPECT_EQ(settings.orbExtractor.gridCellSize, 32);

  EXPECT_DOUBLE_EQ(settings.featureMatcher.nnRatio, 0.7);
  EXPECT_EQ(settings.featureMatcher.maxHammingDistance, 64);
  EXPECT_DOUBLE_EQ(settings.featureMatcher.ransacThreshold, 3.0);
  EXPECT_EQ(settings.featureMatcher.ransacMaxIterations, 1000);
  EXPECT_DOUBLE_EQ(settings.featureMatcher.ransacConfidence, 0.99);

  EXPECT_EQ(settings.tracking.motionModelWindow, 2);
  EXPECT_DOUBLE_EQ(settings.tracking.pnpReprojectionError, 4.0);
  EXPECT_EQ(settings.tracking.pnpIterations, 200);
  EXPECT_EQ(settings.tracking.minInliers, 30);
  EXPECT_EQ(settings.tracking.minFramesBetweenKeyFrames, 20);
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMinTrackedRatio, 0.9);
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMinInlierRatio, 0.25);

  EXPECT_DOUBLE_EQ(settings.localMapping.minParallaxDeg, 1.0);
  EXPECT_DOUBLE_EQ(settings.localMapping.maxReprojectionError, 4.0);
  EXPECT_EQ(settings.localMapping.minObservations, 2);
  EXPECT_DOUBLE_EQ(settings.localMapping.redundantKeyFrameRatio, 0.9);

  EXPECT_EQ(settings.optimization.maxIterations, 20);
  EXPECT_DOUBLE_EQ(settings.optimization.convergenceThreshold, 0.001);
  EXPECT_DOUBLE_EQ(settings.optimization.lambdaInitial, 0.00001);
  EXPECT_FALSE(settings.optimization.verbose);

  EXPECT_EQ(settings.dataSource.type, "TUM_RGBD");
  EXPECT_EQ(settings.dataSource.datasetPath, "data/rgbd_dataset_freiburg1_xyz");
  EXPECT_TRUE(settings.dataSource.associationsFile.empty());
  EXPECT_FALSE(settings.dataSource.throttle);

  EXPECT_EQ(settings.output.trajectoryPath, "results/trajectory.txt");
  EXPECT_EQ(settings.output.logPath, "results/logs");
  EXPECT_EQ(settings.output.logLevel, "info");
}

TEST(Settings, LoadsRepositoryConfigFile) {
  // 仓库里那份配置必须能通过校验：它是所有人默认会跑的第一份输入。
  const std::string path = std::string(SFC_SOURCE_DIR) + "/config/tum_rgbd.yaml";
  const SettingsResult result = loadSettings(path);

  ASSERT_TRUE(std::holds_alternative<Settings>(result))
      << (std::holds_alternative<SettingsErrors>(result)
              ? describeErrors(std::get<SettingsErrors>(result))
              : std::string{});
  const Settings& settings = std::get<Settings>(result);
  // 抽查三个「换了数据集就会立刻不对」的字段。
  EXPECT_DOUBLE_EQ(settings.camera.intrinsics.fx, 517.3);
  EXPECT_EQ(settings.camera.intrinsics.width, 640);
  EXPECT_DOUBLE_EQ(settings.camera.depthScale, 5000.0);
}

// ---------- 文件级错误 ----------

TEST(Settings, ReportsMissingFile) {
  const SettingsResult result = loadSettings("definitely/not/here.yaml");
  ASSERT_TRUE(std::holds_alternative<SettingsErrors>(result));
  const SettingsErrors& errors = std::get<SettingsErrors>(result);
  ASSERT_FALSE(errors.empty());
  EXPECT_EQ(errors.front().code, SettingsErrorCode::kFileNotFound);
  EXPECT_TRUE(errors.front().field.empty()) << "文件级错误不应带字段路径";
}

TEST(Settings, ReportsMalformedYaml) {
  const SettingsErrors errors = loadErr("Camera: [unclosed\n  fx: 1\n");
  ASSERT_FALSE(errors.empty());
  EXPECT_EQ(errors.front().code, SettingsErrorCode::kParseError);
}

TEST(Settings, ReportsNonMapRoot) {
  const SettingsErrors errors = loadErr("- just\n- a\n- list\n");
  ASSERT_FALSE(errors.empty());
  EXPECT_EQ(errors.front().code, SettingsErrorCode::kParseError);
}

// ---------- 缺字段 ----------

TEST(Settings, ReportsMissingFieldWithDottedPath) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  fx: 517.3\n", "");
  const SettingsErrors errors = loadErr(broken);

  const SettingsError* error = findError(errors, "Camera.fx");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kMissingField);
  EXPECT_NE(error->message.find("Camera.fx"), std::string::npos);
}

TEST(Settings, ReportsMissingSection) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "Optimization:\n  maxIterations: 20\n"
                                             "  convergenceThreshold: 0.001\n"
                                             "  lambdaInitial: 0.00001\n"
                                             "  verbose: false\n",
                  "");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Optimization");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kMissingField);
}

// ---------- 取值非法 ----------

TEST(Settings, RejectsNonPositiveFocalLength) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  fx: 517.3", "  fx: 0.0");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.fx");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsNegativeFocalLength) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  fy: 516.5", "  fy: -516.5");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.fy"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsZeroDepthScale) {
  // depthScale = 0 会让「原始深度 / 5000」变成除零，深度全部变成 inf。
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  depthScale: 5000.0", "  depthScale: 0.0");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.depthScale");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsPrincipalPointOutsideImage) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  cx: 318.6", "  cx: 900.0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.cx"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsInvertedDepthRange) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  depthMax: 10.0", "  depthMax: 0.05");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.depthMax"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsNonPositiveImageSize) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  width: 640", "  width: 0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Camera.width"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsOutOfRangeNnRatio) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  nnRatio: 0.7", "  nnRatio: 1.4");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "FeatureMatcher.nnRatio");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsMinFastThresholdAboveInitial) {
  // 最小阈值高于初始阈值意味着第二轮降阈值反而更严，逻辑上讲不通。
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  minThFAST: 7", "  minThFAST: 40");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "ORBExtractor.minThFAST"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsScaleFactorNotGreaterThanOne) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  scaleFactor: 1.2", "  scaleFactor: 1.0");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "ORBExtractor.scaleFactor"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsTooFewMinInliers) {
  // 少于 4 个内点无法唯一确定 PnP 位姿。
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  minInliers: 30", "  minInliers: 2");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "Tracking.minInliers"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsEmptyDatasetPath) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  datasetPath: \"data/rgbd_dataset_freiburg1_xyz\"",
                       "  datasetPath: \"\"");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "DataSource.datasetPath"), nullptr) << describeErrors(errors);
}

// ---------- 类型错误 ----------

TEST(Settings, ReportsWrongFieldType) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  fx: 517.3", "  fx: \"not-a-number\"");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.fx");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
  EXPECT_NE(error->message.find("类型不正确"), std::string::npos);
}

// ---------- 枚举值 ----------

TEST(Settings, RejectsUnsupportedCameraType) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  type: PinholeRGBD", "  type: Stereo");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Camera.type");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kUnsupportedValue);
  EXPECT_NE(error->message.find("Stereo"), std::string::npos);
}

TEST(Settings, RejectsUnsupportedDataSourceType) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  type: TUM_RGBD", "  type: RealSense");
  const SettingsErrors errors = loadErr(broken);
  ASSERT_NE(findError(errors, "DataSource.type"), nullptr) << describeErrors(errors);
}

TEST(Settings, RejectsUnknownLogLevel) {
  std::string broken = std::string(kValidConfig);
  broken = replaceOnce(std::move(broken), "  logLevel: info", "  logLevel: chatty");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Output.logLevel");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kUnsupportedValue);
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

// ---------- 错误文本 ----------

TEST(Settings, ErrorDescriptionContainsFieldAndReason) {
  const SettingsError error{SettingsErrorCode::kInvalidValue, "Camera.fx", "取值非法"};
  const std::string text = error.describe();
  EXPECT_NE(text.find("Camera.fx"), std::string::npos);
  EXPECT_NE(text.find("取值非法"), std::string::npos);

  const SettingsError fileLevel{SettingsErrorCode::kFileNotFound, "", "找不到文件"};
  EXPECT_EQ(fileLevel.describe(), "找不到文件") << "文件级错误不应出现空的 [] 前缀";
}

TEST(Settings, DescribeErrorsListsEveryEntry) {
  const SettingsErrors errors = {
      SettingsError{SettingsErrorCode::kInvalidValue, "Camera.fx", "第一个问题"},
      SettingsError{SettingsErrorCode::kMissingField, "Tracking.minInliers", "第二个问题"},
  };
  const std::string text = describeErrors(errors);
  EXPECT_NE(text.find("2 处"), std::string::npos);
  EXPECT_NE(text.find("Camera.fx"), std::string::npos);
  EXPECT_NE(text.find("Tracking.minInliers"), std::string::npos);
}

}  // namespace
}  // namespace sfc_slam::io
