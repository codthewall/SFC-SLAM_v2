/**
 * @file test_settings.cpp
 * @brief 配置加载验收（一）：正常加载、文件级错误、错误文本格式。
 *
 * 字段取值校验（fx=0、nnRatio=1.4、枚举值等）在 test_settings_validation.cpp。
 * 基准 YAML、临时文件与辅助函数在 settings_fixture.h，两个文件共用。
 */

#include <gtest/gtest.h>

#include <string>
#include <variant>

#include "io/settings.h"
#include "settings_fixture.h"

namespace sfc_slam::io {
namespace {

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
  EXPECT_EQ(settings.orbExtractor.relaxedFastThreshold, 12);

  EXPECT_DOUBLE_EQ(settings.featureMatcher.nnRatio, 0.7);
  EXPECT_EQ(settings.featureMatcher.maxHammingDistance, 64);
  EXPECT_DOUBLE_EQ(settings.featureMatcher.ransacThreshold, 3.0);
  EXPECT_EQ(settings.featureMatcher.ransacMaxIterations, 1000);
  EXPECT_DOUBLE_EQ(settings.featureMatcher.ransacConfidence, 0.99);

  EXPECT_EQ(settings.tracking.motionModelWindow, 2);
  EXPECT_DOUBLE_EQ(settings.tracking.pnpReprojectionError, 4.0);
  EXPECT_EQ(settings.tracking.pnpIterations, 200);
  EXPECT_EQ(settings.tracking.minInliers, 30);
  EXPECT_DOUBLE_EQ(settings.tracking.matchSearchRadius, 20.0);
  EXPECT_DOUBLE_EQ(settings.tracking.matchRatioTest, 0.75);
  EXPECT_EQ(settings.tracking.minFramesBetweenKeyFrames, 20);
  EXPECT_EQ(settings.tracking.maxFramesBetweenKeyFrames, 30);
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMaxTrackedRatio, 0.9);
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMinInlierRatio, 0.25);
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameEmergencyTrackedRatio, 0.25);
  EXPECT_EQ(settings.tracking.keyFrameMinInlierCount, 20);
  // 这两项是后加的可选字段，基准 YAML 故意不写：缺项时必须落到默认值，
  // 否则所有旧配置文件都会在升级后打不开。
  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMinParallaxDeg, 2.0);
  EXPECT_EQ(settings.tracking.localMapKeyFrames, 10);

  EXPECT_DOUBLE_EQ(settings.localMapping.minParallaxDeg, 1.0);
  EXPECT_DOUBLE_EQ(settings.localMapping.maxReprojectionError, 4.0);
  EXPECT_EQ(settings.localMapping.minObservations, 1);
  EXPECT_TRUE(settings.localMapping.useMeasuredDepth);
  EXPECT_FALSE(settings.localMapping.asyncLocalBa);
  EXPECT_DOUBLE_EQ(settings.localMapping.redundantKeyFrameRatio, 0.9);

  EXPECT_EQ(settings.optimization.maxIterations, 20);
  EXPECT_DOUBLE_EQ(settings.optimization.convergenceThreshold, 0.001);
  EXPECT_DOUBLE_EQ(settings.optimization.lambdaInitial, 0.00001);
  EXPECT_DOUBLE_EQ(settings.optimization.depthSigmaMeters, 0.005);
  EXPECT_DOUBLE_EQ(settings.optimization.depthHuberMeters, 0.05);
  // depthOutlierMeters / gravityPriorEnabled 是后加的可选字段，基准 YAML 故意不写：
  // 缺项时必须落到「不改变既有序列行为」的那一侧（都是关闭），否则旧配置升级后
  // 悄悄改掉精度（fr1_desk2 实测 ATE 0.0617 → 0.0674）。
  EXPECT_DOUBLE_EQ(settings.optimization.depthOutlierMeters, 0.0);
  EXPECT_FALSE(settings.optimization.gravityPriorEnabled);
  EXPECT_FALSE(settings.optimization.verbose);

  EXPECT_EQ(settings.dataSource.type, "TUM_RGBD");
  EXPECT_EQ(settings.dataSource.datasetPath, "data/rgbd_dataset_freiburg1_xyz");
  EXPECT_TRUE(settings.dataSource.associationsFile.empty());
  EXPECT_FALSE(settings.dataSource.throttle);

  EXPECT_EQ(settings.output.trajectoryPath, "results/trajectory.txt");
  EXPECT_EQ(settings.output.logPath, "results/logs");
  EXPECT_EQ(settings.output.logLevel, "info");
}

TEST(Settings, LoadsOptionalTrackingFieldsWhenPresent) {
  // 可选字段一旦写了就必须真的生效：否则调参时 sed 改了 YAML 而程序还在用默认值，
  // 只会得到「怎么调都不动」的假象。
  const std::string config =
      replaceOnce(std::string(kValidConfig), "  keyFrameMinInlierCount: 20",
                  "  keyFrameMinInlierCount: 20\n  keyFrameMinParallaxDeg: 3.5\n"
                  "  localMapKeyFrames: 24");
  const Settings settings = loadOk(config);

  EXPECT_DOUBLE_EQ(settings.tracking.keyFrameMinParallaxDeg, 3.5);
  EXPECT_EQ(settings.tracking.localMapKeyFrames, 24);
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
                                             "  depthSigmaMeters: 0.005\n"
                                             "  depthHuberMeters: 0.05\n"
                                             "  verbose: false\n",
                  "");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Optimization");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kMissingField);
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

TEST(Settings, RelaxedFastThresholdDefaultsWhenAbsent) {
  // relaxedFAST 是后加的可选字段：旧配置缺项时取代码默认 12，不能因为缺字段加载失败。
  const Settings settings = loadOk(kValidConfig);
  EXPECT_EQ(settings.orbExtractor.relaxedFastThreshold, 12);
}

TEST(Settings, LoadsOptionalRelaxedFastThreshold) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  minThFAST: 7", "  minThFAST: 7\n  relaxedFAST: 9");
  const Settings settings = loadOk(injected);
  EXPECT_EQ(settings.orbExtractor.relaxedFastThreshold, 9);
}

TEST(Settings, LoadsOptionalDepthOutlierMeters) {
  // 硬门写进 YAML 就必须真的生效（两条序列的取值相反，靠配置文件区分）。
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                  "  depthHuberMeters: 0.05\n  depthOutlierMeters: 0.45");
  const Settings settings = loadOk(injected);
  EXPECT_DOUBLE_EQ(settings.optimization.depthOutlierMeters, 0.45);
}

TEST(Settings, LoadsOptionalDepthSigmaRelativeMeters) {
  // 相对项决定 σ 随距离怎么长，直接改 BA 里谁说了算，必须能从 YAML 单独配。
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                  "  depthHuberMeters: 0.05\n  depthSigmaRelativeMeters: 0.012");
  const Settings settings = loadOk(injected);
  EXPECT_DOUBLE_EQ(settings.optimization.depthSigmaRelativeMeters, 0.012);
  // 缺省时必须是「与旧实现一致」的 0（R-034）。
  EXPECT_DOUBLE_EQ(loadOk(std::string(kValidConfig)).optimization.depthSigmaRelativeMeters, 0.0);
}

TEST(Settings, RejectsNegativeDepthSigmaRelativeMeters) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                  "  depthHuberMeters: 0.05\n  depthSigmaRelativeMeters: -0.01");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Optimization.depthSigmaRelativeMeters");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, LoadsOptionalDepthSigmaQuadraticMeters) {
  // 平方项决定 σ 在 2 m 以外怎么长，与线性项分开配，才能在 A/B 里独立归零。
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                  "  depthHuberMeters: 0.05\n  depthSigmaQuadraticMeters: 0.008");
  const Settings settings = loadOk(injected);
  EXPECT_DOUBLE_EQ(settings.optimization.depthSigmaQuadraticMeters, 0.008);
  // 缺省时必须是「与旧实现一致」的 0（R-034）。
  EXPECT_DOUBLE_EQ(loadOk(std::string(kValidConfig)).optimization.depthSigmaQuadraticMeters, 0.0);
}

TEST(Settings, RejectsNegativeDepthSigmaQuadraticMeters) {
  const std::string broken =
      replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                  "  depthHuberMeters: 0.05\n  depthSigmaQuadraticMeters: -0.001");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Optimization.depthSigmaQuadraticMeters");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, LoadsOptionalGravityPriorFlag) {
  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityPriorEnabled: true\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.optimization.gravityPriorEnabled);
}

TEST(Settings, LoadsOptionalGravityRefineGate) {
  // 精修门决定「簇里哪些帧还能进观测集」，是收紧 σ 的前置条件，必须能从配置改。
  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityRefineDegrees: 3.5\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_DOUBLE_EQ(settings.optimization.gravityRefineDegrees, 3.5);
}

TEST(Settings, RejectsNegativeGravityRefineGate) {
  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityRefineDegrees: -1.0\n  verbose: false");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "Optimization.gravityRefineDegrees");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

/// 抽帧步长决定局部窗口里能拿到几个平面样本，是「先验装不装得上」的直接原因。
/// 窗口大小此前是编译期常量（10），改成配置后才能测得动它对漂移的影响。
TEST(Settings, LoadsOptionalCovisibleWindowSize) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_EQ(defaults.localMapping.maxCovisibleKeyFrames, 10U);

  const std::string injected = replaceOnce(std::string(kValidConfig), "  minObservations: 1",
                                           "  minObservations: 1\n  maxCovisibleKeyFrames: 20");
  const Settings settings = loadOk(injected);
  EXPECT_EQ(settings.localMapping.maxCovisibleKeyFrames, 20U);
}

TEST(Settings, RejectsNonPositiveCovisibleWindowSize) {
  // 读进 int 再转 size_t：不加校验的话 0 会让窗口只剩当前帧、-1 会变成天文数字。
  const std::string zeroed = replaceOnce(std::string(kValidConfig), "  minObservations: 1",
                                         "  minObservations: 1\n  maxCovisibleKeyFrames: 0");
  const SettingsErrors errors = loadErr(zeroed);
  const SettingsError* error = findError(errors, "LocalMapping.maxCovisibleKeyFrames");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, LoadsOptionalGravityFrameStride) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_EQ(defaults.optimization.gravityFrameStride, 2);

  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityFrameStride: 1\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_EQ(settings.optimization.gravityFrameStride, 1);
}

TEST(Settings, RejectsNonPositiveGravityFrameStride) {
  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityFrameStride: 0\n  verbose: false");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "Optimization.gravityFrameStride");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, LoadsOptionalLocalBaGravitySwitches) {  // 两个开关都是序列相关的 gauge 选择，必须能从配置改；默认必须关。
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_FALSE(defaults.optimization.localBaGravityPriorEnabled);
  EXPECT_FALSE(defaults.optimization.localBaPinOldestKeyFrame);

  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  verbose: false",
                  "  localBaGravityPriorEnabled: true\n  localBaPinOldestKeyFrame: true\n"
                  "  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.optimization.localBaGravityPriorEnabled);
  EXPECT_TRUE(settings.optimization.localBaPinOldestKeyFrame);
}

/// 平面提取是否先切连通域：fr2_desk 上关 0.082558、开 0.080026，必须能从配置改。
TEST(Settings, LoadsOptionalPlaneSegmentation) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_FALSE(defaults.optimization.gravityPlaneSegmentation);

  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  gravityPlaneSegmentation: true\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.optimization.gravityPlaneSegmentation);
}

/// 深度通道标定系数：默认 1.0（完全信任数据集的 depthScale），可逐序列覆盖。
TEST(Settings, LoadsOptionalDepthScaleCorrection) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_DOUBLE_EQ(defaults.camera.depthScaleCorrection, 1.0);

  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  depthScale: 5000.0",
                  "  depthScale: 5000.0\n  depthScaleCorrection: 0.9625");
  const Settings settings = loadOk(injected);
  EXPECT_DOUBLE_EQ(settings.camera.depthScaleCorrection, 0.9625);
}

TEST(Settings, RejectsNonPositiveDepthScaleCorrection) {
  const std::string text =
      replaceOnce(std::string(kValidConfig), "  depthScale: 5000.0",
                  "  depthScale: 5000.0\n  depthScaleCorrection: 0.0");
  const SettingsErrors errors = loadErr(text);
  const SettingsError* error = findError(errors, "Camera.depthScaleCorrection");
  ASSERT_NE(error, nullptr);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

/// 后端消融开关：关掉局部/全局 BA 才能量出「每一层各自贡献多少精度」。
TEST(Settings, LoadsOptionalPipelineSwitches) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_TRUE(defaults.optimization.localBaEnabled);
  EXPECT_TRUE(defaults.optimization.globalBaEnabled);

  const std::string injected =
      replaceOnce(std::string(kValidConfig), "  verbose: false",
                  "  localBaEnabled: false\n  globalBaEnabled: false\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_FALSE(settings.optimization.localBaEnabled);
  EXPECT_FALSE(settings.optimization.globalBaEnabled);
}

/// 借历史关键帧投票能把窗口 3–9 个样本抬到能分出胜负的量级；0 表示不借。
TEST(Settings, LoadsOptionalLocalBaGravityContextKeyFrames) {
  const Settings defaults = loadOk(std::string(kValidConfig));
  EXPECT_EQ(defaults.optimization.localBaGravityContextKeyFrames, 0);

  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  localBaGravityContextKeyFrames: 40\n  verbose: false");
  const Settings settings = loadOk(injected);
  EXPECT_EQ(settings.optimization.localBaGravityContextKeyFrames, 40);
}

TEST(Settings, RejectsNegativeLocalBaGravityContextKeyFrames) {
  const std::string injected = replaceOnce(std::string(kValidConfig), "  verbose: false",
                                           "  localBaGravityContextKeyFrames: -1\n  verbose: false");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "Optimization.localBaGravityContextKeyFrames");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, SequenceConfigsOptIntoWhatHelpsThem) {  // 仓库自带的两份序列配置代表了「同一份代码、两套取舍」：
  // fr2_desk 打开深度硬门与重力先验（实测各 −1~6%），fr1_desk2 保持关闭。
  const auto loadPath = [](const std::string& path) {
    const SettingsResult result = loadSettings(path);
    EXPECT_TRUE(std::holds_alternative<Settings>(result))
        << (std::holds_alternative<SettingsErrors>(result)
                ? describeErrors(std::get<SettingsErrors>(result))
                : std::string{});
    return std::holds_alternative<Settings>(result) ? std::get<Settings>(result) : Settings{};
  };

  const Settings fr2 = loadPath(std::string(SFC_SOURCE_DIR) + "/config/tum_freiburg2_desk.yaml");
  // 深度硬门在本树上对 fr2 是微负收益（0.3 → 85.706 mm、0.0 → 85.455 mm），故关；
  // 重力先验是唯一稳定为正的序列级开关（关掉 85.455 → 86.874 mm），且 σ 收到 1°
  // 只在精修开启时为正（85.026 mm），所以两份取值必须同时锁在配置里。
  EXPECT_DOUBLE_EQ(fr2.optimization.depthOutlierMeters, 0.0);
  EXPECT_TRUE(fr2.optimization.gravityPriorEnabled);
  EXPECT_DOUBLE_EQ(fr2.optimization.gravitySigmaDegrees, 2.0);
  EXPECT_DOUBLE_EQ(fr2.optimization.gravityRefineDegrees, 2.0);
  // 局部 BA 侧的 gauge 取舍同样按序列：fr2 钉最老帧 + 挂重力边（0.0850 → 0.0803），
  // fr1 两样都关（只钉最老帧时 0.0617 → 0.0903，纯负）。
  EXPECT_TRUE(fr2.optimization.localBaPinOldestKeyFrame);
  EXPECT_TRUE(fr2.optimization.localBaGravityPriorEnabled);

  const Settings fr1 = loadPath(std::string(SFC_SOURCE_DIR) + "/config/tum_freiburg1_desk2.yaml");
  EXPECT_DOUBLE_EQ(fr1.optimization.depthOutlierMeters, 0.0);
  EXPECT_FALSE(fr1.optimization.gravityPriorEnabled);
  EXPECT_FALSE(fr1.optimization.localBaPinOldestKeyFrame);
  EXPECT_FALSE(fr1.optimization.localBaGravityPriorEnabled);
}

TEST(Settings, RejectsNegativeDepthOutlierMeters) {
  const std::string broken = replaceOnce(std::string(kValidConfig), "  depthHuberMeters: 0.05",
                                         "  depthHuberMeters: 0.05\n  depthOutlierMeters: -0.5");
  const SettingsErrors errors = loadErr(broken);
  const SettingsError* error = findError(errors, "Optimization.depthOutlierMeters");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

// ---------- 闭环段（可选整段） ----------

TEST(Settings, LoopClosureDefaultsWhenAbsent) {
  // 整段缺失时静默取默认 = 关闭，老配置因此不需要任何改动。
  const Settings settings = loadOk(kValidConfig);
  EXPECT_FALSE(settings.loopClosure.enabled);
  EXPECT_DOUBLE_EQ(settings.loopClosure.candidateRadiusMeters, 0.8);
  EXPECT_EQ(settings.loopClosure.minKeyFrameGap, 15);
  EXPECT_EQ(settings.loopClosure.minCorrespondences, 60);
  EXPECT_EQ(settings.loopClosure.minInliers, 40);
  EXPECT_DOUBLE_EQ(settings.loopClosure.minInlierRatio, 0.5);
  EXPECT_DOUBLE_EQ(settings.loopClosure.minDriftMeters, 0.03);
  EXPECT_DOUBLE_EQ(settings.loopClosure.maxDriftMeters, 0.8);
}

TEST(Settings, LoadsExplicitLoopClosureSection) {
  const std::string injected = replaceOnce(
      std::string(kValidConfig), "Output:",
      "LoopClosure:\n  enabled: true\n  candidateRadiusMeters: 0.6\n  minKeyFrameGap: 20\n"
      "  minCorrespondences: 80\n  minInliers: 55\n  minInlierRatio: 0.6\n  ratioTest: 0.75\n"
      "  maxHammingDistance: 70\n  minDriftMeters: 0.05\n  maxDriftMeters: 0.5\nOutput:");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.loopClosure.enabled);
  EXPECT_DOUBLE_EQ(settings.loopClosure.candidateRadiusMeters, 0.6);
  EXPECT_EQ(settings.loopClosure.minKeyFrameGap, 20);
  EXPECT_EQ(settings.loopClosure.minCorrespondences, 80);
  EXPECT_EQ(settings.loopClosure.minInliers, 55);
  EXPECT_DOUBLE_EQ(settings.loopClosure.minInlierRatio, 0.6);
  EXPECT_DOUBLE_EQ(settings.loopClosure.ratioTest, 0.75);
  EXPECT_EQ(settings.loopClosure.maxHammingDistance, 70);
  EXPECT_DOUBLE_EQ(settings.loopClosure.minDriftMeters, 0.05);
  EXPECT_DOUBLE_EQ(settings.loopClosure.maxDriftMeters, 0.5);
}

TEST(Settings, PartialLoopClosureSectionKeepsDefaultsForTheRest) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:", "LoopClosure:\n  enabled: true\nOutput:");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.loopClosure.enabled);
  EXPECT_DOUBLE_EQ(settings.loopClosure.candidateRadiusMeters, 0.8) << "只写的字段之外的都取默认";
}

TEST(Settings, LoopClosureSelectionKnobsDefaultOff) {  // 两个新旋钮默认取历史行为：选第一个通过的、不确认。
  const Settings settings = loadOk(kValidConfig);
  EXPECT_FALSE(settings.loopClosure.selectBestCandidate);
  EXPECT_EQ(settings.loopClosure.confirmationAttempts, 1);
  EXPECT_EQ(settings.loopClosure.confirmationGap, 15);
}

TEST(Settings, LoadsLoopClosureSelectionKnobs) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:",
                  "LoopClosure:\n  enabled: true\n  selectBestCandidate: true\n"
                  "  confirmationAttempts: 3\n  confirmationGap: 25\nOutput:");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.loopClosure.selectBestCandidate);
  EXPECT_EQ(settings.loopClosure.confirmationAttempts, 3);
  EXPECT_EQ(settings.loopClosure.confirmationGap, 25);
}

TEST(Settings, RejectsNonPositiveConfirmationAttempts) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:",
                  "LoopClosure:\n  enabled: true\n  confirmationAttempts: 0\nOutput:");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "LoopClosure.confirmationAttempts");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}


// ---------- 精度诊断开关（Diagnostics 段整段可选） ----------

TEST(Settings, DiagnosticsDefaultsToAllOff) {  // 整段缺失时必须是全关、4 px、8x6，否则老配置会平白多出一段遍历开销。
  const Settings settings = loadOk(kValidConfig);
  EXPECT_FALSE(settings.diagnostics.frontendResiduals);
  EXPECT_DOUBLE_EQ(settings.diagnostics.inlierThresholdPixels, 4.0);
  EXPECT_EQ(settings.diagnostics.gridColumns, 8);
  EXPECT_EQ(settings.diagnostics.gridRows, 6);
}

TEST(Settings, LoadsDiagnosticsSection) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:",
                  "Diagnostics:\n  frontendResiduals: true\n  inlierThresholdPixels: 2.5\n"
                  "  gridColumns: 4\n  gridRows: 3\nOutput:");
  const Settings settings = loadOk(injected);
  EXPECT_TRUE(settings.diagnostics.frontendResiduals);
  EXPECT_DOUBLE_EQ(settings.diagnostics.inlierThresholdPixels, 2.5);
  EXPECT_EQ(settings.diagnostics.gridColumns, 4);
  EXPECT_EQ(settings.diagnostics.gridRows, 3);
}

TEST(Settings, RejectsNonPositiveDiagnosticsThreshold) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:",
                  "Diagnostics:\n  frontendResiduals: true\n  inlierThresholdPixels: 0.0\nOutput:");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "Diagnostics.inlierThresholdPixels");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

TEST(Settings, RejectsZeroDiagnosticsGridColumns) {
  const std::string injected =
      replaceOnce(std::string(kValidConfig), "Output:",
                  "Diagnostics:\n  frontendResiduals: true\n  gridColumns: 0\nOutput:");
  const SettingsErrors errors = loadErr(injected);
  const SettingsError* error = findError(errors, "Diagnostics.gridColumns");
  ASSERT_NE(error, nullptr) << describeErrors(errors);
  EXPECT_EQ(error->code, SettingsErrorCode::kInvalidValue);
}

}  // namespace
}  // namespace sfc_slam::io
