#include "io/settings.h"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <fmt/format.h>
#include <string>
#include <utility>

namespace sfc_slam::io {

namespace {

/// 错误收集器：把每个字段的读取结果写回 Settings，同时累积错误。
///
/// 用累加器而不是「遇错即抛」是因为配置错误往往不止一处（换了数据集少写几个
/// 字段），一次报全比逐条试错快得多。
class Reader {
 public:
  Reader(const YAML::Node& root, SettingsErrors& errors) : mRoot(root), mErrors(errors) {}

  /// 读取嵌套节点，缺失时记一条 kMissingField 并返回空节点。
  [[nodiscard]] YAML::Node section(const std::string& name) {
    const YAML::Node node = mRoot[name];
    if (!node || !node.IsMap()) {
      mErrors.push_back(SettingsError{SettingsErrorCode::kMissingField, name,
                                      fmt::format("缺少配置段 '{}'（必须是映射）", name)});
      return YAML::Node(YAML::NodeType::Map);
    }
    return node;
  }

  /**
   * @brief 读一个必填标量字段。
   * @tparam T 目标类型（double / int / bool / std::string）。
   */
  template <typename T>
  [[nodiscard]] T require(const YAML::Node& parent, const std::string& prefix,
                          const std::string& key, T fallback) {
    const std::string path = prefix.empty() ? key : prefix + "." + key;
    const YAML::Node node = parent[key];
    if (!node) {
      mErrors.push_back(SettingsError{SettingsErrorCode::kMissingField, path,
                                      fmt::format("缺少必填字段 '{}'", path)});
      return fallback;
    }
    try {
      return node.as<T>();
    } catch (const YAML::Exception& exception) {
      mErrors.push_back(SettingsError{
          SettingsErrorCode::kInvalidValue, path,
          fmt::format("字段 '{}' 类型不正确：{}", path, exception.what())});
      return fallback;
    }
  }

  /// 记录一条已经由调用方判定的取值错误。
  void invalid(const std::string& field, std::string message) {
    mErrors.push_back(
        SettingsError{SettingsErrorCode::kInvalidValue, field, std::move(message)});
  }

  /// 记录一条枚举值不支持的错误。
  void unsupported(const std::string& field, std::string message) {
    mErrors.push_back(
        SettingsError{SettingsErrorCode::kUnsupportedValue, field, std::move(message)});
  }

  /**
   * @brief 读一个**可选**标量字段：缺失时静默返回 `fallback`，不做错误记录。
   *
   * 用途是新加入的调参项：新字段一旦设为必填，所有旧配置（含测试里内联的
   * YAML 片段）都会立刻报 kMissingField，等于用「补字段」这道手续卡住升级。
   * 只要缺省值本身是一个安全的选择，可选读取就是更合适的形式。
   *
   * @return 字段存在且类型正确时返回其值，否则返回 `fallback`。
   */
  template <typename T>
  [[nodiscard]] T optional(const YAML::Node& parent, const std::string& prefix,
                           const std::string& key, T fallback) {
    const std::string path = prefix.empty() ? key : prefix + "." + key;
    const YAML::Node node = parent[key];
    if (!node) {
      return fallback;
    }
    try {
      return node.as<T>();
    } catch (const YAML::Exception& exception) {
      mErrors.push_back(SettingsError{
          SettingsErrorCode::kInvalidValue, path,
          fmt::format("字段 '{}' 类型不正确：{}", path, exception.what())});
      return fallback;
    }
  }

  /**
   * @brief 读一个**可选配置段**：缺失时返回空映射且不记错误。
   *
   * 与 `section()` 的区别只在于「缺失是否算错」。用于整段都是后加入的功能
   * （如闭环）：旧配置文件里没有这一段时应当静默走默认值，而不是加载失败。
   */
  [[nodiscard]] YAML::Node optionalSection(const std::string& name) {
    const YAML::Node node = mRoot[name];
    if (!node || !node.IsMap()) {
      return YAML::Node(YAML::NodeType::Map);
    }
    return node;
  }

 private:
  const YAML::Node& mRoot;
  SettingsErrors& mErrors;
};

/// 校验一个 double 字段落在 (lower, upper) 开区间内。
void checkRange(Reader& reader, const std::string& field, double value, double lower,
                double upper, const char* unitHint) {
  if (!(value > lower) || !(value < upper)) {
    reader.invalid(field, fmt::format("字段 '{}' 取值 {} 超出允许范围 ({}, {}){}", field, value,
                                      lower, upper, unitHint));
  }
}

/// 校验一个 int 字段 >= lower。
///
/// 刻意与浮点版本分成不同名字而不做成重载：`checkAtLeast(field, 1e-9)` 这种调用
/// 会被隐式转成 int 0，静默放过负值。
void checkIntAtLeast(Reader& reader, const std::string& field, int value, int lower) {
  if (value < lower) {
    reader.invalid(field, fmt::format("字段 '{}' 取值 {} 小于下限 {}", field, value, lower));
  }
}

/// 校验一个 double 字段 >= lower。
void checkDoubleAtLeast(Reader& reader, const std::string& field, double value, double lower) {
  if (!(value >= lower)) {
    reader.invalid(field, fmt::format("字段 '{}' 取值 {} 小于下限 {}", field, value, lower));
  }
}

/// 读相机段。
CameraSettings readCamera(Reader& reader) {
  CameraSettings camera;
  const YAML::Node section = reader.section("Camera");
  const std::string prefix = "Camera";

  camera.type = reader.require<std::string>(section, prefix, "type", camera.type);
  if (camera.type != "PinholeRGBD") {
    reader.unsupported(prefix + ".type",
                       fmt::format("相机类型 '{}' 未支持；首版只接受 'PinholeRGBD'", camera.type));
  }

  camera::CameraIntrinsics& intrinsics = camera.intrinsics;
  intrinsics.fx = reader.require<double>(section, prefix, "fx", 0.0);
  intrinsics.fy = reader.require<double>(section, prefix, "fy", 0.0);
  intrinsics.cx = reader.require<double>(section, prefix, "cx", 0.0);
  intrinsics.cy = reader.require<double>(section, prefix, "cy", 0.0);
  intrinsics.k1 = reader.require<double>(section, prefix, "k1", 0.0);
  intrinsics.k2 = reader.require<double>(section, prefix, "k2", 0.0);
  intrinsics.p1 = reader.require<double>(section, prefix, "p1", 0.0);
  intrinsics.p2 = reader.require<double>(section, prefix, "p2", 0.0);
  intrinsics.k3 = reader.require<double>(section, prefix, "k3", 0.0);
  camera.depthScale = reader.require<double>(section, prefix, "depthScale", 0.0);
  camera.depthScaleCorrection =
      reader.optional<double>(section, prefix, "depthScaleCorrection", 1.0);
  camera.depthMin = reader.require<double>(section, prefix, "depthMin", 0.0);
  camera.depthMax = reader.require<double>(section, prefix, "depthMax", 0.0);
  intrinsics.width = reader.require<int>(section, prefix, "width", 0);
  intrinsics.height = reader.require<int>(section, prefix, "height", 0);
  camera.fps = reader.require<double>(section, prefix, "fps", 0.0);

  checkRange(reader, prefix + ".fx", intrinsics.fx, 0.0, 1e6, "，单位像素");
  checkRange(reader, prefix + ".fy", intrinsics.fy, 0.0, 1e6, "，单位像素");
  checkRange(reader, prefix + ".depthScale", camera.depthScale, 0.0, 1e9, "，必须为正");
  checkRange(reader, prefix + ".depthScaleCorrection", camera.depthScaleCorrection, 0.0, 1e3,
             "，必须为正");
  checkIntAtLeast(reader, prefix + ".width", intrinsics.width, 1);
  checkIntAtLeast(reader, prefix + ".height", intrinsics.height, 1);
  checkDoubleAtLeast(reader, prefix + ".fps", camera.fps, 1e-9);
  // 主点必须落在图像范围内：落在外面意味着内参和分辨率不是同一套标定。
  if (intrinsics.width > 0 &&
      (intrinsics.cx < 0.0 || intrinsics.cx >= static_cast<double>(intrinsics.width))) {
    reader.invalid(prefix + ".cx",
                   fmt::format("主点 cx={} 落在图像宽度 {} 之外", intrinsics.cx, intrinsics.width));
  }
  if (intrinsics.height > 0 &&
      (intrinsics.cy < 0.0 || intrinsics.cy >= static_cast<double>(intrinsics.height))) {
    reader.invalid(prefix + ".cy",
                   fmt::format("主点 cy={} 落在图像高度 {} 之外", intrinsics.cy, intrinsics.height));
  }
  if (!(camera.depthMax > camera.depthMin)) {
    reader.invalid(prefix + ".depthMax",
                   fmt::format("深度上限 {} 必须大于下限 {}", camera.depthMax, camera.depthMin));
  }

  return camera;
}

/// 读 ORB 提取段。
features::OrbExtractorConfig readOrb(Reader& reader) {
  features::OrbExtractorConfig orb;
  const YAML::Node section = reader.section("ORBExtractor");
  const std::string prefix = "ORBExtractor";

  orb.nFeatures = reader.require<int>(section, prefix, "nFeatures", orb.nFeatures);
  orb.nLevels = reader.require<int>(section, prefix, "nLevels", orb.nLevels);
  orb.scaleFactor = reader.require<double>(section, prefix, "scaleFactor", orb.scaleFactor);
  orb.fastThreshold = reader.require<int>(section, prefix, "iniThFAST", orb.fastThreshold);
  orb.minFastThreshold = reader.require<int>(section, prefix, "minThFAST", orb.minFastThreshold);
  orb.gridCellSize = reader.require<int>(section, prefix, "gridCellSize", orb.gridCellSize);
  // 降级阈值是后加的可选字段：缺项时取默认 12，旧配置不需要同步修改。
  orb.subpixelRefineWindow =
      reader.optional<int>(section, prefix, "subpixelRefineWindow", orb.subpixelRefineWindow);
  orb.relaxedFastThreshold =
      reader.optional<int>(section, prefix, "relaxedFAST", orb.relaxedFastThreshold);

  checkIntAtLeast(reader, prefix + ".nFeatures", orb.nFeatures, 1);
  checkIntAtLeast(reader, prefix + ".nLevels", orb.nLevels, 1);
  checkRange(reader, prefix + ".scaleFactor", orb.scaleFactor, 1.0, 4.0, "，必须大于 1");
  checkIntAtLeast(reader, prefix + ".iniThFAST", orb.fastThreshold, 1);
  checkIntAtLeast(reader, prefix + ".minThFAST", orb.minFastThreshold, 1);
  checkIntAtLeast(reader, prefix + ".gridCellSize", orb.gridCellSize, 0);
  if (orb.minFastThreshold > orb.fastThreshold) {
    reader.invalid(prefix + ".minThFAST",
                   fmt::format("最小阈值 {} 不应大于初始阈值 {}", orb.minFastThreshold,
                               orb.fastThreshold));
  }
  checkIntAtLeast(reader, prefix + ".relaxedFAST", orb.relaxedFastThreshold, 1);
  if (orb.subpixelRefineWindow < 0) {
    reader.invalid(prefix + ".subpixelRefineWindow",
                   fmt::format("亚像素精化窗口半径 {} 不能为负（0 表示关闭）",
                               orb.subpixelRefineWindow));
  }
  if (orb.relaxedFastThreshold > orb.fastThreshold) {
    reader.invalid(prefix + ".relaxedFAST",
                   fmt::format("降级阈值 {} 不应大于 iniThFAST {}：降级只能更宽松",
                               orb.relaxedFastThreshold, orb.fastThreshold));
  }

  return orb;
}

/// 读匹配器段。
features::FeatureMatcherConfig readMatcher(Reader& reader) {
  features::FeatureMatcherConfig matcher;
  const YAML::Node section = reader.section("FeatureMatcher");
  const std::string prefix = "FeatureMatcher";

  matcher.nnRatio = reader.require<double>(section, prefix, "nnRatio", matcher.nnRatio);
  matcher.maxHammingDistance =
      reader.require<int>(section, prefix, "maxHammingDistance", matcher.maxHammingDistance);
  matcher.ransacThreshold =
      reader.require<double>(section, prefix, "ransacThreshold", matcher.ransacThreshold);
  matcher.ransacMaxIterations = reader.require<int>(section, prefix, "ransacMaxIterations",
                                                    matcher.ransacMaxIterations);
  matcher.ransacConfidence =
      reader.require<double>(section, prefix, "ransacConfidence", matcher.ransacConfidence);

  checkRange(reader, prefix + ".nnRatio", matcher.nnRatio, 0.0, 1.0 + 1e-12, "，应在 (0, 1]");
  checkIntAtLeast(reader, prefix + ".maxHammingDistance", matcher.maxHammingDistance, 0);
  checkDoubleAtLeast(reader, prefix + ".ransacThreshold", matcher.ransacThreshold, 1e-9);
  checkIntAtLeast(reader, prefix + ".ransacMaxIterations", matcher.ransacMaxIterations, 1);
  checkRange(reader, prefix + ".ransacConfidence", matcher.ransacConfidence, 0.0, 1.0, "，应在 (0, 1)");

  return matcher;
}

/// 读跟踪段。
TrackingSettings readTracking(Reader& reader) {
  TrackingSettings tracking;
  const YAML::Node section = reader.section("Tracking");
  const std::string prefix = "Tracking";

  tracking.motionModelWindow =
      reader.require<int>(section, prefix, "motionModelWindow", tracking.motionModelWindow);
  tracking.pnpReprojectionError =
      reader.require<double>(section, prefix, "pnpReprojectionError", tracking.pnpReprojectionError);
  tracking.pnpIterations = reader.require<int>(section, prefix, "pnpIterations", tracking.pnpIterations);
  tracking.pnpConfidence = reader.require<double>(section, prefix, "pnpConfidence", tracking.pnpConfidence);
  tracking.minInliers = reader.require<int>(section, prefix, "minInliers", tracking.minInliers);
  tracking.matchSearchRadius = reader.require<double>(section, prefix, "matchSearchRadius",
                                                      tracking.matchSearchRadius);
  tracking.matchRatioTest =
      reader.require<double>(section, prefix, "matchRatioTest", tracking.matchRatioTest);
  // 历史 tie-break：后加的调参项，用可选读取；旧配置缺这一项时取默认 0（关闭）。
  tracking.matchTieBreakMargin = reader.optional<int>(section, prefix, "matchTieBreakMargin",
                                                      tracking.matchTieBreakMargin);
  tracking.maxMatchingDepthMeters = reader.optional<double>(
      section, prefix, "maxMatchingDepthMeters", tracking.maxMatchingDepthMeters);
  tracking.minPointObservationsForTracking = reader.optional<int>(
      section, prefix, "minPointObservationsForTracking", tracking.minPointObservationsForTracking);
  tracking.minFramesBetweenKeyFrames = reader.require<int>(
      section, prefix, "minFramesBetweenKeyFrames", tracking.minFramesBetweenKeyFrames);
  tracking.maxFramesBetweenKeyFrames = reader.require<int>(
      section, prefix, "maxFramesBetweenKeyFrames", tracking.maxFramesBetweenKeyFrames);
  tracking.keyFrameMaxTrackedRatio = reader.require<double>(section, prefix, "keyFrameMaxTrackedRatio",
                                                           tracking.keyFrameMaxTrackedRatio);
  tracking.keyFrameMinInlierRatio = reader.require<double>(section, prefix, "keyFrameMinInlierRatio",
                                                          tracking.keyFrameMinInlierRatio);
  tracking.keyFrameEmergencyTrackedRatio =
      reader.require<double>(section, prefix, "keyFrameEmergencyTrackedRatio",
                             tracking.keyFrameEmergencyTrackedRatio);
  tracking.keyFrameMinInlierCount = reader.require<int>(section, prefix, "keyFrameMinInlierCount",
                                                       tracking.keyFrameMinInlierCount);
  // 视差闸门是后加的调参项，用可选读取：旧配置缺这一项时取默认 2.0。
  tracking.keyFrameMinParallaxDeg = reader.optional<double>(
      section, prefix, "keyFrameMinParallaxDeg", tracking.keyFrameMinParallaxDeg);
  // 视差闸门的滞回带宽：同样是后加的可选项，缺省 0 = 关闭滞回（行为与旧版一致）。
  tracking.keyFrameParallaxHysteresisDeg = reader.optional<double>(
      section, prefix, "keyFrameParallaxHysteresisDeg", tracking.keyFrameParallaxHysteresisDeg);
  // c2 / c3 的滞回带宽：同一批可选项，缺省 0 = 关闭。
  tracking.keyFrameTrackedRatioHysteresis = reader.optional<double>(
      section, prefix, "keyFrameTrackedRatioHysteresis", tracking.keyFrameTrackedRatioHysteresis);
  tracking.keyFrameInlierRatioHysteresis = reader.optional<double>(
      section, prefix, "keyFrameInlierRatioHysteresis", tracking.keyFrameInlierRatioHysteresis);
  // 局部地图规模同属后加的调参项，同样可选读取。
  tracking.localMapKeyFrames =
      reader.optional<int>(section, prefix, "localMapKeyFrames", tracking.localMapKeyFrames);
  // 线段通道：整条新通道，缺省全关，旧配置不受影响（R-034）。
  tracking.lineChannelEnabled =
      reader.optional<bool>(section, prefix, "lineChannelEnabled", tracking.lineChannelEnabled);
  tracking.lineMinLengthPixels = reader.optional<double>(section, prefix, "lineMinLengthPixels",
                                                         tracking.lineMinLengthPixels);
  tracking.lineMaxSegments =
      reader.optional<int>(section, prefix, "lineMaxSegments", tracking.lineMaxSegments);
  tracking.lineRefinementMinLines = reader.optional<int>(
      section, prefix, "lineRefinementMinLines", tracking.lineRefinementMinLines);
  tracking.lineHuberDeltaPixels = reader.optional<double>(section, prefix, "lineHuberDeltaPixels",
                                                         tracking.lineHuberDeltaPixels);
  tracking.lineWeightScale =
      reader.optional<double>(section, prefix, "lineWeightScale", tracking.lineWeightScale);
  // 常速软先验同样是后加的调参项：旧配置缺这三项时取默认（开启、σ 3 cm / 1°）。
  tracking.motionPriorEnabled =
      reader.optional<bool>(section, prefix, "motionPriorEnabled", tracking.motionPriorEnabled);
  tracking.motionPriorTranslationSigmaMeters = reader.optional<double>(
      section, prefix, "motionPriorTranslationSigmaMeters",
      tracking.motionPriorTranslationSigmaMeters);
  tracking.motionPriorRotationSigmaDeg = reader.optional<double>(
      section, prefix, "motionPriorRotationSigmaDeg", tracking.motionPriorRotationSigmaDeg);

  checkIntAtLeast(reader, prefix + ".motionModelWindow", tracking.motionModelWindow, 1);
  checkDoubleAtLeast(reader, prefix + ".pnpReprojectionError", tracking.pnpReprojectionError, 1e-9);
  checkIntAtLeast(reader, prefix + ".pnpIterations", tracking.pnpIterations, 1);
  checkRange(reader, prefix + ".pnpConfidence", tracking.pnpConfidence, 0.0, 1.0, "，应在 (0, 1)");
  checkIntAtLeast(reader, prefix + ".minInliers", tracking.minInliers, 4);
  checkDoubleAtLeast(reader, prefix + ".matchSearchRadius", tracking.matchSearchRadius, 1e-9);
  // 比值检验的 0 是合法值（关闭检验），所以不能用 checkRange 的开区间。
  checkDoubleAtLeast(reader, prefix + ".matchRatioTest", tracking.matchRatioTest, 0.0);
  checkDoubleAtLeast(reader, prefix + ".maxMatchingDepthMeters", tracking.maxMatchingDepthMeters, 0.0);
  checkIntAtLeast(reader, prefix + ".minPointObservationsForTracking",
                  tracking.minPointObservationsForTracking, 1);
  if (tracking.matchRatioTest > 1.0) {
    reader.invalid(prefix + ".matchRatioTest",
                   fmt::format("字段 'Tracking.matchRatioTest' 取值 {} 大于 1，应落在 [0, 1]"
                               "（0 表示关闭比值检验）",
                               tracking.matchRatioTest));
  }
  checkIntAtLeast(reader, prefix + ".matchTieBreakMargin", tracking.matchTieBreakMargin, 0);
  // 强制上限必须不小于最小间隔：小于时 c1a 永远达不到，配置自相矛盾。
  if (tracking.maxFramesBetweenKeyFrames < tracking.minFramesBetweenKeyFrames) {
    reader.invalid(prefix + ".maxFramesBetweenKeyFrames",
                   fmt::format("强制插帧间隔 {} 小于最小间隔 {}", tracking.maxFramesBetweenKeyFrames,
                               tracking.minFramesBetweenKeyFrames));
  }
  checkRange(reader, prefix + ".keyFrameMaxTrackedRatio", tracking.keyFrameMaxTrackedRatio, 0.0,
             1.0 + 1e-12, "");
  checkRange(reader, prefix + ".keyFrameMinInlierRatio", tracking.keyFrameMinInlierRatio, 0.0,
             1.0 + 1e-12, "");
  checkRange(reader, prefix + ".keyFrameEmergencyTrackedRatio", tracking.keyFrameEmergencyTrackedRatio,
             0.0, 1.0 + 1e-12, "");
  // 绝对内点下限至少 4：少于 4 个点连 PnP 的 6 自由度都定不住。
  checkIntAtLeast(reader, prefix + ".keyFrameMinInlierCount", tracking.keyFrameMinInlierCount, 4);
  checkDoubleAtLeast(reader, prefix + ".keyFrameMinParallaxDeg", tracking.keyFrameMinParallaxDeg,
                     0.0);
  // 滞回带宽 0 合法（= 关闭）；负值会让带的下界高于上界，直接判非法。
  checkDoubleAtLeast(reader, prefix + ".keyFrameParallaxHysteresisDeg",
                     tracking.keyFrameParallaxHysteresisDeg, 0.0);
  checkDoubleAtLeast(reader, prefix + ".keyFrameTrackedRatioHysteresis",
                     tracking.keyFrameTrackedRatioHysteresis, 0.0);
  checkDoubleAtLeast(reader, prefix + ".keyFrameInlierRatioHysteresis",
                     tracking.keyFrameInlierRatioHysteresis, 0.0);
  // 0 合法：表示只用参考帧自己的点、不扩到共视邻居。
  checkIntAtLeast(reader, prefix + ".localMapKeyFrames", tracking.localMapKeyFrames, 0);
  // 线段通道的校验：长度门槛必须为正（0 会让 LSD 把所有短线段都收进来），
  // 上限与最少配对数为 0 时通道整体无意义，也一并拒绝。
  checkDoubleAtLeast(reader, prefix + ".lineMinLengthPixels", tracking.lineMinLengthPixels, 1e-6);
  checkIntAtLeast(reader, prefix + ".lineMaxSegments", tracking.lineMaxSegments, 0);
  checkIntAtLeast(reader, prefix + ".lineRefinementMinLines", tracking.lineRefinementMinLines, 1);
  checkDoubleAtLeast(reader, prefix + ".lineHuberDeltaPixels", tracking.lineHuberDeltaPixels, 1e-6);
  checkDoubleAtLeast(reader, prefix + ".lineWeightScale", tracking.lineWeightScale, 1e-9);
  // σ 必须为正：0 会让先验信息矩阵取到 inf，LM 直接崩。
  checkDoubleAtLeast(reader, prefix + ".motionPriorTranslationSigmaMeters",
                     tracking.motionPriorTranslationSigmaMeters, 1e-6);
  checkDoubleAtLeast(reader, prefix + ".motionPriorRotationSigmaDeg",
                     tracking.motionPriorRotationSigmaDeg, 1e-6);

  return tracking;
}

/// 读局部建图段。
LocalMappingSettings readLocalMapping(Reader& reader) {
  LocalMappingSettings mapping;
  const YAML::Node section = reader.section("LocalMapping");
  const std::string prefix = "LocalMapping";

  mapping.minParallaxDeg =
      reader.require<double>(section, prefix, "minParallaxDeg", mapping.minParallaxDeg);
  mapping.maxReprojectionError =
      reader.require<double>(section, prefix, "maxReprojectionError", mapping.maxReprojectionError);
  mapping.minObservations =
      reader.require<int>(section, prefix, "minObservations", mapping.minObservations);
  mapping.redundantKeyFrameRatio = reader.require<double>(section, prefix, "redundantKeyFrameRatio",
                                                         mapping.redundantKeyFrameRatio);
  mapping.useMeasuredDepth =
      reader.require<bool>(section, prefix, "useMeasuredDepth", mapping.useMeasuredDepth);
  mapping.asyncLocalBa =
      reader.require<bool>(section, prefix, "asyncLocalBa", mapping.asyncLocalBa);
  // 可选：缺省 false，行为与旧配置完全一致。
  mapping.baAllowSingleObservationPoints = reader.optional<bool>(
      section, prefix, "baAllowSingleObservationPoints", mapping.baAllowSingleObservationPoints);
  // 先落到 int 上校验再转 size_t：直接读进无符号字段会把 -1 变成天文数字。
  const int covisibleKeyFrames = reader.optional<int>(
      section, prefix, "maxCovisibleKeyFrames", static_cast<int>(mapping.maxCovisibleKeyFrames));
  checkIntAtLeast(reader, prefix + ".maxCovisibleKeyFrames", covisibleKeyFrames, 1);
  mapping.maxCovisibleKeyFrames = static_cast<std::size_t>(covisibleKeyFrames);
  mapping.fuseSearchRadiusPixels = reader.optional<double>(section, prefix,
                                                           "fuseSearchRadiusPixels",
                                                           mapping.fuseSearchRadiusPixels);
  mapping.attachDepthPointObservations =
      reader.optional<bool>(section, prefix, "attachDepthPointObservations",
                            mapping.attachDepthPointObservations);
  mapping.attachDepthMismatchMeters =
      reader.optional<double>(section, prefix, "attachDepthMismatchMeters",
                              mapping.attachDepthMismatchMeters);
  // 深度取样：后加键用 optional，旧配置仍按「单像素」加载（R-034）。
  mapping.depthSampleRadiusPixels = reader.optional<int>(
      section, prefix, "depthSampleRadiusPixels", mapping.depthSampleRadiusPixels);
  mapping.depthSampleDiscontinuityMeters = reader.optional<double>(
      section, prefix, "depthSampleDiscontinuityMeters", mapping.depthSampleDiscontinuityMeters);
  mapping.foldTrackingDepth = reader.optional<bool>(section, prefix, "foldTrackingDepth",
                                                    mapping.foldTrackingDepth);
  mapping.foldTrackingDepthMaxDeltaMeters =
      reader.optional<double>(section, prefix, "foldTrackingDepthMaxDeltaMeters",
                              mapping.foldTrackingDepthMaxDeltaMeters);
  // 0 = 不限；默认 1 只折单观测点（位置没进过 BA，才需要这条通道去修）。
  mapping.foldTrackingDepthMaxObservations = reader.optional<int>(
      section, prefix, "foldTrackingDepthMaxObservations",
      mapping.foldTrackingDepthMaxObservations);

  checkDoubleAtLeast(reader, prefix + ".minParallaxDeg", mapping.minParallaxDeg, 0.0);
  checkDoubleAtLeast(reader, prefix + ".maxReprojectionError", mapping.maxReprojectionError, 1e-9);
  checkIntAtLeast(reader, prefix + ".minObservations", mapping.minObservations, 1);
  checkDoubleAtLeast(reader, prefix + ".fuseSearchRadiusPixels", mapping.fuseSearchRadiusPixels,
                     1e-9);
  checkIntAtLeast(reader, prefix + ".depthSampleRadiusPixels", mapping.depthSampleRadiusPixels, 0);
  checkDoubleAtLeast(reader, prefix + ".depthSampleDiscontinuityMeters",
                     mapping.depthSampleDiscontinuityMeters, 0.0);
  checkDoubleAtLeast(reader, prefix + ".foldTrackingDepthMaxDeltaMeters",
                     mapping.foldTrackingDepthMaxDeltaMeters, 1e-9);
  checkIntAtLeast(reader, prefix + ".foldTrackingDepthMaxObservations",
                  mapping.foldTrackingDepthMaxObservations, 0);
  checkRange(reader, prefix + ".redundantKeyFrameRatio", mapping.redundantKeyFrameRatio, 0.0,
             1.0 + 1e-12, "");

  return mapping;
}

/// 读闭环段（整段可选，缺失时全部取默认值 = 关闭）。
LoopClosureSettings readLoopClosure(Reader& reader) {
  LoopClosureSettings loop;
  const YAML::Node section = reader.optionalSection("LoopClosure");
  const std::string prefix = "LoopClosure";

  loop.enabled = reader.optional<bool>(section, prefix, "enabled", loop.enabled);
  loop.candidateRadiusMeters = reader.optional<double>(section, prefix, "candidateRadiusMeters",
                                                      loop.candidateRadiusMeters);
  loop.minKeyFrameGap = reader.optional<int>(section, prefix, "minKeyFrameGap", loop.minKeyFrameGap);
  loop.minCorrespondences = reader.optional<int>(section, prefix, "minCorrespondences",
                                                 loop.minCorrespondences);
  loop.minInliers = reader.optional<int>(section, prefix, "minInliers", loop.minInliers);
  loop.minInlierRatio =
      reader.optional<double>(section, prefix, "minInlierRatio", loop.minInlierRatio);
  loop.ratioTest = reader.optional<double>(section, prefix, "ratioTest", loop.ratioTest);
  loop.maxHammingDistance =
      reader.optional<int>(section, prefix, "maxHammingDistance", loop.maxHammingDistance);
  loop.minDriftMeters = reader.optional<double>(section, prefix, "minDriftMeters",
                                                loop.minDriftMeters);
  loop.maxDriftMeters = reader.optional<double>(section, prefix, "maxDriftMeters",
                                                loop.maxDriftMeters);
  loop.selectBestCandidate = reader.optional<bool>(section, prefix, "selectBestCandidate",
                                                   loop.selectBestCandidate);
  loop.confirmationAttempts = reader.optional<int>(section, prefix, "confirmationAttempts",
                                                   loop.confirmationAttempts);
  loop.confirmationGap =
      reader.optional<int>(section, prefix, "confirmationGap", loop.confirmationGap);

  checkDoubleAtLeast(reader, prefix + ".candidateRadiusMeters", loop.candidateRadiusMeters, 1e-3);
  checkIntAtLeast(reader, prefix + ".minKeyFrameGap", loop.minKeyFrameGap, 1);
  checkIntAtLeast(reader, prefix + ".minCorrespondences", loop.minCorrespondences, 6);
  checkIntAtLeast(reader, prefix + ".minInliers", loop.minInliers, 6);
  checkRange(reader, prefix + ".minInlierRatio", loop.minInlierRatio, 0.0, 1.0 + 1e-12, "");
  checkRange(reader, prefix + ".ratioTest", loop.ratioTest, 0.0, 1.0 + 1e-12, "");
  checkIntAtLeast(reader, prefix + ".maxHammingDistance", loop.maxHammingDistance, 0);
  checkDoubleAtLeast(reader, prefix + ".minDriftMeters", loop.minDriftMeters, 0.0);
  checkIntAtLeast(reader, prefix + ".confirmationAttempts", loop.confirmationAttempts, 1);
  checkIntAtLeast(reader, prefix + ".confirmationGap", loop.confirmationGap, 1);
  // 上限必须大于触发门槛，否则「漂移够大才修」与「漂移太大就判误匹配」互相矛盾。
  if (!(loop.maxDriftMeters > loop.minDriftMeters)) {
    reader.invalid(prefix + ".maxDriftMeters",
                   fmt::format("最大漂移门限 {} 必须大于触发门限 {}", loop.maxDriftMeters,
                               loop.minDriftMeters));
  }
  // 内点要求不能超过对应要求，否则闸门自相矛盾、永远不可能通过。
  if (loop.minInliers > loop.minCorrespondences) {
    reader.invalid(prefix + ".minInliers",
                   fmt::format("最少内点 {} 大于最少对应 {}", loop.minInliers,
                               loop.minCorrespondences));
  }

  return loop;
}

/// 读优化段。
OptimizationSettings readOptimization(Reader& reader) {
  OptimizationSettings optimization;
  const YAML::Node section = reader.section("Optimization");
  const std::string prefix = "Optimization";

  optimization.maxIterations =
      reader.require<int>(section, prefix, "maxIterations", optimization.maxIterations);
  optimization.convergenceThreshold = reader.require<double>(section, prefix, "convergenceThreshold",
                                                            optimization.convergenceThreshold);
  optimization.lambdaInitial =
      reader.require<double>(section, prefix, "lambdaInitial", optimization.lambdaInitial);
  optimization.verbose = reader.require<bool>(section, prefix, "verbose", optimization.verbose);
  optimization.depthSigmaMeters =
      reader.require<double>(section, prefix, "depthSigmaMeters", optimization.depthSigmaMeters);
  optimization.depthSigmaRelativeMeters = reader.optional<double>(
      section, prefix, "depthSigmaRelativeMeters", optimization.depthSigmaRelativeMeters);
  optimization.depthSigmaQuadraticMeters =
      reader.optional<double>(section, prefix, "depthSigmaQuadraticMeters",
                              optimization.depthSigmaQuadraticMeters);
  optimization.depthHuberMeters =
      reader.require<double>(section, prefix, "depthHuberMeters", optimization.depthHuberMeters);
  optimization.depthOutlierMeters = reader.optional<double>(
      section, prefix, "depthOutlierMeters", optimization.depthOutlierMeters);
  optimization.depthFieldEnabled = reader.optional<bool>(
      section, prefix, "depthFieldEnabled", optimization.depthFieldEnabled);

  checkIntAtLeast(reader, prefix + ".maxIterations", optimization.maxIterations, 1);
  checkDoubleAtLeast(reader, prefix + ".convergenceThreshold", optimization.convergenceThreshold,
                     0.0);
  checkDoubleAtLeast(reader, prefix + ".lambdaInitial", optimization.lambdaInitial, 1e-15);
  checkDoubleAtLeast(reader, prefix + ".depthSigmaMeters", optimization.depthSigmaMeters, 0.0);
  checkDoubleAtLeast(reader, prefix + ".depthSigmaRelativeMeters",
                     optimization.depthSigmaRelativeMeters, 0.0);
  checkDoubleAtLeast(reader, prefix + ".depthSigmaQuadraticMeters",
                     optimization.depthSigmaQuadraticMeters, 0.0);
  checkDoubleAtLeast(reader, prefix + ".depthHuberMeters", optimization.depthHuberMeters, 0.0);
  checkDoubleAtLeast(reader, prefix + ".depthOutlierMeters", optimization.depthOutlierMeters, 0.0);

  optimization.gravityPriorEnabled =
      reader.optional<bool>(section, prefix, "gravityPriorEnabled", optimization.gravityPriorEnabled);
  optimization.gravitySigmaDegrees = reader.optional<double>(
      section, prefix, "gravitySigmaDegrees", optimization.gravitySigmaDegrees);
  checkDoubleAtLeast(reader, prefix + ".gravitySigmaDegrees", optimization.gravitySigmaDegrees,
                     1e-3);
  optimization.gravityRefineDegrees = reader.optional<double>(
      section, prefix, "gravityRefineDegrees", optimization.gravityRefineDegrees);
  checkDoubleAtLeast(reader, prefix + ".gravityRefineDegrees",
                     optimization.gravityRefineDegrees, 0.0);
  optimization.gravityFrameStride = reader.optional<int>(section, prefix, "gravityFrameStride",
                                                        optimization.gravityFrameStride);
  checkIntAtLeast(reader, prefix + ".gravityFrameStride", optimization.gravityFrameStride, 1);
  optimization.localBaGravityPriorEnabled = reader.optional<bool>(
      section, prefix, "localBaGravityPriorEnabled", optimization.localBaGravityPriorEnabled);
  optimization.localBaPinOldestKeyFrame = reader.optional<bool>(
      section, prefix, "localBaPinOldestKeyFrame", optimization.localBaPinOldestKeyFrame);
  optimization.localBaGravityContextKeyFrames = reader.optional<int>(
      section, prefix, "localBaGravityContextKeyFrames",
      optimization.localBaGravityContextKeyFrames);
  checkIntAtLeast(reader, prefix + ".localBaGravityContextKeyFrames",
                  optimization.localBaGravityContextKeyFrames, 0);
  optimization.gravityPlaneSegmentation = reader.optional<bool>(
      section, prefix, "gravityPlaneSegmentation", optimization.gravityPlaneSegmentation);
  optimization.localBaEnabled =
      reader.optional<bool>(section, prefix, "localBaEnabled", optimization.localBaEnabled);
  optimization.globalBaEnabled =
      reader.optional<bool>(section, prefix, "globalBaEnabled", optimization.globalBaEnabled);
  optimization.globalBaMinObservations = reader.optional<int>(
      section, prefix, "globalBaMinObservations", optimization.globalBaMinObservations);
  checkIntAtLeast(reader, prefix + ".globalBaMinObservations",
                  optimization.globalBaMinObservations, 1);
  return optimization;
}

/// 读数据源段。
DataSourceSettings readDataSource(Reader& reader) {
  DataSourceSettings source;
  const YAML::Node section = reader.section("DataSource");
  const std::string prefix = "DataSource";

  source.type = reader.require<std::string>(section, prefix, "type", source.type);
  source.datasetPath = reader.require<std::string>(section, prefix, "datasetPath", source.datasetPath);
  source.associationsFile =
      reader.require<std::string>(section, prefix, "associationsFile", source.associationsFile);
  source.throttle = reader.require<bool>(section, prefix, "throttle", source.throttle);
  source.prefetchFrames =
      reader.optional<int>(section, prefix, "prefetchFrames", source.prefetchFrames);
  if (source.prefetchFrames < 0) {
    reader.invalid(prefix + ".prefetchFrames",
                   fmt::format("预读队列不能为负（当前 {}）；0 表示关闭", source.prefetchFrames));
  }

  if (source.type != "TUM_RGBD") {
    reader.unsupported(prefix + ".type",
                       fmt::format("数据源类型 '{}' 未支持；首版只接受 'TUM_RGBD'", source.type));
  }
  if (source.datasetPath.empty()) {
    reader.invalid(prefix + ".datasetPath", "数据集路径不能为空");
  }

  return source;
}

/// 读输出段。
OutputSettings readOutput(Reader& reader) {
  OutputSettings output;
  const YAML::Node section = reader.section("Output");
  const std::string prefix = "Output";

  output.trajectoryPath =
      reader.require<std::string>(section, prefix, "trajectoryPath", output.trajectoryPath);
  output.logPath = reader.require<std::string>(section, prefix, "logPath", output.logPath);
  output.logLevel = reader.require<std::string>(section, prefix, "logLevel", output.logLevel);

  // 轨迹平滑（可选）：旧配置缺这三项时取默认，属于「后处理开关」，不影响跟踪。
  output.smoothTrajectory = reader.optional<bool>(section, prefix, "smoothTrajectory", output.smoothTrajectory);
  output.smoothPositionSigmaMeters = reader.optional<double>(
      section, prefix, "smoothPositionSigmaMeters", output.smoothPositionSigmaMeters);
  output.smoothVelocitySigmaMeters = reader.optional<double>(
      section, prefix, "smoothVelocitySigmaMeters", output.smoothVelocitySigmaMeters);

  const std::vector<std::string> levels = {"trace", "debug", "info", "warn", "error", "critical"};
  if (std::find(levels.begin(), levels.end(), output.logLevel) == levels.end()) {
    reader.unsupported(prefix + ".logLevel",
                       fmt::format("日志等级 '{}' 未识别，可选：trace/debug/info/warn/error/critical",
                                   output.logLevel));
  }
  checkDoubleAtLeast(reader, prefix + ".smoothPositionSigmaMeters",
                     output.smoothPositionSigmaMeters, 1e-6);
  checkDoubleAtLeast(reader, prefix + ".smoothVelocitySigmaMeters",
                     output.smoothVelocitySigmaMeters, 1e-6);
  if (output.trajectoryPath.empty()) {
    reader.invalid(prefix + ".trajectoryPath", "轨迹输出路径不能为空");
  }

  return output;
}

/// 读精度诊断段（整段可选，缺失时全部取默认 = 全关）。
DiagnosticsSettings readDiagnostics(Reader& reader) {
  DiagnosticsSettings diagnostics;
  const YAML::Node section = reader.optionalSection("Diagnostics");
  const std::string prefix = "Diagnostics";

  // 全段 optional：诊断属于分析面，旧配置（以及所有历史探针）里没有这一段时
  // 必须静默走默认值，否则一加开关就把既有基线探针全部打红。
  diagnostics.frontendResiduals = reader.optional<bool>(section, prefix, "frontendResiduals",
                                                        diagnostics.frontendResiduals);
  diagnostics.inlierThresholdPixels = reader.optional<double>(
      section, prefix, "inlierThresholdPixels", diagnostics.inlierThresholdPixels);
  diagnostics.gridColumns =
      reader.optional<int>(section, prefix, "gridColumns", diagnostics.gridColumns);
  diagnostics.gridRows = reader.optional<int>(section, prefix, "gridRows", diagnostics.gridRows);
  diagnostics.mapConnectivity =
      reader.optional<bool>(section, prefix, "mapConnectivity", diagnostics.mapConnectivity);
  diagnostics.longRangeKeyFrameGap = reader.optional<int>(
      section, prefix, "longRangeKeyFrameGap", diagnostics.longRangeKeyFrameGap);
  diagnostics.focalRefinement =
      reader.optional<bool>(section, prefix, "focalRefinement", diagnostics.focalRefinement);

  checkDoubleAtLeast(reader, prefix + ".inlierThresholdPixels", diagnostics.inlierThresholdPixels,
                     1e-9);
  checkIntAtLeast(reader, prefix + ".gridColumns", diagnostics.gridColumns, 1);
  checkIntAtLeast(reader, prefix + ".gridRows", diagnostics.gridRows, 1);
  checkIntAtLeast(reader, prefix + ".longRangeKeyFrameGap", diagnostics.longRangeKeyFrameGap, 1);

  return diagnostics;
}

}  // namespace

std::string SettingsError::describe() const {
  if (field.empty()) {
    return message;
  }
  return fmt::format("[{}] {}", field, message);
}

std::string describeErrors(const SettingsErrors& errors) {
  std::string text = fmt::format("配置校验失败，共 {} 处问题：", errors.size());
  for (const SettingsError& error : errors) {
    text += "\n  - " + error.describe();
  }
  return text;
}

SettingsResult loadSettings(const std::string& path) {
  SettingsErrors errors;

  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile&) {
    errors.push_back(SettingsError{SettingsErrorCode::kFileNotFound, "",
                                   fmt::format("无法打开配置文件 '{}'", path)});
    return errors;
  } catch (const YAML::Exception& exception) {
    errors.push_back(SettingsError{SettingsErrorCode::kParseError, "",
                                   fmt::format("解析 '{}' 失败：{}", path, exception.what())});
    return errors;
  }

  if (!root || !root.IsMap()) {
    errors.push_back(SettingsError{SettingsErrorCode::kParseError, "",
                                   fmt::format("配置文件 '{}' 的根节点必须是映射", path)});
    return errors;
  }

  Reader reader(root, errors);
  Settings settings;
  settings.camera = readCamera(reader);
  settings.orbExtractor = readOrb(reader);
  settings.featureMatcher = readMatcher(reader);
  settings.tracking = readTracking(reader);
  settings.localMapping = readLocalMapping(reader);
  settings.loopClosure = readLoopClosure(reader);
  settings.optimization = readOptimization(reader);
  settings.dataSource = readDataSource(reader);
  settings.output = readOutput(reader);
  settings.diagnostics = readDiagnostics(reader);

  if (!errors.empty()) {
    return errors;
  }
  return settings;
}

}  // namespace sfc_slam::io
