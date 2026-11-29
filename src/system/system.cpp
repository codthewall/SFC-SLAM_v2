/**
 * @file system.cpp
 * @brief 系统编排实现：初始化 → 逐帧跟踪 → 关键帧插入 → 局部建图 → 轨迹输出。
 *
 * 本文件只做「决定顺序」这件事：每一段的判据都在各自模块里（initializer /
 * tracker / keyframe_decision / local_mapper / local_ba / local_culling），这里
 * 只负责把它们按顺序接起来、持有跨帧状态（当前参考关键帧、距上次插帧的帧数、
 * 位姿历史、轨迹）。配置投影在 module_configs，轨迹格式与落盘在 trajectory_sink。
 *
 * 顺序为什么是「三角化 → 局部 BA → 剔除」：新关键帧刚插进来时它对地图的贡献
 * 还是空的，先三角化才有优化对象；BA 之后点位与位姿一致，剔除的观测计数才有
 * 意义。任何一步提前都会让后一步基于过时数据判定——症状是精度悄悄变差，
 * 不会崩溃，所以顺序本身需要在集成测试里钉住。
 */

#include "system/system.h"

#include <spdlog/spdlog.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "map/key_frame.h"
#include "map/map.h"
#include "mapping/local_ba.h"
#include "mapping/local_culling.h"
#include "mapping/local_fuse.h"
#include "mapping/local_mapper.h"
#include "optimization/optimizer.h"
#include "system/module_configs.h"
#include "system/trajectory_sink.h"
#include "tracking/initializer.h"
#include "tracking/keyframe_decision.h"
#include "tracking/motion_model.h"
#include "tracking/tracker.h"
#include "tracking/tracking_session.h"
#include "utils/se3.h"

namespace sfc_slam::system {

namespace {

/// 系统版本串，与 `config/tum_rgbd.yaml` 的里程碑保持一致。
constexpr const char* kVersion = "0.1.0";

/// 把数据源打开失败的错误列表拼成多行文本。
std::string joinSourceErrors(const io::FrameSourceErrors& errors) {
  std::string text;
  for (const io::FrameSourceError& error : errors) {
    if (!text.empty()) {
      text += '\n';
    }
    text += error.describe();
  }
  return text;
}

}  // namespace

/**
 * @brief 系统全部可变状态的实现细节。
 *
 * 放这里而不是头文件：成员横跨十个模块，写进头文件会让每个包含 `system.h` 的
 * 翻译单元都拖进整条依赖链（尤其 g2o 与 OpenCV）。
 */
struct System::Impl {
  Impl(io::Settings settingsIn, SystemDependencies dependencies);

  /// 声明顺序即初始化顺序：`configs` 必须排在所有模块之前。
  io::Settings settings;
  ModuleConfigs configs;
  std::shared_ptr<const camera::Camera> camera;
  std::shared_ptr<const features::FeatureExtractor> extractor;
  std::unique_ptr<io::FrameSource> frameSource;
  std::shared_ptr<const optimization::Optimizer> optimizer;
  map::Map map;
  tracking::Initializer initializer;
  tracking::MotionModel motionModel;
  tracking::KeyFrameDecider decider;
  mapping::LocalMapper localMapper;
  tracking::TrackingSession session;
  std::vector<TrajectoryEntry> trajectory;
  map::KeyFrame* currentKeyFrame = nullptr;
  bool initialized = false;
  bool sourceOpenAttempted = false;
  int framesSinceLastKeyFrame = 0;
  std::size_t framesProcessed = 0;
  std::size_t framesTracked = 0;
  std::size_t framesFailed = 0;

  /// 按需打开数据源；注入的帧源直接可用，因此这里只在自建时才碰磁盘。
  bool ensureFrameSource();
  /// 用首帧建立初始地图。
  FrameReport initializeFrame(const io::Frame& frame, const features::Features& features);
  /// 跟踪一帧（含丢失判定）。
  FrameReport trackFrame(const io::Frame& frame, const features::Features& features);
  /// 跟踪成功之后的记账：运动模型、轨迹、关键帧判定。
  FrameReport afterTracking(const io::Frame& frame, const features::Features& features,
                            const tracking::TrackResult& result);
  /// 插入关键帧并立刻跑一次局部建图。
  bool insertKeyFrame(const io::Frame& frame, const features::Features& features,
                      const utils::Mat4& pose);
  /// 融合 → 三角化 → 局部 BA → 剔除。顺序不可交换。
  void runLocalMapping(map::KeyFrame& keyFrame, const map::KeyFrame* seedFrame);
};

System::Impl::Impl(io::Settings settingsIn, SystemDependencies dependencies)
    : settings(std::move(settingsIn)),
      configs(makeModuleConfigs(settings)),
      camera(std::make_shared<camera::PinholeRgbdCamera>(configs.intrinsics)),
      extractor(makeExtractor(dependencies.extractor, *camera, settings.orbExtractor)),
      frameSource(std::move(dependencies.frameSource)),
      optimizer(makeOptimizer(dependencies.optimizer, settings)),
      initializer(configs.initializer),
      motionModel(configs.motionModel),
      decider(configs.keyFrameDecision),
      localMapper(configs.localMapper),
      session(tracking::Tracker(configs.tracker, optimizer), configs.session) {}

bool System::Impl::ensureFrameSource() {
  if (frameSource != nullptr) {
    return true;
  }
  if (sourceOpenAttempted) {
    return false;
  }
  sourceOpenAttempted = true;
  // 必须用非 const 的局部变量承接：`std::get` 对 const variant 返回 const 引用，
  // 而 `unique_ptr<派生>` → `unique_ptr<基类>` 的移动赋值需要非 const 右值。
  auto opened = io::TumRgbdSource::open(configs.source);
  if (const auto* errors = std::get_if<io::FrameSourceErrors>(&opened)) {
    spdlog::error("System: 数据源打开失败，本次运行没有帧可处理：\n{}", joinSourceErrors(*errors));
    return false;
  }
  frameSource = std::move(std::get<std::unique_ptr<io::TumRgbdSource>>(opened));
  spdlog::info("System: 数据源 {}，共 {} 帧", frameSource->name(), frameSource->size());
  return true;
}

FrameReport System::Impl::initializeFrame(const io::Frame& frame,
                                          const features::Features& features) {
  FrameReport report;
  tracking::InitializationInput input;
  input.timestamp = frame.timestamp;
  input.depthMeters = frame.depthMeters;
  input.features = features;
  input.pose = utils::identityTransform();

  const tracking::InitializationOutcome outcome = initializer.initialize(map, input, *camera);
  if (const auto* error = std::get_if<tracking::InitializationError>(&outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kInitializationFailed;
    report.message = error->describe();
    return report;
  }

  const tracking::InitializationResult& result = std::get<tracking::InitializationResult>(outcome);
  currentKeyFrame = result.keyFrame;
  initialized = true;
  // 首帧即世界原点，运动模型从这里开始积累速度；先 reset 再 update 是为了让
  // 「重新初始化」的情况也丢掉旧轨迹，否则外推会沿着上一段运动走。
  motionModel.reset();
  motionModel.update(frame.timestamp, utils::identityTransform());
  trajectory.push_back(TrajectoryEntry{frame.timestamp, utils::identityTransform()});
  ++framesTracked;

  report.status = FrameStatus::kInitialized;
  report.message = "首帧初始化：" + std::to_string(result.mapPoints.size()) + " 个地图点";
  spdlog::info("System: 时间戳 {:.3f} 初始化完成，{} 个地图点", frame.timestamp,
               result.mapPoints.size());
  return report;
}

FrameReport System::Impl::afterTracking(const io::Frame& frame, const features::Features& features,
                                        const tracking::TrackResult& result) {
  FrameReport report;
  report.inlierCount = result.inlierCount;
  ++framesTracked;
  motionModel.update(frame.timestamp, result.pose);
  trajectory.push_back(TrajectoryEntry{frame.timestamp, result.pose});

  tracking::KeyFrameDecisionInput input;
  input.framesSinceLastKeyFrame = framesSinceLastKeyFrame;
  // 首版单线程：本帧处理完才可能开始建图，因此进入这里时建图一定空闲。
  input.localMappingIdle = true;
  input.trackedMapPoints = result.inlierCount;
  input.referenceMapPoints = currentKeyFrame->observationCount();
  input.inlierCount = result.inlierCount;
  input.correspondenceCount = result.correspondenceCount;

  const tracking::KeyFrameDecision decision = decider.decide(input);
  // 关键帧判定的每一项计数都打出来：只看到「一直不插」时，无法反推是被帧数、
  // 跟踪比例还是内点比例拦下的，而这三者的修法完全不同。
  spdlog::debug("System: 时间戳 {:.3f} 关键帧判定 {}（帧数 {}，跟踪 {}/{}，内点 {}/{}）", frame.timestamp,
                decision.describe(), framesSinceLastKeyFrame, result.inlierCount, input.referenceMapPoints,
                result.inlierCount, result.correspondenceCount);
  if (!decision.insert) {
    ++framesSinceLastKeyFrame;
    report.status = FrameStatus::kTracked;
    report.message = decision.describe();
    return report;
  }
  if (!insertKeyFrame(frame, features, result.pose)) {
    ++framesSinceLastKeyFrame;
    report.status = FrameStatus::kTracked;
    report.message = "关键帧创建失败，本帧按普通帧记账";
    return report;
  }
  report.status = FrameStatus::kKeyFrameInserted;
  report.message = decision.describe();
  return report;
}

FrameReport System::Impl::trackFrame(const io::Frame& frame, const features::Features& features) {
  FrameReport report;
  if (currentKeyFrame == nullptr) {
    ++framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = "跟踪失败：没有可用的参考关键帧";
    return report;
  }

  const std::optional<utils::Mat4> predicted = motionModel.predict(frame.timestamp);
  tracking::TrackInput input;
  input.timestamp = frame.timestamp;
  input.features = features;
  // 预测失败（历史不足、时间戳回退）时退回参考帧位姿：宁可初值偏差大一点，
  // 也不要用一个外推自洽但错误的位姿去引导匹配。
  input.initialPose = predicted.value_or(currentKeyFrame->pose());
  input.reference = currentKeyFrame;
  input.camera = camera.get();

  const tracking::SessionResult outcome = session.process(input);
  if (outcome.enteredLost) {
    motionModel.reset();
    ++framesFailed;
    report.status = FrameStatus::kLost;
    report.message = "跟踪丢失：连续 " + std::to_string(outcome.consecutiveFailures) +
                     " 帧失败，等待重定位（首版未实现）";
    return report;
  }
  if (const auto* sessionError = std::get_if<tracking::SessionError>(&outcome.outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kLost;
    report.message = sessionError->describe();
    return report;
  }
  if (const auto* trackError = std::get_if<tracking::TrackingError>(&outcome.outcome)) {
    ++framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = trackError->describe();
    return report;
  }
  return afterTracking(frame, features, std::get<tracking::TrackResult>(outcome.outcome));
}

bool System::Impl::insertKeyFrame(const io::Frame& frame, const features::Features& features,
                                  const utils::Mat4& pose) {
  // 先留存旧的参考帧：融合要靠它拿候选点（新帧此刻在共视图里还是孤点），
  // 而 `currentKeyFrame` 马上就被覆盖了。
  const map::KeyFrame* previousReference = currentKeyFrame;
  map::KeyFrame* created =
      map.addKeyFrame(frame.timestamp, pose, features, frame.depthMeters, camera.get());
  if (created == nullptr) {
    spdlog::warn("System: 时间戳 {:.3f} 的关键帧创建失败", frame.timestamp);
    return false;
  }
  currentKeyFrame = created;
  framesSinceLastKeyFrame = 0;
  runLocalMapping(*created, previousReference);
  return true;
}

void System::Impl::runLocalMapping(map::KeyFrame& keyFrame, const map::KeyFrame* seedFrame) {
  // 顺序：融合 → 三角化 → 局部 BA → 剔除，四步都不能换。
  //
  // 融合必须排第一：新关键帧刚进来时一个观测都没有，而它看到的点绝大多数已经
  // 存在于旧帧上；不先把它们挂上来，三角化会因为这些特征在伙伴帧里「已被占用」
  // 而全部跳过，新帧就是一张空图——一旦它成为参考帧，下一帧必然跟丢。
  const mapping::LocalFuseSummary fused =
      mapping::fuseNewKeyFrame(map, keyFrame, seedFrame, configs.localFuse);

  const mapping::TriangulationSummary triangulated =
      localMapper.triangulateNewPoints(map, keyFrame);

  if (!triangulated.created.empty()) {
    const mapping::LocalBaOutcome adjusted =
        mapping::adjustLocalMap(map, keyFrame, *optimizer, configs.localBa);
    if (const auto* error = std::get_if<optimization::OptimizationError>(&adjusted)) {
      // 优化失败不回滚三角化：新增点已经进入地图且观测自洽，丢掉它们只会让下一步
      // 重复三角化同一批特征。
      spdlog::warn("System: 关键帧 {} 的局部优化失败，保留三角化结果：{}", keyFrame.id(),
                   error->describe());
    }
  }

  const mapping::CullingOutcome culled = mapping::cullLocalMap(map, keyFrame, configs.culling);
  if (const auto* error = std::get_if<mapping::CullingError>(&culled)) {
    spdlog::warn("System: 关键帧 {} 的剔除失败：{}", keyFrame.id(), error->describe());
    return;
  }
  const mapping::CullingSummary& summary = std::get<mapping::CullingSummary>(culled);
  spdlog::debug("System: 关键帧 {} 局部建图完成，融合 {} 观测，新增点 {}，摘点 {}，摘帧 {}",
                keyFrame.id(), fused.addedObservations, triangulated.created.size(),
                summary.removedMapPointIds.size(), summary.removedKeyFrameIds.size());
}

System::System(std::string settingsPath) {
  if (settingsPath.empty()) {
    throw std::invalid_argument("System: 配置路径不能为空");
  }
  io::SettingsResult loaded = io::loadSettings(settingsPath);
  if (const auto* errors = std::get_if<io::SettingsErrors>(&loaded)) {
    throw std::invalid_argument("System: 配置加载失败\n" + io::describeErrors(*errors));
  }
  mImpl = std::make_unique<Impl>(std::move(std::get<io::Settings>(loaded)), SystemDependencies{});
  spdlog::set_level(parseLogLevel(mImpl->settings.output.logLevel));
  spdlog::info("SFC-SLAM_v2 {} 初始化，配置：{}", kVersion, settingsPath);
}

System::System(io::Settings settings, SystemDependencies dependenciesArg) {
  mImpl = std::make_unique<Impl>(std::move(settings), std::move(dependenciesArg));
  spdlog::set_level(parseLogLevel(mImpl->settings.output.logLevel));
  spdlog::info("SFC-SLAM_v2 {} 初始化（注入依赖：帧源 {}，提取器 {}，后端 {}）", kVersion,
               mImpl->frameSource != nullptr ? "外部" : "自建",
               mImpl->extractor != nullptr ? "外部" : "自建",
               mImpl->optimizer != nullptr ? "外部" : "自建");
}

System::~System() {
  if (!mShutdown) {
    spdlog::warn("System 未显式 shutdown 即析构，资源按默认顺序释放（轨迹未写出）");
  }
}

const io::Settings& System::settings() const { return mImpl->settings; }

FrameReport System::trackRgbd(const io::Frame& frame) {
  FrameReport report;
  if (mShutdown) {
    report.message = "系统已关闭，本帧被忽略";
    return report;
  }
  if (frame.empty()) {
    report.message = "空帧：彩色图或深度图为空，本帧被忽略";
    spdlog::warn("System: {}", report.message);
    return report;
  }

  ++mImpl->framesProcessed;
  const features::Features extracted = mImpl->extractor->extract(frame.color, cv::Mat());
  if (extracted.empty()) {
    ++mImpl->framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = "特征提取为空，本帧按失败记账";
    spdlog::warn("System: 时间戳 {:.3f} {}", frame.timestamp, report.message);
    return report;
  }

  if (!mImpl->initialized) {
    return mImpl->initializeFrame(frame, extracted);
  }
  return mImpl->trackFrame(frame, extracted);
}

bool System::trackNext() {
  if (mShutdown || !mImpl->ensureFrameSource()) {
    return false;
  }
  std::optional<io::Frame> frame = mImpl->frameSource->next();
  if (!frame.has_value()) {
    return false;
  }
  // 循环调用方只想知道「还有没有下一帧」，单帧走向由报告本身承载；这里显式丢弃，
  // 需要细节时改用 trackRgbd。
  const FrameReport report = trackRgbd(*frame);
  static_cast<void>(report);
  return true;
}

void System::shutdown() {
  if (mShutdown) {
    return;
  }
  mShutdown = true;
  // 显式加 io:: 前缀：轨迹写出已移到 io 层，`TrajectoryEntry` 是它的类型别名，
  // 而 ADL 会把 io 里的同名函数也拉进候选集，裸名调用会变成重载歧义。
  const std::size_t written = io::writeTrajectoryFile(mImpl->settings.output.trajectoryPath,
                                                      mImpl->trajectory);
  if (written > 0) {
    spdlog::info("System: 轨迹已写出 {} 行到 {}", written, mImpl->settings.output.trajectoryPath);
  }
  spdlog::info("SFC-SLAM_v2 已关闭：处理 {} 帧，跟踪成功 {} 帧，失败 {} 帧，地图 {} 关键帧 {} 点",
               mImpl->framesProcessed, mImpl->framesTracked, mImpl->framesFailed,
               mImpl->map.keyFrameCount(), mImpl->map.mapPointCount());
}

std::string System::version() const { return kVersion; }

bool System::initialized() const { return mImpl->initialized; }

bool System::lost() const { return mImpl->session.state() == tracking::TrackingState::kLost; }

std::size_t System::framesProcessed() const { return mImpl->framesProcessed; }

std::size_t System::framesTracked() const { return mImpl->framesTracked; }

std::size_t System::framesFailed() const { return mImpl->framesFailed; }

std::size_t System::keyFrameCount() const { return mImpl->map.keyFrameCount(); }

std::size_t System::mapPointCount() const { return mImpl->map.mapPointCount(); }

const std::vector<TrajectoryEntry>& System::trajectory() const { return mImpl->trajectory; }

}  // namespace sfc_slam::system
