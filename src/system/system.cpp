/**
 * @file system.cpp
 * @brief 系统对外接口与生命周期：构造、关闭、逐帧入口、只读查询。
 *
 * 编排的三段实现分别落在：
 * - `system.cpp`（本文件）：对外接口、构造/析构、帧入口与关闭；
 * - `system_frame.cpp`：每帧都会走的流水线（打开帧源、初始化、跟踪、判定）；
 * - `system_mapping.cpp`：只在插入关键帧时才跑的关键帧级建图（融合→三角化→BA→剔除）。
 *
 * 拆开的理由不是行数，而是调用频率：第一段一次运行只跑一次，第二段每帧一次，
 * 第三段几十帧才一次。三种时间尺度混在一个文件里时，读跟踪逻辑要不断跳过建图
 * 代码，改动建图又容易碰坏跟踪的状态记账。
 *
 * 顺序为什么是「三角化 → 局部 BA → 剔除」以及为什么融合必须最先，见
 * `system_mapping.cpp` 的头注释。
 */

#include "system/system.h"

#include "io/trajectory_smoother.h"
#include "io/trajectory_writer.h"
#include "mapping/intrinsics_refinement.h"
#include "system/system_observation.h"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/feature_extractor.h"
#include "io/frame_source.h"
#include "map/map.h"
#include "optimization/optimizer.h"
#include "system/frontend_residuals.h"
#include "system/map_connectivity.h"
#include "system/module_configs.h"
#include "system/stage_timings.h"
#include "system/system_impl.h"
#include "system/trajectory_sink.h"
#include "tracking/tracker.h"
#include "tracking/tracking_session.h"
#include "utils/se3.h"

namespace sfc_slam::system {

namespace {

/// 系统版本串，与 `config/tum_rgbd.yaml` 的里程碑保持一致。
constexpr const char* kVersion = "0.1.0";

/// 上一帧特征数低于目标的这个比例时，本帧改用降级阈值重提（见 OrbExtractorConfig）。
///
/// 取 0.5：desk2 第 149–167 帧的实测塌方是 1000 → 147，正常帧稳定在 750 以上，
/// 0.5 这条线能把「真的塌了」和「少了三成」分开，不会因为轻微波动就换阈值。
constexpr double kAdaptiveFeatureRatio = 0.5;

}  // namespace

System::Impl::Impl(io::Settings settingsIn, SystemDependencies dependencies)
    : settings(std::move(settingsIn)),
      configs(makeModuleConfigs(settings)),
      camera(std::make_shared<camera::PinholeRgbdCamera>(configs.intrinsics)),
      extractor(makeExtractor(dependencies.extractor, *camera, settings.orbExtractor)),
      // 线段通道关闭时这里是空指针，之后所有线通道分支都靠它短路。
      lineExtractor(makeLineExtractor(settings, *camera)),
      frameSource(std::move(dependencies.frameSource)),
      optimizer(makeOptimizer(dependencies.optimizer, settings)),
      initializer(configs.initializer),
      motionModel(configs.motionModel),
      decider(configs.keyFrameDecision),
      localMapper(configs.localMapper),
      loopDetector(configs.loopDetector),
      planeCache(makePlaneExtractorConfig(settings)),
      session(tracking::Tracker(configs.tracker, optimizer), configs.session) {
  // 后台局部 BA 只是把求解挪走，语义不变：装配与写回都还在主线程。
  if (configs.asyncLocalBaEnabled) {
    auto background = std::make_unique<mapping::AsyncLocalBa>(optimizer);
    if (background->start()) {
      asyncBa = std::move(background);
    } else {
      spdlog::warn("System: 后台局部 BA 启动失败，退回同步局部 BA");
    }
  }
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
  if (mShutdown) {
    FrameReport report;
    report.message = "系统已关闭，本帧被忽略";
    return report;
  }
  // 观测装配刻意放在「已经拿到结论之后」这一个点上：流水线有五个 return 分支
  // （空帧、提取为空、初始化、跟踪、关闭），逐分支插桩必漏，且漏的那一支往往
  // 正是失败帧——而失败帧正是最需要看现场的那一帧。
  const std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
  FrameReport report = mImpl->processFrame(frame);
  if (mImpl->observer != nullptr) {
    const double frameMillis =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started)
            .count();
    mImpl->publishObservation(frame, report, frameMillis);
  }
  return report;
}

void System::setObserver(SystemObserver* observer) { mImpl->observer = observer; }

SystemObserver* System::observer() const { return mImpl->observer; }

FrameReport System::Impl::processFrame(const io::Frame& frame) {
  FrameReport report;
  if (frame.empty()) {
    report.message = "空帧：彩色图或深度图为空，本帧被忽略";
    spdlog::warn("System: {}", report.message);
    return report;
  }

  ++framesProcessed;
  ++timings.frames;
  // 每帧的现场先清零：失败帧不该继承上一帧的位姿与逐条对应，否则 UI 会把上一帧
  // 的匹配线画在这一帧的图上——错帧的画法比不画更误导排查。
  lastTrackResult.reset();
  lastPose.reset();
  lastRelocalized = false;
  referenceKeyFrameId = 0;
  // 立即调用 lambda 让计时对象的作用域精确等于这一次提取，同时保住 const。
  // 降级判据只看上一帧：纹理是连续变化的，上一帧塌了本帧大概率还塌，
  // 恢复后下一帧自动回到主阈值，不需要额外的迟滞状态。
  const bool needsRelaxed =
      lastFeatureCount > 0 &&
      static_cast<double>(lastFeatureCount) <
          kAdaptiveFeatureRatio * static_cast<double>(settings.orbExtractor.nFeatures);
  // 写成成员 `lastFeatures` 而不是局部变量：观测装配需要它，而装配发生在
  // `trackFrame` 返回之后——那时局部变量已经没了。
  lastFeatures = [&] {
    const ScopedStageTimer stage(timings.extractMillis);
    if (needsRelaxed) {
      spdlog::debug("System: 时间戳 {:.3f} 上一帧只有 {} 个特征，本帧用降级阈值 {} 提取",
                    frame.timestamp, lastFeatureCount,
                    settings.orbExtractor.relaxedFastThreshold);
      return extractor->extractRelaxed(frame.color, cv::Mat());
    }
    return extractor->extract(frame.color, cv::Mat());
  }();
  lastFeatureCount = lastFeatures.keyPoints.size();
  if (lastFeatures.empty()) {
    ++framesFailed;
    report.status = FrameStatus::kTrackFailed;
    report.message = "特征提取为空，本帧按失败记账";
    spdlog::warn("System: 时间戳 {:.3f} {}", frame.timestamp, report.message);
    return report;
  }

  // 线段通道：显式判空指针。通道关闭时提取器根本不存在，这里连函数调用都没有。
  // 不并进 extractMillis：LSD 是点法提取的 1.8 倍开销（实测 28.9 vs 16 ms），
  // 混在一个桶里会让「extract 16 ms」这条既有观察失去对照意义。
  if (lineExtractor != nullptr) {
    const ScopedStageTimer stage(timings.lineMillis);
    currentLines = lineExtractor->extract(frame.color);
  } else {
    currentLines.segments.clear();
  }

  if (!initialized) {
    return initializeFrame(frame, lastFeatures);
  }
  return trackFrame(frame, lastFeatures);
}

void System::Impl::publishObservation(const io::Frame& frame, const FrameReport& report,
                                      double frameMillis) {
  ObservationInput input;
  // framesProcessed 在 processFrame 里已经 +1，所以本帧序号是它减一。
  input.frameIndex = framesProcessed > 0 ? framesProcessed - 1 : 0;
  input.timestamp = frame.timestamp;
  input.status = report.status;
  input.message = &report.message;
  input.imageWidth = frame.color.cols;
  input.imageHeight = frame.color.rows;
  input.features = &lastFeatures;
  input.result = lastTrackResult.has_value() ? &*lastTrackResult : nullptr;
  // 按编号回查而不是存指针：插帧后的剔除可能把旧关键帧从地图里摘掉，此时查不到，
  // 装配侧会退回「只有当前帧像素、没有匹配线」的降级形态，而不是解引用悬空指针。
  input.referenceKeyFrame = referenceKeyFrameId != 0 ? map.keyFrame(referenceKeyFrameId) : nullptr;
  input.camera = camera.get();
  input.map = &map;
  input.pose = lastPose;
  input.depthMeters = &frame.depthMeters;
  input.frameMillis = frameMillis;
  input.relocalizing = lastRelocalized;
  const FrameObservation observation = assembleObservation(input, observationWatermark);
  observer->onFrame(observation);
}

bool System::trackNext() {
  if (mShutdown || !mImpl->ensureFrameSource()) {
    return false;
  }
  const std::optional<io::Frame> frame = [&] {
    const ScopedStageTimer stage(mImpl->timings.ioMillis);
    return mImpl->frameSource->next();
  }();
  if (!frame.has_value()) {
    return false;
  }
  // 循环调用方只想知道「还有没有下一帧」，单帧走向由报告本身承载；这里显式丢弃，
  // 需要细节时改用 trackRgbd。
  const FrameReport report = trackRgbd(*frame);
  static_cast<void>(report);
  return true;
}

void System::loadOraclePoses(const std::string& path) {
  if (path.empty()) {
    mImpl->oraclePoses.clear();
    mImpl->oracleOrigin.reset();
    spdlog::info("System: oracle 位姿注入已关闭");
    return;
  }
  auto parsed = io::parseTrajectoryFile(path);
  if (const auto* errors = std::get_if<io::TrajectoryErrors>(&parsed)) {
    std::string detailed;
    for (const io::TrajectoryError& error : *errors) {
      detailed += "\n  " + error.describe();
    }
    throw std::invalid_argument("System: oracle 真值读取失败 " + path + detailed);
  }
  std::vector<io::TrajectorySample> samples = std::get<std::vector<io::TrajectorySample>>(std::move(parsed));
  if (samples.empty()) {
    throw std::invalid_argument("System: oracle 真值文件里没有有效采样 " + path);
  }
  // 插值用 lower_bound，顺序必须自己保证；真值文件通常已升序，这里只是防御。
  std::sort(samples.begin(), samples.end(),
            [](const io::TrajectorySample& left, const io::TrajectorySample& right) {
              return left.timestamp < right.timestamp;
            });
  mImpl->oraclePoses = std::move(samples);
  mImpl->oracleOrigin.reset();
  spdlog::info("System: oracle 位姿注入已启用，真值 {} 条（{} → {} s）", mImpl->oraclePoses.size(),
               mImpl->oraclePoses.front().timestamp, mImpl->oraclePoses.back().timestamp);
}

void System::shutdown() {
  if (mShutdown) {
    return;
  }
  mShutdown = true;
  // 先写回后台还在算的局部解、再停线程：全局 BA 要吃这些结果，线程一停就没了。
  // 停止瞬间正在求解的那一份会被丢弃（它基于即将过期的地图状态），这是有意的。
  if (mImpl->asyncBa != nullptr) {
    mImpl->asyncBa->applyReady();
    mImpl->asyncBa->stop();
    const mapping::AsyncLocalBaStats stats = mImpl->asyncBa->stats();
    spdlog::info("AsyncLocalBA: 提交 {} 次，写回 {} 次，被覆盖 {} 次，求解失败 {} 次，后台累计 {:.1f} ms",
                 stats.submitted, stats.applied, stats.discarded + stats.droppedWhileBusy,
                 stats.solverFailures, stats.totalSolveMillis);
  }
  // 写轨迹之前做一次全图精化：它改的是「已经算完的位姿」，因此必须早于落盘，
  // 也必须晚于所有帧处理（中途精化会让后续帧基于重排过的地图跟踪）。
  mImpl->runGlobalBundleAdjustment();

  // 稠密点云收尾：全局 BA 刚刚改过整张图的位姿，必须让它按新位姿重放一遍再冻结，
  // 否则 viewer 拿到的最后一帧点云与最终轨迹对不上（D5 §5.6 验收④）。
  if (mImpl->denseMap != nullptr) {
    std::vector<map::KeyFrame*> all;
    const std::vector<const map::KeyFrame*> live = mImpl->map.keyFrames();
    all.reserve(live.size());
    for (const map::KeyFrame* frame : live) {
      if (frame != nullptr) {
        all.push_back(const_cast<map::KeyFrame*>(frame));
      }
    }
    mImpl->refreshDensePoses(all);
    // 等后台把最后一轮重放做完再停：停了就再也拿不到修正后的快照。
    mImpl->denseMap->flush(30000);
    mImpl->denseMap->stop();
  }

  // 前端残差归因：必须在全局 BA 之后（残差要反映地图与位姿的最终自洽度），
  // 且必须在轨迹平滑之前（平滑只动轨迹，不动地图，放在这里最省事）。
  // 默认关闭：整图遍历是纯额外开销，开着会让所有历史探针的 wall time 平移。
  runFrontendResidualDiagnostics();

  // 连通性统计：和残差归因同一时点（全局 BA 之后、平滑之前）。分开是因为两者
  // 回答的问题不同——残差说「地图有多自洽」，连通性说「地图能不能约束住漂移」。
  runMapConnectivityDiagnostics();

  // 焦距估计：同一时点（全局 BA 之后）。只报不写——内参是比点位置更全局的
  // 自由度，放开前先量清楚偏多少，见 io/diagnostics_settings.h 的注释。
  runFocalRefinement();

  // 轨迹级平滑：全局 BA 之后、落盘之前。只动位置、不动旋转，理由见
  // io/trajectory_smoother.h 头注释里的实测数据（BA 内加先验压不住 58% 的高频抖动）。
  if (mImpl->settings.output.smoothTrajectory && mImpl->trajectory.size() >= 3) {
    io::TrajectorySmootherConfig smoother;
    smoother.positionSigmaMeters = mImpl->settings.output.smoothPositionSigmaMeters;
    smoother.velocitySigmaMeters = mImpl->settings.output.smoothVelocitySigmaMeters;
    const std::vector<io::TrajectorySample> smoothed =
        io::smoothTrajectory(mImpl->trajectory, smoother);
    double shiftSum = 0.0;
    double shiftMax = 0.0;
    for (std::size_t index = 0; index < smoothed.size(); ++index) {
      const double shift = (smoothed[index].pose.block<3, 1>(0, 3) -
                            mImpl->trajectory[index].pose.block<3, 1>(0, 3)).norm();
      shiftSum += shift;
      shiftMax = std::max(shiftMax, shift);
    }
    mImpl->trajectory.assign(smoothed.begin(), smoothed.end());
    spdlog::info("System: 轨迹平滑完成 {} 帧（σp {:.3f} m，σv {:.4f} m/帧），"
                 "平均位移 {:.1f} mm，最大 {:.1f} mm",
                 mImpl->trajectory.size(), smoother.positionSigmaMeters,
                 smoother.velocitySigmaMeters, shiftSum / static_cast<double>(smoothed.size()) * 1000.0,
                 shiftMax * 1000.0);
  }
  // 显式加 io:: 前缀：轨迹写出已移到 io 层，`TrajectoryEntry` 是它的类型别名，
  // 而 ADL 会把 io 里的同名函数也拉进候选集，裸名调用会变成重载歧义。
  const std::size_t written = io::writeTrajectoryFile(mImpl->settings.output.trajectoryPath,
                                                      mImpl->trajectory);
  if (written > 0) {
    spdlog::info("System: 轨迹已写出 {} 行到 {}", written, mImpl->settings.output.trajectoryPath);
  }
  mImpl->timings.logSummary();
  if (mImpl->lineExtractor != nullptr && mImpl->lineStats.frames > 0) {
    spdlog::info("System: 线通道 {} 帧，配对 {} 条（均 {:.1f}），达门槛 {} 帧，采纳 {} 帧；"
                 "投影出图 {}，方向拒 {}，距离拒 {}",
                 mImpl->lineStats.frames, mImpl->lineStats.matched,
                 static_cast<double>(mImpl->lineStats.matched) /
                     static_cast<double>(mImpl->lineStats.frames),
                 mImpl->lineStats.worthRefining, mImpl->lineStats.refined,
                 mImpl->lineStats.skippedProjection, mImpl->lineStats.rejectedDirection,
                 mImpl->lineStats.rejectedDistance);
    if (mImpl->lineStats.worthRefining > 0) {
      const double frames = static_cast<double>(mImpl->lineStats.worthRefining);
      spdlog::info("System: 线精化代价 初始 {:.3f}e3 → 收敛 {:.3f}e3（每帧 {:.2f} → {:.2f}），"
                   "点法内点变化合计 {}（均 {:+.3f}）",
                   mImpl->lineStats.initialCost / 1.0e3, mImpl->lineStats.finalCost / 1.0e3,
                   mImpl->lineStats.initialCost / frames, mImpl->lineStats.finalCost / frames,
                   mImpl->lineStats.inlierDelta,
                   static_cast<double>(mImpl->lineStats.inlierDelta) / frames);
    }
  }
  // 深度回灌：开了才打，关着时这些计数全是 0，打出来只是噪声。
  if (mImpl->configs.depthFold.enabled) {
    spdlog::info("System: 深度回灌 样本 {}，折入 {}（无点 {}，无深度 {}，外点 {}，错挂 {}，已有观测 {}）",
                 mImpl->depthFoldStats.samples, mImpl->depthFoldStats.folded,
                 mImpl->depthFoldStats.skippedNoPoint, mImpl->depthFoldStats.skippedNoDepth,
                 mImpl->depthFoldStats.skippedReprojection, mImpl->depthFoldStats.skippedDelta,
                 mImpl->depthFoldStats.skippedObservationCount);
  }
  spdlog::info("SFC-SLAM_v2 已关闭：处理 {} 帧，跟踪成功 {} 帧，失败 {} 帧，地图 {} 关键帧 {} 点",
               mImpl->framesProcessed, mImpl->framesTracked, mImpl->framesFailed,
               mImpl->map.keyFrameCount(), mImpl->map.mapPointCount());
}

void System::runFrontendResidualDiagnostics() {
  const io::DiagnosticsSettings& diagnostics = mImpl->settings.diagnostics;
  if (!diagnostics.frontendResiduals) {
    return;
  }
  FrontendResidualConfig config;
  config.inlierThresholdPixels = diagnostics.inlierThresholdPixels;
  config.gridColumns = diagnostics.gridColumns;
  config.gridRows = diagnostics.gridRows;
  const FrontendResidualReport report = collectFrontendResiduals(mImpl->map, config);
  logFrontendResiduals(report);
}

void System::runFocalRefinement() {
  const io::DiagnosticsSettings& diagnostics = mImpl->settings.diagnostics;
  if (!diagnostics.focalRefinement) {
    return;
  }
  mapping::FocalRefinementConfig config;
  config.huberDeltaPixels = diagnostics.inlierThresholdPixels;
  const std::optional<mapping::FocalRefinement> result =
      mapping::refineFocalLength(*mImpl->camera, mImpl->map, config);
  if (!result.has_value()) {
    spdlog::info("System: 焦距估计跳过（观测不足或地图与内参完全自洽）");
    return;
  }
  spdlog::info("System: 焦距估计 {} 条观测，缩放 fx×{:.6f} / fy×{:.6f}，"
               "RMSE {:.4f} → {:.4f} px（迭代 {} 次）",
               result->observations, result->focalScale, result->aspectScale,
               result->initialRmsePixels, result->finalRmsePixels, result->iterations);
}

void System::runMapConnectivityDiagnostics() {
  const io::DiagnosticsSettings& diagnostics = mImpl->settings.diagnostics;
  if (!diagnostics.mapConnectivity) {
    return;
  }
  MapConnectivityConfig config;
  config.longRangeKeyFrameGap = static_cast<std::size_t>(diagnostics.longRangeKeyFrameGap);
  const MapConnectivityReport report = collectMapConnectivity(mImpl->map, config);
  logMapConnectivity(report);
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

StageTimings System::stageTimings() const { return mImpl->timings; }

bool System::backendBusy() const {
  // 后台局部 BA 关闭时 `asyncBa` 是空指针，此时「忙」没有意义，一律报 false。
  return mImpl->asyncBa != nullptr && mImpl->asyncBa->busy();
}

BackendStats System::backendStats() const {
  BackendStats stats;
  if (mImpl->asyncBa == nullptr) {
    return stats;
  }
  // busy() 与 stats() 之间后台可能刚好算完一份：先读 stats 再读 busy，最坏情况是
  // 报「不忙但计数已含这一份」——对 UI 而言是安全的（不会谎报还在算）。
  const mapping::AsyncLocalBaStats raw = mImpl->asyncBa->stats();
  stats.busy = mImpl->asyncBa->busy();
  stats.submitted = raw.submitted;
  stats.droppedWhileBusy = raw.droppedWhileBusy;
  stats.applied = raw.applied;
  stats.discarded = raw.discarded;
  stats.solverFailures = raw.solverFailures;
  stats.totalSolveMillis = raw.totalSolveMillis;
  return stats;
}

}  // namespace sfc_slam::system
