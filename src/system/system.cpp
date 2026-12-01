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

#include <spdlog/spdlog.h>

#include <algorithm>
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
  ++mImpl->timings.frames;
  // 立即调用 lambda 让计时对象的作用域精确等于这一次提取，同时保住 const。
  // 降级判据只看上一帧：纹理是连续变化的，上一帧塌了本帧大概率还塌，
  // 恢复后下一帧自动回到主阈值，不需要额外的迟滞状态。
  const bool needsRelaxed = mImpl->lastFeatureCount > 0 &&
                            static_cast<double>(mImpl->lastFeatureCount) <
                                kAdaptiveFeatureRatio *
                                    static_cast<double>(mImpl->settings.orbExtractor.nFeatures);
  const features::Features extracted = [&] {
    const ScopedStageTimer stage(mImpl->timings.extractMillis);
    if (needsRelaxed) {
      spdlog::debug("System: 时间戳 {:.3f} 上一帧只有 {} 个特征，本帧用降级阈值 {} 提取",
                    frame.timestamp, mImpl->lastFeatureCount,
                    mImpl->settings.orbExtractor.relaxedFastThreshold);
      return mImpl->extractor->extractRelaxed(frame.color, cv::Mat());
    }
    return mImpl->extractor->extract(frame.color, cv::Mat());
  }();
  mImpl->lastFeatureCount = extracted.keyPoints.size();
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
