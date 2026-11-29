/**
 * @file test_system.cpp
 * @brief P8.1 集成测试：`System` 把 FrameSource → 跟踪 → 局部建图串起来。
 *
 * 两条验收标准对应两组用例：
 * - 「全链路跑通 TUM 短序列不崩溃，输出轨迹文件」→ `SystemPipeline.*` 与
 *   `SystemTrajectory.*`；
 * - 「模块之间只通过抽象接口交互（换 FakeExtractor 能跑）」→ `SystemWiring.*`。
 *
 * 合成帧源与假提取器在 `system_fixture.h`。用合成件而不是真数据集，是因为这里
 * 要钉住的是「编排顺序与接线」；真数据集的成败还叠着参数与图像质量，
 * 失败时分不清是哪一层的问题。
 */

#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "io/settings.h"
#include "io/trajectory_writer.h"
#include "system/system.h"
#include "system/trajectory_sink.h"
#include "system_fixture.h"

namespace sfc_slam {
namespace {

using system::FrameReport;
using system::FrameStatus;
using system::System;
using system::SystemDependencies;
using test::EmptyExtractor;
using test::EmptyFrameSource;
using test::makeFeatureSequence;
using test::makeSyntheticFrame;
using test::makeSyntheticFrames;
using test::makeSyntheticSequence;
using test::ReplayFrameSource;
using test::SequenceExtractor;
using test::SyntheticSequence;
using test::syntheticSettings;

/// 一条短序列：6 帧、每帧 0.05 米。
///
/// 初始点数取 120 而不是刚好 100：`Initializer` 默认要求 `minMapPoints = 100`，
/// 刚好卡在门槛上时，只要生成器因为避让像素碰撞少收几个点，首帧就会初始化失败，
/// 而失败原因看起来像「编排错了」。留 20 个余量让这条断言稳定。
constexpr std::size_t kFrameCount = 6;
constexpr double kStepMeters = 0.05;
constexpr std::size_t kInitialPointCount = 120;
/// 首帧没有深度、留给三角化去建的点数（见 `makeSyntheticSequence` 的说明）。
constexpr std::size_t kDeferredPointCount = 40;
constexpr std::size_t kTotalPointCount = kInitialPointCount + kDeferredPointCount;

/// 初始化阶段要求的地图点数下限在合成场景里只给 40 个点，因此这里关掉默认门槛。
///
/// 生产配置里 `kDefaultMinMapPoints = 100` 是针对真实图像留的余量；合成场景的
/// 点数由生成器写死，用 100 会让每一帧都判「初始化失败」，测的就不是编排了。
io::Settings pipelineSettings() {
  io::Settings settings = syntheticSettings();
  settings.tracking.minInliers = 4;
  return settings;
}

/// 一套跑完整链路所需的全部件。
struct PipelineRig {
  camera::PinholeRgbdCamera camera = test::makeCamera();
  SyntheticSequence sequence = makeSyntheticSequence(camera, kFrameCount, kStepMeters,
                                                      kInitialPointCount, kDeferredPointCount);
  std::shared_ptr<SequenceExtractor> extractor;
  std::vector<io::Frame> frames;

  PipelineRig() {
    extractor = std::make_shared<SequenceExtractor>(makeFeatureSequence(sequence));
    frames = makeSyntheticFrames(sequence);
  }

  /// 每个新 System 都要一份新的帧源（帧源是一次性消耗品），提取器则要新的，
  /// 因为 `SequenceExtractor` 自己记着读到第几帧。
  SystemDependencies dependencies() {
    extractor = std::make_shared<SequenceExtractor>(makeFeatureSequence(sequence));
    SystemDependencies deps;
    deps.frameSource = std::make_unique<ReplayFrameSource>(frames);
    deps.extractor = extractor;
    return deps;
  }
};

/// 临时文件路径，析构时删除——测试不该在仓库里留垃圾。
class TempPath {
 public:
  explicit TempPath(std::string name) {
    const std::filesystem::path base = std::filesystem::temp_directory_path();
    mPath = base / ("sfc_slam_test_" + std::move(name));
  }

  ~TempPath() {
    std::error_code ignored;
    std::filesystem::remove(mPath, ignored);
  }

  TempPath(const TempPath&) = delete;
  TempPath& operator=(const TempPath&) = delete;

  [[nodiscard]] std::string text() const { return mPath.string(); }

  [[nodiscard]] std::vector<std::string> lines() const {
    std::ifstream input(mPath);
    std::vector<std::string> rows;
    std::string line;
    while (std::getline(input, line)) {
      if (!line.empty()) {
        rows.push_back(line);
      }
    }
    return rows;
  }

 private:
  std::filesystem::path mPath;
};

/// 跑完整条序列，返回每次 `trackRgbd` 的报告。
std::vector<FrameReport> runPipeline(System& slam, const std::vector<io::Frame>& frames) {
  std::vector<FrameReport> reports;
  reports.reserve(frames.size());
  for (const io::Frame& frame : frames) {
    reports.push_back(slam.trackRgbd(frame));
  }
  return reports;
}

// ───────────────────────── 全链路 ─────────────────────────

TEST(SystemPipeline, FirstFrameInitializesMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  const FrameReport report = slam.trackRgbd(rig.frames.front());

  EXPECT_EQ(report.status, FrameStatus::kInitialized) << report.message;
  EXPECT_TRUE(slam.initialized());
  EXPECT_EQ(slam.framesProcessed(), 1U);
  EXPECT_EQ(slam.framesTracked(), 1U);
  EXPECT_EQ(slam.framesFailed(), 0U);
  EXPECT_GT(slam.mapPointCount(), 0U);
  EXPECT_EQ(slam.keyFrameCount(), 1U);
}

TEST(SystemPipeline, TracksEveryFrameWithoutLoss) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  const std::vector<FrameReport> reports = runPipeline(slam, rig.frames);

  for (std::size_t index = 0; index < reports.size(); ++index) {
    ASSERT_NE(reports[index].status, FrameStatus::kTrackFailed)
        << "第 " << index << " 帧跟踪失败：" << reports[index].message;
    ASSERT_NE(reports[index].status, FrameStatus::kLost)
        << "第 " << index << " 帧丢失：" << reports[index].message;
    ASSERT_NE(reports[index].status, FrameStatus::kInitializationFailed)
        << "第 " << index << " 帧初始化失败：" << reports[index].message;
  }
  EXPECT_FALSE(slam.lost());
  EXPECT_EQ(slam.framesFailed(), 0U);
  EXPECT_EQ(slam.framesProcessed(), kFrameCount);
}

TEST(SystemPipeline, TrajectoryCoversEveryProcessedFrame) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  const std::vector<system::TrajectoryEntry>& trajectory = slam.trajectory();

  ASSERT_EQ(trajectory.size(), kFrameCount);
  // 时间戳必须与输入同序：轨迹与真值序列是按时间戳对齐的，乱序就等于换了一条轨迹。
  for (std::size_t index = 0; index < trajectory.size(); ++index) {
    EXPECT_DOUBLE_EQ(trajectory[index].timestamp, rig.frames[index].timestamp);
  }
}

TEST(SystemPipeline, InsertedKeyFramesEnterTheMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  const std::vector<FrameReport> reports = runPipeline(slam, rig.frames);

  const std::size_t inserted = static_cast<std::size_t>(
      std::count_if(reports.begin(), reports.end(), [](const FrameReport& report) {
        return report.status == FrameStatus::kKeyFrameInserted;
      }));

  EXPECT_GT(inserted, 0U) << "整条序列一次关键帧都没插入，局部建图等于没跑";
  EXPECT_EQ(slam.keyFrameCount(), 1U + inserted);
  EXPECT_GE(slam.mapPointCount(), kInitialPointCount);
}

TEST(SystemPipeline, TriangulationAddsPointsBeyondTheInitialMap) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  // 首帧初始化只能建出「首帧深度图里有值」的那批点（initialPointCount）；
  // 其余点必须靠后续关键帧的三角化补上。如果地图点数一直卡在初值上，
  // 说明融合与三角化在真实编排里根本没跑通——这是 P8.1 最容易静默坏掉的一环。
  EXPECT_GT(slam.mapPointCount(), kInitialPointCount);
}

TEST(SystemPipeline, RecoversPoseAlongTheSequence) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  const std::vector<system::TrajectoryEntry>& trajectory = slam.trajectory();
  ASSERT_EQ(trajectory.size(), kFrameCount);
  // 首帧即世界原点，这正是 `Initializer` 的约定；后面各帧沿 +x 前进。
  EXPECT_LT(test::translationError(rig.sequence.poses.front(), trajectory.front().pose), 1e-9);
  const double lastError =
      test::translationError(rig.sequence.poses.back(), trajectory.back().pose);
  // 阈值 5 厘米：每帧实际位移 0.05 米，取「不到一帧的量」作为「跟住了」的判据。
  // 定得更严没有意义——这里测的是接线，不是精度上限。
  EXPECT_LT(lastError, 0.05) << "末帧平移误差 " << lastError << " 米";
}

// ───────────────────────── 轨迹文件 ─────────────────────────

TEST(SystemTrajectory, ShutdownWritesOneLinePerFrame) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  TempPath target{"trajectory.txt"};
  settings.output.trajectoryPath = target.text();

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  slam.shutdown();

  const std::vector<std::string> lines = target.lines();
  ASSERT_EQ(lines.size(), kFrameCount);
  // TUM 格式是 8 列：时间戳 + 平移 3 + 四元数 4。列数错了 evo 直接拒绝读。
  for (const std::string& line : lines) {
    std::istringstream stream(line);
    std::size_t columns = 0;
    std::string token;
    while (stream >> token) {
      ++columns;
    }
    EXPECT_EQ(columns, 8U) << "行格式：" << line;
  }
}

TEST(SystemTrajectory, NoPathMeansNoFileAndNoCrash) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.output.trajectoryPath = "";

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  EXPECT_NO_THROW(slam.shutdown());
}

TEST(SystemTrajectory, ShutdownIsIdempotentAndKeepsFileIntact) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  TempPath target{"trajectory_twice.txt"};
  settings.output.trajectoryPath = target.text();

  System slam{settings, rig.dependencies()};
  runPipeline(slam, rig.frames);
  slam.shutdown();
  const std::vector<std::string> first = target.lines();
  EXPECT_NO_THROW(slam.shutdown());

  // 第二次 shutdown 不该把文件截断成空：`shutdown` 幂等，重复调用直接返回。
  EXPECT_EQ(target.lines().size(), first.size());
}

TEST(SystemTrajectory, FormatMatchesTumConvention) {
  const system::TrajectoryEntry entry{1.5, utils::identityTransform()};
  const std::string line = io::formatTrajectoryLine(entry);

  std::istringstream stream(line);
  double timestamp = 0.0;
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 0.0;
  ASSERT_TRUE(stream >> timestamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw) << line;
  EXPECT_DOUBLE_EQ(timestamp, 1.5);
  EXPECT_DOUBLE_EQ(tx, 0.0);
  EXPECT_DOUBLE_EQ(qw, 1.0) << "单位位姿的四元数应当是 (0,0,0,1)";
}

// ───────────────────────── 接线与替换性 ─────────────────────────

TEST(SystemWiring, RunsWithInjectedExtractorOnly) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  runPipeline(slam, rig.frames);

  // 提取器被真正调用过，且调用次数等于处理帧数：说明编排层没有绕过抽象接口。
  EXPECT_EQ(rig.extractor->callCount(), kFrameCount);
  EXPECT_EQ(rig.extractor->name(), std::string{"sequence"});
}

TEST(SystemWiring, RunsWithInjectedFrameSource) {
  // 注入帧源时不该去碰配置里的数据集路径（这里是空串）。
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  std::size_t calls = 0;
  while (slam.trackNext()) {
    ++calls;
  }
  EXPECT_EQ(calls, kFrameCount);
  EXPECT_TRUE(slam.initialized());
}

TEST(SystemWiring, TrackNextStopsAtEndOfSource) {
  SystemDependencies deps;
  deps.frameSource = std::make_unique<EmptyFrameSource>();
  deps.extractor = std::make_shared<EmptyExtractor>();

  System slam{pipelineSettings(), std::move(deps)};

  EXPECT_FALSE(slam.trackNext());
  // 反复调用不该重新打开数据源、也不该崩。
  EXPECT_FALSE(slam.trackNext());
  EXPECT_EQ(slam.framesProcessed(), 0U);
}

TEST(SystemWiring, IgnoresFrameWithoutData) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};

  io::Frame empty;
  const FrameReport report = slam.trackRgbd(empty);

  EXPECT_EQ(report.status, FrameStatus::kIdle);
  EXPECT_EQ(slam.framesProcessed(), 0U) << "空帧不该计入处理帧数";
  EXPECT_EQ(rig.extractor->callCount(), 0U) << "空帧不该触发特征提取";
}

TEST(SystemWiring, CountsEmptyExtractionAsFailure) {
  SystemDependencies deps;
  deps.frameSource = std::make_unique<EmptyFrameSource>();
  deps.extractor = std::make_shared<EmptyExtractor>();

  System slam{pipelineSettings(), std::move(deps)};
  const FrameReport report = slam.trackRgbd(makeSyntheticFrame(0.0));

  EXPECT_EQ(report.status, FrameStatus::kTrackFailed);
  EXPECT_EQ(slam.framesProcessed(), 1U);
  EXPECT_EQ(slam.framesFailed(), 1U);
  EXPECT_FALSE(slam.initialized());
}

TEST(SystemWiring, AfterShutdownEverythingIsIgnored) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  slam.shutdown();

  const FrameReport report = slam.trackRgbd(rig.frames.front());

  EXPECT_EQ(report.status, FrameStatus::kIdle);
  EXPECT_FALSE(slam.trackNext());
  EXPECT_EQ(slam.framesProcessed(), 0U);
}

// ───────────────────────── 构造与配置 ─────────────────────────

TEST(SystemConfig, ReportsVersion) {
  PipelineRig rig;
  System slam{pipelineSettings(), rig.dependencies()};
  EXPECT_EQ(slam.version(), "0.1.0");
}

TEST(SystemConfig, RejectsEmptySettingsPath) {
  EXPECT_THROW({ System slam{std::string{}}; }, std::invalid_argument);
}

TEST(SystemConfig, ReportsMissingSettingsFile) {
  // 路径不存在时必须抛带原因的异常，而不是构造出一个跑不动的系统。
  EXPECT_THROW({ System slam{std::string{"config/definitely_missing.yaml"}}; }, std::invalid_argument);
}

TEST(SystemConfig, KeepsInjectedSettings) {
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.tracking.minInliers = 7;
  System slam{settings, rig.dependencies()};

  EXPECT_EQ(slam.settings().tracking.minInliers, 7);
}

TEST(SystemConfig, ForwardsOrbConfigToOwnExtractor) {
  // 不注入提取器时，`System` 会用配置里的 ORB 参数自建一个。这里没有真实图像，
  // 所以断言的是「自建成功、跑起来了、并且如实报告了什么也没提取到」——8×8 的
  // 全零图上 ORB 本来就找不到 FAST 角点，只要它没崩、且按约定记一次失败，
  // 就说明自建链路是通的。（`nFeatures` 无法从外部观测，不做断言。）
  PipelineRig rig;
  io::Settings settings = pipelineSettings();
  settings.orbExtractor.nFeatures = 600;
  SystemDependencies deps;
  deps.frameSource = std::make_unique<ReplayFrameSource>(std::vector<io::Frame>{rig.frames.front()});

  System slam{settings, std::move(deps)};
  // 绑定返回值再断言：`FrameReport` 是 [[nodiscard]]，直接丢进 EXPECT_NO_THROW
  // 会触发 C4834。
  const FrameReport report = slam.trackRgbd(rig.frames.front());
  EXPECT_EQ(report.status, FrameStatus::kTrackFailed);
  EXPECT_NE(report.message.find("特征提取为空"), std::string::npos) << report.message;
  EXPECT_EQ(slam.mapPointCount(), 0u);
}

}  // namespace
}  // namespace sfc_slam
