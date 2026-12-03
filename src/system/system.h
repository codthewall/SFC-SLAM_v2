#pragma once

/**
 * @file system.h
 * @brief 系统编排入口：串起 FrameSource → Tracking → LocalMapping → 剔除。
 *
 * 分工：各模块（initializer / motion model / tracker / session / local mapper /
 * local BA / culling）都只回答自己那一个问题，本类负责**决定调用顺序**和
 * **持有跨帧状态**（当前参考关键帧、距上次插帧的帧数、位姿历史、轨迹）。
 *
 * 为什么编排单独一层而不是让 Tracking 直接调 LocalMapping：单线程首版里两者
 * 顺序固定，但顺序本身是需要被检查的知识——「先三角化再优化再剔除」写错的
 * 症状是精度悄悄变差，不会崩溃。把它集中在一处、并在集成测试里钉住，比散落
 * 在各模块里更可靠。
 *
 * 可替换性：`SystemDependencies` 允许注入帧源、特征提取器与优化后端。集成测试
 * 用一个不碰磁盘的合成帧源 + 假提取器跑完整条链路，验证模块间只通过抽象接口
 * 交互（PLAN P8.1 的验收之一）。
 */

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "io/frame.h"
#include "io/frame_source.h"
#include "io/settings.h"
#include "system/backend_stats.h"
#include "system/stage_timings.h"
#include "system/system_dense_map.h"
#include "system/trajectory_sink.h"
#include "utils/se3.h"

namespace sfc_slam::features {
class FeatureExtractor;
}

namespace sfc_slam::optimization {
class Optimizer;
}

namespace sfc_slam::system {

/**
 * @brief 逐帧观测回调的抽象接口；具体定义见 `system/system_observation.h`。
 *
 * 这里只前置声明：`System` 只存一个裸指针，公开头不必拖进整份观测结构体。
 */
class SystemObserver;

/**
 * @brief 一帧处理后的走向。
 *
 * 刻意把「初始化」「跟踪成功」「插了关键帧」「跟丢」「单帧失败」分开：它们在
 * 轨迹上的含义完全不同——前三个都产出位姿，后两个不产出，而「插了关键帧」还
 * 额外意味着地图结构变了。混成一个 bool，日志里就分不清「跑完了」和「全在丢」。
 */
enum class FrameStatus {
  kIdle,                  ///< 系统已关闭，或输入是空帧，本帧未做任何事
  kInitialized,           ///< 首帧建立初始地图
  kTracked,               ///< 跟踪成功，未插入关键帧
  kKeyFrameInserted,      ///< 跟踪成功且插入了关键帧（地图结构已变化）
  kTrackFailed,           ///< 本帧跟踪失败，但会话仍在 TRACKING
  kInitializationFailed,  ///< 初始化尚未成功（深度不足、特征不足）
  kLost,                  ///< 会话已判丢失，本帧不做跟踪
};

/// 一帧的处理报告。
struct FrameReport {
  /// 本帧走向。
  FrameStatus status = FrameStatus::kIdle;
  /// 内点数（仅跟踪成功时有意义）。
  std::size_t inlierCount = 0;
  /// 一句话说明，失败时是原因，成功时是结果摘要。
  std::string message = "";
};

/**
 * @brief 可注入的外部依赖。
 *
 * 三项全部为空时由 `System` 按配置自行创建；测试只替换需要控制的那一项。
 * 帧源是 `unique_ptr`（独占，不可共享），提取器与后端是 `shared_ptr<const>`
 * （无状态、可共享，且 `const` 保证注入后不被改动）。
 */
struct SystemDependencies {
  /// 帧数据源；为空则按 `dataSource` 段配置打开 TUM 数据集。
  std::unique_ptr<io::FrameSource> frameSource;
  /// 特征提取器；为空则按 `orbExtractor` 段配置创建 ORB 提取器。
  std::shared_ptr<const features::FeatureExtractor> extractor;
  /// 优化后端；为空则创建 g2o LM 后端。
  std::shared_ptr<const optimization::Optimizer> optimizer;
};

/**
 * @brief SLAM 系统总入口。
 *
 * 生命周期：构造（加载配置）→ 逐帧 `trackRgbd()` 或循环 `trackNext()`
 * → `shutdown()`（写出轨迹）。地图、相机、优化器都由本类持有。
 */
class System {
 public:
  /**
   * @brief 用配置文件路径构造，帧源 / 提取器 / 后端全部按配置自建。
   * @param settingsPath YAML 配置文件路径。
   * @throw std::invalid_argument 路径为空、配置非法、或相机参数非法。
   */
  explicit System(std::string settingsPath);

  /**
   * @brief 用已加载的配置构造，允许注入依赖。
   * @param settings 全量配置。
   * @param dependencies 可选的外部依赖，未提供的项按配置自建。
   * @throw std::invalid_argument 相机参数非法（内参非正等）。
   */
  explicit System(io::Settings settings, SystemDependencies dependencies = {});

  ~System();

  System(const System&) = delete;
  System& operator=(const System&) = delete;

  /// 当前生效的配置。
  [[nodiscard]] const io::Settings& settings() const;

  /**
   * @brief 处理一帧 RGB-D 数据（主入口）。
   *
   * 首帧用于初始化（建立世界坐标系与初始地图点）；之后逐帧跟踪，跟踪成功时
   * 按判定结果插入关键帧并跑局部建图（三角化 → 局部 BA → 剔除）。
   *
   * @param frame 已配对、深度已换算成米制的一帧。
   * @return 本帧走向与原因，不抛异常——单帧失败是运行期正常分支。
   */
  [[nodiscard]] FrameReport trackRgbd(const io::Frame& frame);

  /**
   * @brief 从帧源取一帧并处理。
   * @return 还有帧被处理返回 true；数据源耗尽（或没有数据源）返回 false。
   */
  bool trackNext();

  /**
   * @brief 载入真值轨迹，令每帧的跟踪初值取该帧的真值位姿（诊断开关）。
   *
   * 打开后系统仍然完整地跑「匹配 → PnP → 精化」，只有初值换成了真值。因此写出的
   * 轨迹误差量的是「观测能把位姿拉准到多少」，而不是「整条轨迹能走多准」——用来
   * 把「累积漂移」与「单帧观测偏置」分开。位姿会先换算到首帧相机坐标系（本系统
   * 的世界原点），所以评测时仍需带对齐，除非用同一变换处理真值。
   *
   * 默认关闭；调用一次即生效，重复调用以最后一次为准。空路径等价于关闭。
   *
   * @param path TUM 格式真值文件路径。
   * @throw std::invalid_argument 文件读不到或解析失败。
   */
  void loadOraclePoses(const std::string& path);

  /**
   * @brief 安装逐帧观测回调；传 `nullptr` 卸下。
   *
   * 默认没有观察者，此时每帧的观测装配整段跳过（连一次 `Map` 遍历都不做），
   * 因此不开可视化的运行与接观测层之前的**耗时与轨迹逐字节相同**。
   *
   * 调用方契约：
   * - 只能在 `trackRgbd()` / `trackNext()` 之外调用（与帧处理同一线程，不重入）；
   * - 观察者必须在 `System` 析构前卸下或先于 `System` 销毁；
   * - 回调在 SLAM 线程里同步执行，**不得阻塞**，也不得回调 `System`。
   *
   * @param observer 观察者；不持有所有权。
   */
  void setObserver(SystemObserver* observer);

  /// 当前观察者；未安装时为空指针。
  [[nodiscard]] SystemObserver* observer() const;

  /**
   * @brief 写出轨迹并释放资源。幂等。
   */
  void shutdown();

  /// 当前系统版本串。
  [[nodiscard]] std::string version() const;

  /// 是否已用首帧完成初始化。
  [[nodiscard]] bool initialized() const;

  /// 会话是否已判丢失。
  [[nodiscard]] bool lost() const;

  /// 已处理的帧数。
  [[nodiscard]] std::size_t framesProcessed() const;

  /// 跟踪成功（含插入关键帧）的帧数。
  [[nodiscard]] std::size_t framesTracked() const;

  /// 跟踪失败或初始化失败的帧数。
  [[nodiscard]] std::size_t framesFailed() const;

  /// 地图中的关键帧数。
  [[nodiscard]] std::size_t keyFrameCount() const;

  /// 地图中的地图点数。
  [[nodiscard]] std::size_t mapPointCount() const;

  /// 已记录的轨迹（每次跟踪成功追加一行）。
  [[nodiscard]] const std::vector<TrajectoryEntry>& trajectory() const;

  /**
   * @brief 分段耗时累计（按值返回，线程安全）。
   *
   * 语义是**整段运行的累加量**，不是单帧：`io` / `extract` / `track` 每帧累加，
   * `fuse` / `triangulate` / `ba` / `cull` / `loop` 只在插帧或闭环时累加。
   * 因此直接比大小没有意义，要么除以 `frames`、要么看占总时长的比例。
   *
   * 调用时机：任意时刻都能读（返回的是拷贝），但只有 `shutdown()` 之后才是
   * 全量。可视化面板每几百毫秒拉一次即可，不必每帧。
   */
  [[nodiscard]] StageTimings stageTimings() const;

  /**
   * @brief 后台优化线程此刻是否在算（VIEWER-DATA-REQUEST D3）。
   *
   * 供 UI 画「后台忙」指示灯：它不是精度指标，只是让用户知道「这一帧的位姿
   * 之后还可能被 BA 修正」。后台局部 BA 关闭时恒为 false。
   */
  [[nodiscard]] bool backendBusy() const;

  /**
   * @brief 后台优化线程的累计统计（VIEWER-DATA-REQUEST D3）。
   *
   * 与 `backendBusy()` 合并取一次，保证 `busy` 与计数是同一时刻的一致视图。
   * 后台局部 BA 关闭时返回全 0 结构。
   */
  [[nodiscard]] BackendStats backendStats() const;

  /**
   * @brief 配置并启动稠密重建（VIEWER-DATA-REQUEST D5）。
   *
   * 稠密点云是 SLAM 的产出而不是渲染的一部分：它需要「关键帧位姿 + 深度 + 内外参 +
   * 位姿修正事件」同时在手，只有 `System` 有。因此核心库自己起一个后台线程做体素
   * 融合，viewer 只负责画快照。
   *
   * 默认关闭：不调用本方法时连服务对象都不创建，`sfc_slam_run` 跑批的开销为零。
   * 首次调用时启动线程；之后重复调用只换参数（`voxelSizeMeters` 变了会整份重算）。
   *
   * @param config 重建参数。`voxelSizeMeters <= 0` 时打错误日志并忽略本次配置。
   */
  void setDenseMapConfig(const DenseMapConfig& config);

  /**
   * @brief 当前稠密重建快照；未开启或尚未发布时为空指针。
   *
   * O(1)：只取一次 `shared_ptr`，不复制顶点。返回的指针指向不可变对象，调用方可以
   * 在任意线程长期持有（例如渲染线程缓存上一帧的 `revision` 做增量判断）。
   */
  [[nodiscard]] std::shared_ptr<const DenseMapSnapshot> denseMap() const;

 private:
  /// 全部可变状态的实现细节，定义在 .cpp 里（避免头文件暴露十个模块）。
  struct Impl;

  /// 前端残差归因：关闭时（全局 BA 之后、轨迹平滑之前）跑一次，受
  /// `Diagnostics.frontendResiduals` 控制，默认关闭。
  void runFrontendResidualDiagnostics();

  /// 优化图连通性统计：与残差归因同一时点跑，受 `Diagnostics.mapConnectivity` 控制，
  /// 默认关闭。
  void runMapConnectivityDiagnostics();

  /// 焦距估计：只报不写回。受 `Diagnostics.focalRefinement` 控制，默认关闭。
  /// 回答「数据希望焦距比标定值大/小多少」，作为是否放开内参自由度的依据。
  void runFocalRefinement();

  std::unique_ptr<Impl> mImpl;
  bool mShutdown = false;
};

}  // namespace sfc_slam::system
