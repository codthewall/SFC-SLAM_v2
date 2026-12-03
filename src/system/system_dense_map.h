#pragma once

/**
 * @file system_dense_map.h
 * @brief 稠密彩色点云重建服务（VIEWER-DATA-REQUEST D5）：后台线程 + 不可变快照。
 *
 * 为什么放在核心库而不是 viewer：稠密重建需要「关键帧位姿 + 深度 + 内外参 + 位姿
 * 修正事件」五样同时在手，而其中四样只有 `System` 有。放在 viewer 里就等于让
 * viewer 反推 SLAM 内部状态，位姿一被 BA 改就错位（D5 §5.2 的缺口②）。
 *
 * 线程模型与 `mapping::AsyncLocalBa` 同构，理由也相同：`map::Map/KeyFrame/MapPoint`
 * 一律没有内部锁，所以本服务**绝不触碰它们**——SLAM 线程只把位姿、深度图、彩色图
 * 深拷贝进队列，融合与快照全在后台线程完成；发布出去的是 `shared_ptr<const>`，
 * 读方拿到之后不会再被任何线程改写。
 *
 * 默认关闭：`System` 只在 `setDenseMapConfig()` 被调用时创建本服务，因此
 * `sfc_slam_run` 跑批时零开销（连对象都不存在）。
 */

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core.hpp>

#include "camera/camera.h"
#include "utils/se3.h"

namespace sfc_slam::system {

/**
 * @brief 稠密重建参数。
 *
 * 默认值来自 D5 §5.3：2 cm 体素、隔一像素取一个样、0.3–6 m 深度窗口、同一体素至少
 * 被两帧看到才保留。`maxPoints` 是硬上限，超出时按观测次数降序裁剪（观测多的体素
 * 更可信，也更不容易是深度噪声的边缘）。
 */
struct DenseMapConfig {
  /// 体素边长（米）。同一体素内所有观测取平均——这就是「去盐粒」的全部机制。
  double voxelSizeMeters = 0.02;
  /// 采样步长（像素）。1 = 逐像素（最慢最细），2 = 隔一取一（默认），4 = 稀疏预览。
  int pixelStride = 2;
  /// 参与融合的最近深度（米），近于此值多半是遮挡/噪声。
  double minDepthMeters = 0.3;
  /// 参与融合的最远深度（米）。
  double maxDepthMeters = 6.0;
  /// 一个体素至少被多少帧观测过才保留。1 = 保留全部（会有毛刺），2 = 默认。
  int minObservations = 2;
  /// 点云上限。超出时按观测次数裁剪。
  std::size_t maxPoints = 800000;
  /// 是否生成三角网格（`hasMesh`/`triangleIndices`）与法向（`normals`）。
  ///
  /// 关掉时 `normals` 与 `triangleIndices` 都为空——D5 §5.3 约定「空 = 没有」。
  bool buildMesh = true;
};

/**
 * @brief 一次重建的不可变结果。
 *
 * 坐标约定：`points` 在世界系（右手、z 朝上、米），与 `FrameObservation` 的
 * `positionWorld` 同一坐标系；`colors` 是 0–1 的 RGB，与 `points` 等长同序；
 * `normals` 与 `points` 等长同序（单位向量），`triangleIndices` 每三个一组，
 * 索引指向 `points`。
 */
struct DenseMapSnapshot {
  /// 单调递增版本号；0 表示还没有任何快照。UI 靠它判断「要不要重画」。
  std::uint64_t revision = 0;
  /// 是否有可用的三角网格。
  bool hasMesh = false;
  /// 世界系点坐标。
  std::vector<Eigen::Vector3f> points;
  /// 0–1 RGB 颜色，与 `points` 等长。
  std::vector<Eigen::Vector3f> colors;
  /// 单位法向，与 `points` 等长；`buildMesh == false` 时为空。
  std::vector<Eigen::Vector3f> normals;
  /// 三角形索引，每三个一组；空表示纯点云。
  std::vector<std::uint32_t> triangleIndices;
  /// 已融合的关键帧数。
  std::size_t integratedKeyFrames = 0;
  /// 本次重建耗时（毫秒，后台线程墙钟）。
  double buildMillis = 0.0;
};

/**
 * @brief 稠密重建服务：抓关键帧 → 后台融合 → 发布不可变快照。
 *
 * 用法（`System` 已经接好，这里只说明契约）：
 * 1. `start()` 起线程；
 * 2. 每插入一个关键帧调一次 `submitFrame()`（只传深拷贝，不做任何几何计算）；
 * 3. BA / 回环改过位姿后调 `refreshPoses()`，按最小受影响帧号重放；
 * 4. 关键帧被剔除时调 `discardKeyFrame()`；
 * 5. 渲染线程调 `snapshot()` 拿当前快照（O(1)，只返回 shared_ptr）。
 *
 * 缓存：每个关键帧的**相机系采样点**会被保留（不是原始深度图），这样位姿修正
 * 之后只需重新做一次刚体变换 + 体素融合，不必重新读取深度、也不必让 SLAM 线程
 * 重算采样。代价约为每个关键帧几百 KB（633 帧数据集约 40–60 MB）。
 */
class DenseMapService {
 public:
  /// 用给定参数构造；`start()` 之前不占线程。
  explicit DenseMapService(const DenseMapConfig& config);

  /// 停线程（幂等）。析构里也会调一次。
  ~DenseMapService();

  DenseMapService(const DenseMapService&) = delete;
  DenseMapService& operator=(const DenseMapService&) = delete;

  /**
   * @brief 启动后台线程。
   * @return 已在运行或相机模型缺失时返回 false（后者不抛异常，只记日志）。
   */
  bool start();

  /// 停线程并 join；未消费的队列一律丢弃（计入 `discarded`）。
  void stop();

  /// 换参数：已缓存的帧会在下一轮重建里按新参数重算（`voxelSizeMeters` 变了就必须重算）。
  void setConfig(const DenseMapConfig& config);

  /// 当前参数副本。
  [[nodiscard]] DenseMapConfig config() const;

  /**
   * @brief 提交一个关键帧。
   *
   * 只在 SLAM 线程调用。函数体只做两次深拷贝（深度 + 彩色）与一次入队，几何计算
   * 全部留给后台线程——这是「主循环单帧增幅 ≤5%」的全部手段。
   *
   * @param keyFrameId 关键帧编号（用于后续修正与剔除）。
   * @param timestamp 时间戳，秒。
   * @param pose T_world_camera。
   * @param depthMeters 米制深度图（CV_32FC1，0 表示无效），可为空。
   * @param colorBgr 彩色图（CV_8UC3，BGR），可为空（空则颜色填白）。
   * @param camera 成像模型；必须在服务存活期间有效。
   * @return 入队成功；服务已停止、帧为空或编号重复时返回 false。
   */
  bool submitFrame(std::uint64_t keyFrameId, double timestamp, const utils::Mat4& pose,
                   const cv::Mat& depthMeters, const cv::Mat& colorBgr,
                   std::shared_ptr<const camera::Camera> camera);

  /**
   * @brief 用修正后的位姿替换缓存，并从最小改动帧起重放。
   *
   * 语义是「重放」而不是「增量修补」：体素里存的是位置和，位姿一变旧贡献就没法
   * 减掉，只能从最小受影响帧开始整段重算。重算完全在后台做，调用方（主线程）
   * 只付一次去重查表的钱。
   *
   * @param poses 编号 → 新位姿。未在缓存里的编号被忽略。
   */
  void refreshPoses(const std::vector<std::pair<std::uint64_t, utils::Mat4>>& poses);

  /**
   * @brief 丢掉某帧及其之后的全部缓存并重建（关键帧被剔除时用）。
   * @param keyFrameId 起始编号（含）。
   */
  void invalidateFrom(std::uint64_t keyFrameId);

  /**
   * @brief 只保留仍在地图里的关键帧，其余缓存丢弃。
   *
   * 剔除会摘掉关键帧，而缓存里那些帧的贡献已经融进体素、减不掉，只能整份重算。
   * 调用方（`System`）不必知道哪些被摘了——交给缓存自己比对。
   *
   * @param liveIds 当前地图里的全部关键帧编号。
   * @return 确实丢掉了缓存时返回 true（此时已排队重建）。
   */
  bool pruneMissing(const std::vector<std::uint64_t>& liveIds);

  /// 丢掉单个关键帧的缓存并重建；编号不存在时什么也不做。
  void discardKeyFrame(std::uint64_t keyFrameId);

  /// 当前快照；从未发布过时为空指针。O(1)。
  [[nodiscard]] std::shared_ptr<const DenseMapSnapshot> snapshot() const;

  /// 后台线程此刻是否有活（入队未融合、在融合、待重建都算）。
  [[nodiscard]] bool busy() const;

  /// 已缓存（可重放）的关键帧数。
  [[nodiscard]] std::size_t cachedKeyFrames() const;

  /**
   * @brief 阻塞到此刻之前提交的活全部做完。
   *
   * 只为测试与 `shutdown()` 准备：主循环里调它等于把后台线程的活搬到前台。
   * @return 超时前做完返回 true。
   */
  bool flush(std::uint32_t timeoutMillis);

  /// 一帧预处理后的几何：相机系采样点 + 0–1 RGB。
  ///
  /// 公开是刻意的：融合逻辑写成 `.cpp` 里的自由函数，需要按值读取它。它只是数据，
  /// 不暴露任何不变量。
  struct PreparedFrame {
    std::uint64_t id = 0;
    double timestamp = 0.0;
    std::vector<Eigen::Vector3f> cameraPoints;
    std::vector<Eigen::Vector3f> colors;
  };

 private:
  /// 待融合的一帧原始数据（深度/彩色已深拷贝）。
  struct Request {
    std::uint64_t id = 0;
    double timestamp = 0.0;
    utils::Mat4 pose = utils::identityTransform();
    cv::Mat depthMeters;
    cv::Mat colorBgr;
    std::shared_ptr<const camera::Camera> camera;
  };

  void runLoop();
  /// 采样一帧深度与彩色成相机系点；`config` 由调用方拷好，避免和 `setConfig()` 竞争。
  [[nodiscard]] PreparedFrame prepare(const Request& request, const DenseMapConfig& config) const;

  mutable std::mutex mMutex;
  std::condition_variable mWorkAvailable;
  std::condition_variable mIdle;

  DenseMapConfig mConfig;
  std::deque<Request> mPending;
  std::unordered_map<std::uint64_t, std::shared_ptr<const PreparedFrame>> mCached;
  std::unordered_map<std::uint64_t, utils::Mat4> mPoses;
  std::optional<std::uint64_t> mRebuildFrom;
  std::shared_ptr<const DenseMapSnapshot> mPublished;

  std::uint64_t mRevision = 0;
  std::uint64_t mWorkSerial = 0;
  std::uint64_t mDoneSerial = 0;
  std::size_t mDroppedWhileBusy = 0;
  std::size_t mDiscarded = 0;

  bool mStop = false;
  bool mRunning = false;
  std::thread mWorker;
};

}  // namespace sfc_slam::system
