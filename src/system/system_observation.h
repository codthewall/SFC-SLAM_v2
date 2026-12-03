#pragma once

/**
 * @file system_observation.h
 * @brief 观测层：把「这一帧到底发生了什么」打包成 UI 可消费的只读快照。
 *
 * ## 为什么要这一层
 * 前端可视化需要的不是 `System` 的最终统计数字，而是**逐帧、逐特征的现场**：
 * 哪个像素上有特征、哪一条对应上了地图点、这一帧有没有插关键帧。这些信息
 * 分散在 `features::Features`、`tracking::TrackResult`、`map::Map` 三处，且
 * 生命周期各不相同——`TrackResult` 在 `trackFrame` 返回后就被丢弃，`Map` 只
 * 能在 SLAM 线程里读。把它们在**每帧末尾**装配成一份 POD 快照，是让 UI 不
 * 触碰 SLAM 内部状态的唯一办法。
 *
 * ## 线程契约（最重要的一条）
 * `Map` 没有锁。`assembleObservation()` 只能在 SLAM 线程、`asyncBa->applyReady()`
 * 之后调用（后台局部 BA 的写回发生在那一步，早于此读到的位姿与点位置是半旧
 * 半新的）。产物一旦交给观察者，此后就是只读数据，随便哪个线程消费。
 *
 * ## 为什么用 float
 * 每帧最多几百个特征 × 600 帧回放缓存，`double` 会把内存翻倍却不提高任何一个
 * 像素的可见精度。位姿与三维点保留 `double`（后续还要参与几何计算），只有
 * 像素坐标和显示用的点位置降精度。
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "system/system.h"
#include "utils/se3.h"

namespace sfc_slam::camera {
class Camera;
}

namespace sfc_slam::features {
struct Features;
}

namespace sfc_slam::map {
class KeyFrame;
class Map;
}

namespace sfc_slam::tracking {
struct TrackResult;
}

namespace sfc_slam::system {

/**
 * @brief 一个特征点在**本帧**的观测状态。
 *
 * `hasMatch` 与 `isInlier` 是两件事，UI 上也要分成两种画法：前者说「这个像素
 * 配到了地图点」，后者说「这条对应通过了重投影检验」。画成一种颜色就分不清
 * 「匹配做错了」和「匹配对了但几何对不上」，而这两者的排查方向完全不同。
 */
struct FeatureObservation {
  /// 本帧像素坐标（列、行）。
  float u = 0.0F;
  float v = 0.0F;
  /// 该对应在**参考关键帧**里的像素坐标；`hasMatch` 为假时是 NaN。
  ///
  /// 为什么不是本帧重投影：匹配线的另一端必须是「参考帧当时看到的那个像素」，
  /// 用重投影画出来的线两端都来自同一个位姿，线长恒为 0，等于没画。
  float referenceU = std::numeric_limits<float>::quiet_NaN();
  float referenceV = std::numeric_limits<float>::quiet_NaN();
  /// 本帧是否配到了地图点。
  bool hasMatch = false;
  /// 该对应是否通过重投影检验（口径与 `TrackResult::inlierCount` 完全一致）。
  bool isInlier = false;
  /// 配对到的地图点编号；`hasMatch` 为假时是 0。
  std::uint64_t mapPointId = 0;
};

/// 本帧新增的一个关键帧。
struct KeyFrameObservation {
  std::uint64_t id = 0;
  /// T_world_camera，画视锥用。
  utils::Mat4 poseWorldToCamera = utils::identityTransform();
};

/// 本帧新增的一个地图点。
struct MapPointObservation {
  std::uint64_t id = 0;
  Eigen::Vector3f positionWorld = Eigen::Vector3f::Zero();
};

/**
 * @brief 一帧的完整现场快照。
 *
 * 只增不改：观察者拿到之后可以随便缓存、上屏、甚至跨线程比较，不必担心下一帧
 * 把它改掉（`assembleObservation` 每次返回全新对象）。
 */
struct FrameObservation {
  /// 从 0 开始的帧序号（与 `System::framesProcessed` 对齐：第 N 帧的 index 是 N）。
  std::size_t frameIndex = 0;
  /// 帧时间戳（秒）。
  double timestamp = 0.0;
  /// 本帧走向。
  FrameStatus status = FrameStatus::kIdle;
  /// 一句话说明（失败原因是排查入口，不要丢）。
  std::string message;
  /// 彩色图尺寸（像素）；首帧之前为 0。
  int imageWidth = 0;
  int imageHeight = 0;
  /// 本帧提取到的特征总数。
  std::size_t detectedFeatures = 0;
  /// 本帧内点数（与 `FrameReport::inlierCount` 同口径）。
  std::size_t inlierCount = 0;
  /// 本帧从进入到返回的墙钟耗时（毫秒，含特征提取）。
  double frameMillis = 0.0;
  /// 本帧是否产出了位姿。失败帧、空帧为假，此时 `poseWorldToCamera` 无意义。
  bool hasPose = false;
  utils::Mat4 poseWorldToCamera = utils::identityTransform();
  /// 逐特征状态，长度等于 `detectedFeatures`。
  std::vector<FeatureObservation> features;
  /// 本帧新增关键帧（按编号升序）。
  std::vector<KeyFrameObservation> newKeyFrames;
  /// 本帧新增地图点（按编号升序）。
  std::vector<MapPointObservation> newMapPoints;
  /// 地图规模（本帧结束时的快照）。
  std::size_t mapKeyFramesTotal = 0;
  std::size_t mapPointsTotal = 0;
  /// 地图结构版本号，用于「地图没变就别重建 3D 缓存」。
  std::uint64_t mapRevision = 0;
  /// 本帧是否来自重定位（而非帧间跟踪）。
  bool relocalizing = false;
  /// 本帧深度图（CV_32F、米）。与 `poseWorldToCamera` 一起才能把场景反投影出来；
  /// 不用时为空。cv::Mat 是引用计数副本，这里复制一次不搬数据。
  cv::Mat depthMeters;
};

/**
 * @brief 观测回调接口。
 *
 * 实现方**不得**在 `onFrame` 里回调 `System`（会在 SLAM 线程里重入），也不得
 * 阻塞——它每帧跑一次，阻塞就等于拖慢 SLAM。正确的做法是拷走需要的字段。
 */
class SystemObserver {
 public:
  virtual ~SystemObserver() = default;
  virtual void onFrame(const FrameObservation& observation) = 0;
};

/**
 * @brief id 水位线：记住「上次报到哪个编号」，下次只报更大的。
 *
 * 地图编号从 1 开始单调递增且永不复用（见 `map::Map` 类注释），所以「新增」
 * 等价于「编号大于水位线」。这比在 `LocalMapper` 里插桩打点便宜得多，也不必
 * 改任何建图代码——建图本来就只往地图里加对象。
 */
struct ObservationWatermark {
  std::uint64_t keyFrameId = 0;
  std::uint64_t mapPointId = 0;
};

/**
 * @brief 在按编号升序排列的对象数组里，找第一个「比水位线新」的下标。
 *
 * 同时把水位线推到数组末尾——调用方用返回的下标切分即可，不必再自己维护
 * 「看到最后一个 id 了」这件事，也就不会出现两处推进不一致。
 *
 * @param ascending 按 `id()` 升序排列的对象指针数组。
 * @param watermark 输入输出水位线；数组为空时保持不变。
 * @return 第一个新对象的下标；全旧或为空时返回 `ascending.size()`。
 */
template <typename ObjectPtr>
[[nodiscard]] std::size_t firstNewIndex(const std::vector<ObjectPtr>& ascending,
                                        std::uint64_t& watermark) {
  if (ascending.empty()) {
    return 0;
  }
  std::size_t index = 0;
  while (index < ascending.size() && ascending[index]->id() <= watermark) {
    ++index;
  }
  // 只前进不后退：`Map` 的编号虽单调，但同一个水位线若被复用到另一张地图上
  // （编号从头开始），退回末尾编号会把重建后的对象全判成「已知」。
  watermark = std::max(watermark, ascending.back()->id());
  return index;
}

/**
 * @brief 装配一帧观测所需的全部输入（全部借用，不持有）。
 *
 * 参数多于 5 个，因此按 R-014 打包成结构体。
 */
struct ObservationInput {
  std::size_t frameIndex = 0;
  double timestamp = 0.0;
  FrameStatus status = FrameStatus::kIdle;
  /// 本帧说明；空指针按空串处理。
  const std::string* message = nullptr;
  int imageWidth = 0;
  int imageHeight = 0;
  /// 本帧特征；空指针表示没有提取到（失败帧仍可能非空）。
  const features::Features* features = nullptr;
  /// 本帧跟踪结果；失败帧为空（此时没有任何对应可画）。
  const tracking::TrackResult* result = nullptr;
  /**
   * @brief 本帧的参考关键帧。
   *
   * 必须是 `trackFrame` **入口处**的 `currentKeyFrame`：插帧之后它会被换成
   * 新插入的那一帧，用它投影出来的参考像素会整体偏到别的视角上。
   */
  const map::KeyFrame* referenceKeyFrame = nullptr;
  const camera::Camera* camera = nullptr;
  const map::Map* map = nullptr;
  /// 本帧位姿；失败帧为空。
  std::optional<utils::Mat4> pose;
  /// 本帧深度图（米）；空指针表示没有深度，稠密重建会跳过这一帧。
  const cv::Mat* depthMeters = nullptr;
  double frameMillis = 0.0;
  bool relocalizing = false;
};

/**
 * @brief 装配一帧观测，并推进水位线。
 *
 * 纯函数（除了推进传入的水位线），不读全局状态、不碰线程，因此可以对着合成
 * 数据单测。`map` 为空时增量与规模都是空值，其余照常填。
 *
 * @param input 全部输入，见 `ObservationInput`。
 * @param watermark 输入输出水位线；同一 `System` 的生命周期内必须只有一份。
 * @return 全新的一份快照。
 */
[[nodiscard]] FrameObservation assembleObservation(const ObservationInput& input,
                                                   ObservationWatermark& watermark);

}  // namespace sfc_slam::system
