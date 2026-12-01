#pragma once

/**
 * @file loop_detector.h
 * @brief 闭环检测：空间邻近选候选 + 描述子比值匹配 + PnP 几何校验。
 *
 * ## 为什么候选靠地图里的距离选，而不是靠外观
 *
 * 最初这里实现的是「描述子分桶倒排索引」：把每条 ORB 描述子的 32 字节用 FNV-1a
 * 折成一个桶号，两帧签名取交集算相似度。在 desk2 全量上实测失败得很干净——每帧
 * 签名约 970 个桶、几乎两两不同，**同一处回访的得分也低于 0.10**，97 个关键帧
 * 一个候选都没选出来。原因很直接：ORB 描述子的每一位都是二值比较结果，换视角会
 * 翻掉十几个 bit，而逐字节哈希对任何一个 bit 都极度敏感，所以桶号等于「这份
 * 描述子一字不差」的指纹，只能认出完全相同的帧。
 *
 * 要做真正的词袋得先训词典（或引入 DBoW2），这与「先精度、后闭环、不引重依赖」
 * 的取舍冲突。更便宜的替代是**用地图自己的度量**：闭环的前提本来就是「回到曾经
 * 到过的地方」，而地图里已经有每个关键帧的位姿。于是候选 = 与当前帧相机中心相距
 * `maxCandidateDistanceMeters` 以内、且编号差够大的近邻关键帧，按距离升序取前
 * `maxCandidates` 个。漂移在 0.2 m 量级（desk2 全量实测），0.8 m 的半径足够宽。
 *
 * 代价与约束：候选正确性完全压在后面的比值匹配 + PnP 上，所以那两道闸门必须守着
 * 保守值；距离半径也不能开太大，否则每帧都会去试几个无关候选，白烧 PnP。
 *
 * ## 为什么校验必须用候选帧观测到的地图点
 *
 * 用当前帧自己的地图点做 PnP，残差恒为 0，什么也纠不了；只有用**回路起点附近、
 * 由早期位姿建立的地图点**，PnP 才会把已经飘走的当前帧拉回去——这正是闭环纠漂移
 * 的全部原理。
 *
 * ## 为什么这里自己调 cv::solvePnPRansac
 * `sfc_mapping` 不依赖 `sfc_tracking`（依赖方向单向，见 CMakeLists.txt 的注释），
 * 为了一个 PnP 调用把 tracking 拖进 mapping 会把分层打乱。所以这里直接调 OpenCV 的
 * RANSAC PnP，与 `tracking::detail::solvePnpPose` 的差别只有两点：入参用相机模型
 * 去畸变后的归一化坐标（阈值按 fx 折算回像素），以及不使用运动模型初值。
 */

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "utils/se3.h"

namespace sfc_slam::map {
class KeyFrame;
class Map;
}  // namespace sfc_slam::map

namespace sfc_slam::mapping {

/**
 * @brief 闭环检测参数。
 *
 * 每个字段都有保守默认值：宁可漏检，不可误检——一次误闭环会把整张地图拧到
 * 错误方向，而漏检只是继续漂移。
 */
struct LoopDetectorConfig {
  /// 候选与当前帧的编号差下限；太近的帧本来就该由局部建图接上，不做闭环。
  std::uint64_t minKeyFrameGap = 15;
  /// 候选帧相机中心与当前帧的最大距离（米）；即「回到同一处」的判定半径。
  ///
  /// desk2 全量实测末端漂移 0.21 m，取 0.8 m 留足余量；再大就会把过道对面的
  /// 关键帧也拉进来，白烧 PnP。
  double maxCandidateDistanceMeters = 0.8;
  /// 每次最多校验的候选数（按距离升序取）。
  std::size_t maxCandidates = 3;
  /// 描述子匹配的 Hamming 硬门。
  int maxHammingDistance = 64;
  /// Lowe 比值检验上限。
  double ratioTest = 0.8;
  /// RANSAC 重投影阈值，单位像素；内部按 fx 折算成归一化坐标的阈值。
  double pnpReprojectionError = 5.0;
  /// RANSAC 迭代次数。
  int pnpIterations = 200;
  /// RANSAC 置信度。
  double pnpConfidence = 0.99;
  /// 通过校验所需的最少对应数（进入 PnP 之前）。
  std::size_t minCorrespondences = 24;
  /// 通过校验所需的最少内点数。
  std::size_t minInliers = 30;
  /// 通过校验所需的最少内点比例。
  double minInlierRatio = 0.25;
  /// 触发回写所需的最小漂移（米）。
  ///
  /// 漂移 1 cm 的回路修不修都一样，但位姿图回写要重算整图（实测 54 帧 / 2.8 万点），
  /// 而且会打断后续帧的跟踪一致性。实测 desk2 全量的闭环漂移分布：多数在 1–4 cm、
  /// 少数 8–21 cm，所以门槛取 3 cm，只做「真的有账要还」的回路。
  double minDriftMeters = 0.03;
  /// PnP 位姿与里程计位姿的最大允许平移差；超过即判为误匹配。
  ///
  /// 这个量的物理含义就是环路处的累计漂移，desk2 全量实测末端 0.21 m。
  /// 门限留在 1 m：真实漂移不可能超过它，而误匹配的位姿偏移通常是米级。
  double maxDriftMeters = 1.0;

  /// 是否用「描述子相似度」而不是「相机中心距离」挑候选。
  ///
  /// fr2_desk 全量实测：纯距离候选（1.5 m 内 + 编号差 60）在 2940 帧里只触发 6 次闭环，
  /// ATE 只从 90.5 mm 掉到 86.3 mm —— 绕着桌子走时视角大量重复、位置却不重合，
  /// 距离判据抓不到。改成外观检索后同一段回访能进候选。
  bool appearanceRetrievalEnabled = true;
  /// 外观签名的哈希桶数；每个描述子按 8 字节切成 4 段各投一票。
  std::size_t retrievalBins = 8192;
  /// 两个签名共享桶数 / 较小签名桶数的下限；低于它就不进 PnP。
  double minSharedRatio = 0.05;
  /// 外观候补还要过的距离硬门（米）：把「完全不同的房间」排除，但比纯距离判据宽得多。
  double retrievalMaxDistanceMeters = 4.0;

  /// 是否在全部候选里挑内点最多的那条约束，而不是「第一个通过就返回」。
  ///
  /// fr2_desk 实测：同一段回访里候选按相似度排序，先通过的未必是重叠最多的那对
  /// （KF6↔221 与 KF7↔218 相差 4.7 mm ATE）。开关打开后要把 `maxCandidates` 个候选
  /// 都跑一遍 PnP，代价是几毫秒。
  bool selectBestCandidate = false;

  /// 同一处回路要连续被认回几次才接受；1 表示不确认（即历史行为）。
  ///
  /// 单帧的 PnP 解有偶然性：候选刚好在视野边缘时内点偏少，回写的约束就偏弱。
  /// 要求连续几次都指到同一处，等于等到重叠最好的那一刻再动手。
  std::size_t confirmationAttempts = 1;

  /// 两次确认之间允许的候选编号差（关键帧数）；超过就当作「换了一处」重新计数。
  std::uint64_t confirmationGap = 15;
};

/**
 * @brief 一条通过几何校验的闭环约束。
 *
 * 位姿方向与全项目一致：`candidateToCurrent` 满足
 * `poseOf(current) = poseOf(candidate) * candidateToCurrent`，
 * 即它是 T_candidate_current（把 current 系坐标搬到 candidate 系）。
 */
struct LoopConstraint {
  /// 触发闭环的当前关键帧编号。
  std::uint64_t currentId = 0;
  /// 被认回的早期关键帧编号。
  std::uint64_t candidateId = 0;
  /// T_candidate_current，来自候选帧地图点对当前帧的 PnP。
  utils::Mat4 candidateToCurrent = utils::identityTransform();
  /// PnP 内点数。
  std::size_t inliers = 0;
  /// PnP 位姿与里程计位姿的平移差，米；即本次检测到的漂移量。
  double driftMeters = 0.0;
};

/**
 * @brief 闭环检测器。
 *
 * 无状态地扫描地图即可工作（关键帧百级，每帧扫一遍是微秒量级），因此不需要
 * 维护额外的索引，也不需要 indexKeyFrame 之类的生命周期约定。
 *
 * 线程安全性：不加锁。只在单线程流水线里使用（P4 的异步建图若把这个类搬走，
 * 需随地图一起加锁）。
 */
class LoopDetector {
 public:
  /// 用给定参数构造；默认参数即 `LoopDetectorConfig` 的默认值。
  explicit LoopDetector(LoopDetectorConfig config = LoopDetectorConfig{});

  /**
   * @brief 为当前关键帧检索并校验一个闭环约束。
   * @param map 地图，用于遍历历史关键帧并取回候选的观测与地图点位置。
   * @param current 当前关键帧；必须已在地图中。
   * @return 通过几何校验的约束；没有可靠候选时返回空。
   */
  [[nodiscard]] std::optional<LoopConstraint> detect(const map::Map& map,
                                                     const map::KeyFrame& current) const;

  /// 当前参数。
  [[nodiscard]] const LoopDetectorConfig& config() const { return mConfig; }

 private:
  /// 候选与当前帧的相机中心距离。
  struct Candidate {
    std::uint64_t id = 0;
    double distanceMeters = 0.0;
    /// 外观相似度（共享桶比例）；纯距离候选填 0。
    double similarity = 0.0;
  };

  /// 按编号差与相机中心距离挑候选，按距离升序截断到 maxCandidates。
  [[nodiscard]] std::vector<Candidate> distanceCandidates(const map::Map& map,
                                                          const map::KeyFrame& current) const;

  /**
   * @brief 按描述子相似度挑候选（min-hash 风格的倒排签名）。
   *
   * 每帧的签名只算一次并缓存（关键帧的描述子构造后不再变），所以每次检测的代价是
   * 「O(桶数) 比一遍 + 少量 PnP」。
   */
  [[nodiscard]] std::vector<Candidate> appearanceCandidates(const map::Map& map,
                                                            const map::KeyFrame& current) const;

  /// 关键帧的描述子签名：排序去重的桶编号。
  [[nodiscard]] const std::vector<std::uint32_t>& signatureOf(const map::KeyFrame& keyFrame) const;

  /// 对一个候选做描述子匹配 + PnP 校验。
  [[nodiscard]] std::optional<LoopConstraint> verifyCandidate(const map::KeyFrame& current,
                                                              const map::KeyFrame& candidate) const;

  /**
   * @brief 时间确认：同一处回路连续被认回 `confirmationAttempts` 次才放行。
   * @param constraint 本次校验通过的约束。
   * @return 达到确认次数返回 true；否则记下候选并返回 false。
   *
   * 计数状态挂在检测器上（`mutable`），与 `mSignatures` 一样属于「检测器的记忆」；
   * `detect()` 仍可在单线程流水线里按 const 调用。
   */
  [[nodiscard]] bool confirmed(const LoopConstraint& constraint) const;

  LoopDetectorConfig mConfig;
  /// 关键帧编号 → 描述子签名；签名只依赖描述子，构造后不变，可安全缓存。
  mutable std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> mSignatures;
  /// 时间确认的待定候选编号（0 表示没有待定）与已连认次数。
  mutable std::uint64_t mPendingCandidate = 0;
  mutable std::size_t mPendingCount = 0;
};

}  // namespace sfc_slam::mapping
