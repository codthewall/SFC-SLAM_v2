#pragma once

/**
 * @file local_mapper.h
 * @brief 局部建图：在新关键帧与其共视邻域之间三角化新的地图点。
 *
 * ## 职责边界
 * 本文件只做「产生地图点」这件事，不做优化、不做剔除：
 * - 优化交给 `optimization::Optimizer::localBundleAdjustment`（P7.2 接入）。
 * - 剔除交给另一组规则（P7.3）。
 *
 * 分开的理由很实际：三角化错、优化不动、剔除过狠，是三种症状完全不同的故障，
 * 混在一个类里排查时只能靠猜。每步单独可测，出问题就知道停在哪一步。
 *
 * ## 为什么匹配要在这里做，而不是复用 `FeatureMatcher`
 * `FeatureMatcher::match` 是「整帧对整帧」的通用匹配，带双向校验与全量
 * ratio test，用在局部建图上会误匹配过多：共视关键帧之间本来就重叠很大，
 * 大部分正确匹配落在「已经观测过同一个地图点」的那些特征上，这些配对本该
 * 跳过，让它们参与 ratio test 会挤掉真正的候选。
 *
 * 所以这里做的是**带排除的定向匹配**：只在两端都「还没关联地图点」的特征里
 * 找最近邻，再做 ratio test。语义上窄得多，也就能给出更严格的阈值。
 */

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "mapping/triangulation.h"

namespace sfc_slam::map {
class KeyFrame;
class Map;
class MapPoint;
}  // namespace sfc_slam::map

namespace sfc_slam::mapping {

/**
 * @brief 局部建图配置。
 *
 * 描述子匹配的两个阈值与 `config/tum_rgbd.yaml` 的 FeatureMatcher 段分离：
 * 局部建图两端都已有关键帧位姿，几何约束更强，可以比跟踪阶段更严。
 */
struct LocalMapperConfig {
  /// 参与三角化的共视关键帧上限，按共视强度降序取。
  std::size_t maxCovisibleKeyFrames = 10;
  /**
   * RGB-D：新关键帧的未建点特征若有实测深度，直接用深度反投影建点，不再走两视角三角化。
   *
   * 三角化的前提是两帧射线能交会出稳定解；近距或小基线时视差不足，整片候选会
   * 死在几何门槛上（实测 desk2 的 946 个候选里有 674~727 个卡在「无匹配」），
   * 而深度已经把位置钉死，没有理由再要一次求交。
   *
   * 注意：三角化路径的种子也取自实测深度，所以打开本开关后，深度图上的洞
   * （该像素没有深度）不会被回落到三角化，而是记进 `skippedWithoutDepth`。
   */
  bool useMeasuredDepth = true;
  /// 在共视帧上搜索匹配的像素半径。
  ///
  /// 预测位置来自「新关键帧的实测深度」，误差主要来自深度噪声，
  /// 30px 在 TUM 的 2~4m 量程上足够覆盖，又不至于放进太多无关特征。
  double searchRadiusPixels = 30.0;
  /// 描述子 Hamming 距离上限（0 表示不限制）。
  int maxHammingDistance = 50;
  /// 最近邻距离比阈值，越小越严。
  double nnRatio = 0.8;
  /**
   * 深度直建的点，是否再到共视邻域补挂一条观测。
   *
   * ## 为什么需要
   * 只有一条观测的点进不了任何 BA（`minObservationsPerPoint` 与全局 BA 的
   * `minObservations` 都是 2 起），位置在建点那一刻就冻结了。fr2 全量实测
   * （T1 诊断）：这类点占 55.9%，却贡献 96.1% 的前端残差能量（RMS 8.3 px）。
   *
   * ## 为什么默认关
   * 开启后 ATE 从 32.463 mm 变成 51.331 mm（fr2 全量，2026-12-02），即
   * **本开关单独打开是负收益**——补挂进来的匹配里混着错挂，把点位置拖偏的
   * 量超过了多一条约束赚回来的量。留着这个开关是因为它是「深度直建点能不能
   * 进 BA」的唯一入口，配合更严的补挂门槛（`attachDepthMismatchMeters` 收紧 /
   * `nnRatio` 收紧 / `searchRadiusPixels` 下调）才可能转正。
   * 默认关保证既有序列行为不变（R-034）。
   */
  bool attachDepthPointObservations = false;
  /**
   * 补挂观测时的深度一致性门槛（米）。
   *
   * 伙伴帧在该特征处的实测深度反投影出的三维点，与本条地图点的距离必须
   * 小于此值，否则判为「描述子撞上了邻近的另一个物理点」并跳过。取 0.05
   * 与 `LocalFuseConfig::maxDepthMismatchMeters` 同口径——融合路径已经证明
   * 这个量级能拦住 desk 场景里的错挂。设为 0 或负数表示不做深度校验（不推荐：
   * 实测那样 ATE 会到 51.3 mm）。
   */
  double attachDepthMismatchMeters = 0.05;
  /**
   * 实测深度取样半径（像素）。0 = 单像素最近格（历史行为）。
   *
   * 只影响**建点**用的深度取样（深度直建、三角化种子、伙伴帧深度校验三处同口径），
   * 不影响跟踪阶段的深度门（那一侧由 `Tracking.depthGateRadiusPixels` 独立控制）。
   *
   * 为什么需要：深度图在物体边缘是混像素，单像素取样会把点放到两层表面之间。
   * 取奇数窗口中位数既能压单点噪声，又对边缘的双峰分布稳健。
   * 实测见交接文档 §27。
   */
  int depthSampleRadiusPixels = 0;
  /// 取样邻域跳变门限（米），0 = 不剔除边缘混像素。仅 `radius > 0` 时有意义。
  double depthSampleDiscontinuityMeters = 0.0;
  /// 三角化与几何校验参数。
  TriangulationConfig triangulation;
};

/// 一个成功三角化的新地图点及其来源信息。
struct TriangulatedPoint {
  /// 新建的地图点，非拥有指针（归 `map::Map` 所有）。
  map::MapPoint* mapPoint = nullptr;
  /// 该点在新关键帧里的特征索引。
  std::size_t featureIndex = 0;
  /// 与哪个共视关键帧配对三角化出来的（便于回溯）。0 表示「深度直建、没有配对帧」。
  std::uint64_t partnerKeyFrameId = 0;
  /// 配对关键帧里的特征索引。
  std::size_t partnerFeatureIndex = 0;
  /// 两视角视差（度）。
  double parallaxDegrees = 0.0;
};

/**
 * @brief 一次三角化的统计。
 *
 * 每个计数字段都对应一个具体的「没建成」的理由：只有分开计数，
 * 才能看出地图稀疏是「没匹配上」还是「匹配上了但几何不过关」。
 */
struct TriangulationSummary {
  /// 成功建立的观测与地图点。
  std::vector<TriangulatedPoint> created;
  /// 新关键帧里参与考察的特征数（已关联地图点的不算）。
  std::size_t candidateFeatures = 0;
  /// 该像素没有有效深度（深度图的洞），无法给出三角化的种子。
  std::size_t skippedWithoutDepth = 0;
  /// 在共视邻域里一个描述子匹配都没找到。
  std::size_t skippedWithoutMatch = 0;
  /// 匹配上了但被几何校验拒绝。
  std::size_t rejectedByGeometry = 0;
  /// 三角化时反投影失败或解在无穷远。
  std::size_t rejectedByUnprojection = 0;
  /// 新关键帧里已经关联了地图点、因而无需再三角化的特征数。
  std::size_t skippedAlreadyMapped = 0;
  /// 其中有多少个是「实测深度直建」的（其余靠三角化）。
  std::size_t createdFromDepth = 0;
  /// 走了「深度直建后补挂伙伴观测」这条路的点数（等于尝试补挂的次数）。
  std::size_t depthPointsWithPartner = 0;
  /// 补挂的伙伴观测总数。除以 depthPointsWithPartner 就是补挂的成功率。
  ///
  /// 这个比值是判断 `attachDepthPointObservations` 该不该开的直接依据：
  /// 成功率低说明搜索半径或 Hamming 门槛过严，补挂出去的多半是错挂。
  std::size_t depthPartnerObservations = 0;
};

/**
 * @brief 局部建图器。
 *
 * 无状态：同一份地图、同一个关键帧反复调用会得到一致结果（新建的点会
 * 从候选里排除，因此第二次调用应当不产生新点）。线程安全性同其它模块：
 * 不做内部加锁，首版单线程。
 */
class LocalMapper {
 public:
  /**
   * @brief 构造。
   * @param config 配置，非法时抛 `std::invalid_argument`。
   */
  explicit LocalMapper(LocalMapperConfig config = {});

  [[nodiscard]] const LocalMapperConfig& config() const { return mConfig; }

  /**
   * @brief 用共视邻域三角化新地图点，并把观测写进地图。
   *
   * 只有通过全部几何校验的点才会创建 `MapPoint`，并给新关键帧与配对关键帧
   * 各写一条观测。失败的点不留任何痕迹——宁可少建点，也不留半成品观测。
   *
   * @param map 地图，是观测关系的唯一写入口。
   * @param keyFrame 新插入的关键帧，必须已属于 `map`。
   * @return 本次三角化的统计。
   */
  [[nodiscard]] TriangulationSummary triangulateNewPoints(map::Map& map,
                                                          map::KeyFrame& keyFrame) const;

 private:
  LocalMapperConfig mConfig;
};

/**
 * @brief 校验配置；合法返回空字符串。
 */
[[nodiscard]] std::string validateLocalMapperConfig(const LocalMapperConfig& config);

}  // namespace sfc_slam::mapping
