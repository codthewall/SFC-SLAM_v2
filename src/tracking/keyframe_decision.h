/**
 * @file keyframe_decision.h
 * @brief 关键帧插入判定：时间触发（c1）与跟踪变弱（c2）的合取，外加内点质量闸门（c3）。
 */

#pragma once

#include <cstddef>
#include <string>

namespace sfc_slam::tracking {

/// 判定结论的原因。命中第一条不满足的闸门即返回。
enum class KeyFrameDecisionReason {
  /// c1a（时间到）与 c2（跟踪变弱）同时成立，内点质量达标——插入。
  kAccepted,
  /// 距上一关键帧已到强制上限，即使跟踪健康也插入（保底）。
  kForcedByMaxInterval,
  /// 紧急通道：跟踪点已掉到参考帧的很小一部分（且内点绝对数仍够），
  /// 不等最小间隔立刻插入——此时再等几帧就没有可用参考帧了。
  kAcceptedEmergency,
  /// 跟踪相对参考帧仍然充分，且未到强制上限——没有插入的理由。
  kTrackingStillStrong,
  /// 跟踪确实变弱，但距上一关键帧还不够久。
  kTooSoon,
  /// 局部建图线程正忙，此时插入只会堆积待处理关键帧。
  kMappingBusy,
  /// 内点比例过低：本帧位姿本身不可靠，插进去会让三角化吃到错位观测。
  kTooFewInliers,
  /// 视差不足：本帧相对参考帧几乎没有平移，插进去只是把同一片观测抄一遍。
  kTooLittleParallax,
};

/// 判定的阈值。
struct KeyFrameDecisionConfig {
  /// c1a：跟踪变弱时，两个关键帧之间至少要隔多少帧。
  int minFramesBetweenKeyFrames = 20;
  /// c1b：强制上限——无论跟踪多健康，隔这么多帧也要插一个。
  ///
  /// 少了这一条，只要跟踪一直顺畅（合成匀速序列、贴桌面慢移）就永远不插帧，
  /// 地图停止增长、视差恒为零，退化成一个只认首帧的 VO。原版 ORB-SLAM3 同样
  /// 有 `mMaxFrames` 兜底。
  int maxFramesBetweenKeyFrames = 30;
  /// c2：跟踪到的地图点占参考帧可见点的比例**低于**此值才算「跟踪变弱」。
  ///
  /// 方向必须记牢：这是「变弱才插」，不是「健康才插」。写成「健康才插」会让
  /// 跟踪顺利时永不插帧（参考帧一直是同一张，视差始终为零），而真正需要新
  /// 参考帧时又被质量闸门拦下——跟踪一旦滑出首帧视野就再也对不上。
  double maxTrackedRatio = 0.9;
  /// c2 的兜底：跟踪点少于这个数时比例已经不可信（几个点也能算出很小的比例）。
  std::size_t minTrackedPoints = 15;
  /// c3：内点占 3D-2D 对应的最低比例。
  double minInlierRatio = 0.25;
  /// 紧急通道阈值：跟踪点占参考帧可见点的比例低于此值，判定「跟踪正在崩」。
  ///
  /// 0.25 与原版 ORB-SLAM `nTrackedMapPoints < nRefMatches * 0.25` 一致。它比
  /// `maxTrackedRatio` 苛刻得多，正是这个「苛刻」让它能区分「需要换参考帧」和
  /// 「马上就没了」：前者还能等最小间隔，后者一秒都等不了。
  double emergencyTrackedRatio = 0.25;
  /// 紧急通道的内点绝对数下限：位姿可信要数内点个数，不看比例。
  ///
  /// 崩塌时比例天然很低（29/166 = 0.17），用比例当闸门等于在北风里关窗——
  /// 越是需要插帧的时刻，比例越难看。
  std::size_t minInlierCount = 20;
  /**
   * c4：中位视差下限（度）。低于它就否决插入（强制上限那条仍放行）。
   *
   * 为什么需要这条：前三条闸门都只是在说「跟踪变弱了」，可是**弱不等于该插帧**。
   * 相机原地转头时跟踪点一样会掉（参考帧视野在滑走），但基线几乎没张开，
   * 此刻插进去的关键帧只能三角化出噪声——基线与深度同量级时深度不确定度
   * 正比于 `z²/(f·b)`，b 趋零则深度发散。desk2 上这一条是「KF 115 → 60–80」
   * 的主要来源：原来的插帧节奏几乎完全由 `maxFramesBetweenKeyFrames` 决定。
   *
   * 2.0° 是经验值：1.0° 在 1 m 处对应基线约 17 mm，深度噪声与 RGB-D 深度
   * 噪声同量级，三角化不出比实测更好的点；4.0° 则在 desk2 的桌面平移速度下
   * 每 6–8 帧才放行一次，插帧过密。
   */
  double minParallaxDeg = 2.0;
  /**
   * c4 的滞回带宽（度）。0 表示关闭，保留原来的硬比较行为。
   *
   * ## 为什么需要这一条
   *
   * 2026-12-02 实测（交接文档 §21）：fr2_desk 的 ATE 对浮点扰动是**确定性混沌**。
   * 同一配置连跑逐字节相同，但 `depthScaleCorrection` 只改 ±0.05%，ATE 就从
   * 32.46 mm 跳到 52.73 mm；13 个相邻取值构成 45.30 ± 4.34 mm 的分布，标定得到的
   * 32.46 mm 落在 −2.96σ，13 个里没有一个接近它。
   *
   * 分叉点已经定位到**关键帧判定**：在 `0.9624` 下 KF19 于 `1311868172.463` 秒
   * 被判定为关键帧，在基线（0.9625）下是 `1311868172.499` 秒——相差 0.036 秒
   * （1 帧）。此后 236 个关键帧的时序整体错开、再没合流。
   *
   * 机制就是这里的硬比较：深度缩放改变反投影点的位置，让某帧的中位视差从
   * 1.99° 变成 2.01°，跨过 `minParallaxDeg` 后「插/不插」翻转，地图生长的
   * 时间轴随之平移一帧。1.99° 与 2.01° 在物理上没有区别，判定结果却通向
   * 两个世界。
   *
   * 加滞回后，落在 `[min - h, min + h]` 带内的帧沿用上一次的判定，
   * 只有明确跨出带才翻转。带宽 0.4° 意味着 1.8°–2.2° 之间不翻转，
   * 这正好覆盖实测的抖动量级。
   *
   * ## 实测数字
   *
   * 把 `minFramesBetweenKeyFrames` 与 `maxFramesBetweenKeyFrames` 都设成 15
   * （纯时间节律，彻底消灭视差闸门的影响）可以把分叉点从 KF19 推到 slot 125，
   * 前 125 个关键帧的时间戳逐位相同——**证明分支敏感度确实来自这里**。
   * 但那版 ATE 是 47.64 mm（基线 32.46 mm），因为扔掉了自适应插帧的收益。
   * 滞回要的是「保留收益、消除敏感度」，不是二选一。
   */
  double parallaxHysteresisDeg = 0.0;
  /**
   * c2（跟踪变弱）的滞回带宽（比例，0 = 关闭）。
   *
   * c4 的滞回单独上过一版，实测只把邻域 ATE 的 σ 从 5.40 mm 压到 3.76 mm
   * （−30%），关键帧时间轴仍在 slot 8–16 处分叉。原因是**四道闸门里有三道是
   * 硬比较**：c2 的 `maxTrackedRatio`、c3 的 `minInlierRatio` 与 c4 的视差。
   * 只软化其中一道，另外两道照样把 1 帧的浮动放大成整条轨迹的错位。
   *
   * 语义与视差闸门一致：`trackedRatio` 落在
   * `[maxTrackedRatio - h, maxTrackedRatio + h]` 带内时沿用上一帧的「变弱」结论。
   * 注意 c2 的方向与 c4 相反——这里「变弱」是**插入的理由**，所以带内保持
   * 上一帧的 `trackingWeak` 值即可，不需要额外翻转。
   *
   * 0.02 覆盖实测的比例抖动（跟踪比例在相邻帧间的变化通常在 0.01–0.03）。
   */
  double trackedRatioHysteresis = 0.0;
  /**
   * c3（内点比例）的滞回带宽（比例，0 = 关闭）。语义同 `trackedRatioHysteresis`：
   * `inlierRatio` 落在 `[minInlierRatio - h, minInlierRatio + h]` 带内时沿用
   * 上一帧的「质量达标」结论。
   *
   * 0.02 同理：内点比例在相邻帧间的抖动与跟踪比例同量级。
   */
  double inlierRatioHysteresis = 0.0;
};

/// 一次判定的输入。
///
/// 全部用「计数」而非「比例」传入，比例在这里算：调用方各处若各算一遍，
/// 分母取谁（参考帧可见点数？上一帧跟踪成功数？）很容易不一致，
/// 而比例算错只会表现为「插入节奏不对」，很难定位。
struct KeyFrameDecisionInput {
  /// 自上一个关键帧以来经过的帧数（不含当前帧）。
  int framesSinceLastKeyFrame = 0;
  /// 局部建图是否空闲。
  bool localMappingIdle = true;
  /// 当前帧成功跟踪到的地图点数（c2 的分子）。
  std::size_t trackedMapPoints = 0;
  /// 参考帧可见的地图点总数（c2 的分母）。
  std::size_t referenceMapPoints = 0;
  /// PnP 内点数。
  std::size_t inlierCount = 0;
  /// 参与 PnP 的 3D-2D 对应数（c3 的分母）。
  std::size_t correspondenceCount = 0;
  /**
   * 本帧相对参考关键帧的中位视差（度，c4 的输入）。
   *
   * 由跟踪器用「最终位姿与参考帧位姿对同一批对应点张成的视线夹角中位数」给出。
   * 默认 0 意味着「不知道视差」——为了让旧调用点行为不变，视差闸门只在
   * `medianParallaxDeg > 0` 时才可能拦下（见 decide()），显式传 0 是「未测量」，
   * 不是「确实没有视差」。要表达后者请传一个极小的正数。
   */
  double medianParallaxDeg = 0.0;
  /**
   * 上一帧的视差闸门结论（c4 的滞回状态）。只有 `parallaxHysteresisDeg > 0` 时
   * 才会被读到，默认 false 等价于「上一帧没过闸门」。
   *
   * 语义：当中位视差落在 `[minParallaxDeg - h, minParallaxDeg + h]` 这条带里时，
   * 判定沿用这里传进来的结论，不按当前视差值重新比较。带外则照常按阈值判。
   * 调用方每帧把 `KeyFrameDecision::parallaxGateOpen` 存下来回填即可。
   */
  bool parallaxGateOpen = false;
  /**
   * 上一帧的「跟踪变弱」结论（c2 的滞回状态）。
   *
   * 方向提醒：c2 里「变弱」是**插入的理由**，所以这里 true 表示上一帧被判为
   * 跟踪变弱。只有 `trackedRatioHysteresis > 0` 时才会被读到。
   */
  bool trackingWeak = false;
  /**
   * 上一帧的「内点质量达标」结论（c3 的滞回状态）。
   *
   * true 表示上一帧的内点比例通过了 `minInlierRatio`。只有
   * `inlierRatioHysteresis > 0` 时才会被读到。
   */
  bool inlierQualityOk = true;
};

/// 判定结果。除了「插不插」还带上算出的两个比例与实际命中的闸门，
/// 便于日志定位是哪一条拦下的。
struct KeyFrameDecision {
  /// 是否插入关键帧。
  bool insert = false;
  /// 命中的闸门（`kAccepted` 表示插入）。
  KeyFrameDecisionReason reason = KeyFrameDecisionReason::kTooSoon;
  /// 跟踪到的地图点比例，分母为 0 时记 0。
  double trackedRatio = 0.0;
  /// 内点比例，分母为 0 时记 0。
  double inlierRatio = 0.0;
  /// 本帧相对参考帧的中位视差（度），原样抄自输入，便于日志对照。
  double medianParallaxDeg = 0.0;
  /**
   * 本次判定后视差闸门的开合状态，供下一帧作为 `parallaxGateOpen` 回填。
   *
   * 只有 `parallaxHysteresisDeg > 0` 时才有意义——那是唯一会因为历史状态而
   * 得出与「直接比较」不同结论的地方。带宽为 0 时它恒等于
   * `medianParallaxDeg >= minParallaxDeg`（未测量视差时恒 true）。
   */
  bool parallaxGateOpen = true;
  /**
   * 本次判定后的「跟踪变弱」结论，供下一帧作为 `input.trackingWeak` 回填。
   *
   * 带宽为 0 时它恒等于「比例低于 maxTrackedRatio 且点数够」的原始判断。
   */
  bool trackingWeak = false;
  /**
   * 本次判定后的「内点质量达标」结论，供下一帧作为 `input.inlierQualityOk` 回填。
   *
   * 带宽为 0 时它恒等于「内点数与内点比例都过门槛」的原始判断。
   */
  bool inlierQualityOk = true;
  /// 人类可读的一句话结论，用于日志。
  [[nodiscard]] std::string describe() const;
};

/**
 * @brief 关键帧插入判定器。
 *
 * 与 ORB-SLAM3 `NeedNewKeyFrame()` 的对应关系（纯 RGB-D，无 IMU，故 c1c 不参与）：
 * - `c1` 时间触发：距上一关键帧 ≥ `minFramesBetweenKeyFrames` 帧。
 * - `c2` 跟踪变弱：`trackedMapPoints / referenceMapPoints < maxTrackedRatio`，
 *   且 `trackedMapPoints` 超过 `minTrackedPoints` 才有意义。
 * - `c3` 位姿可靠：`inlierCount / correspondenceCount ≥ minInlierRatio`。
 *
 * 插入条件为 `c1 && c2 && c3`（另需局部建图空闲）。
 *
 * 另有一条**紧急通道**：跟踪点掉到 `emergencyTrackedRatio` 以下且内点数仍达
 * `minInlierCount` 时，跳过 `c1` 的间隔闸门与 `c3` 的比例闸门直接插入。少了它，
 * 跟踪崩塌的那几帧会先被记成 `kTooSoon`，等间隔够了跟踪点已经掉到
 * `minTrackedPoints` 以下，`c2` 连「变弱」都不再成立，随即整段丢失。
 *
 * **`c2` 的方向是这里最容易写反的一处**。原版 `thRefRatio = 0.9` 是拿来判
 * 「相对参考帧丢了多少点」，属于「需要新参考帧」的信号；把它读成「跟踪要
 * 保持 90% 以上才配插帧」会让逻辑整个倒过来：跟踪越顺利越不插帧，参考帧
 * 永远是同一张，视差恒为零，一旦滑出视野就直接丢失。
 */
class KeyFrameDecider {
 public:
  /**
   * @param config 判定阈值。
   * @throw std::invalid_argument 阈值非法（帧数下限 < 1、比例不在 [0, 1]、
   *        `minTrackedPoints` 为 0）。
   */
  explicit KeyFrameDecider(KeyFrameDecisionConfig config = {});

  /// 当前阈值。
  [[nodiscard]] KeyFrameDecisionConfig config() const { return mConfig; }

  /// 做一次判定。纯函数，不改内部状态——「距上一关键帧多少帧」由调用方持有。
  [[nodiscard]] KeyFrameDecision decide(const KeyFrameDecisionInput& input) const;

 private:
  KeyFrameDecisionConfig mConfig;
};

}  // namespace sfc_slam::tracking
