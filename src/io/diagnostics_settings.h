#pragma once

/**
 * @file diagnostics_settings.h
 * @brief 精度诊断段的配置：控制离线归因跑不跑、怎么分桶。
 *
 * ## 为什么单独成一个头文件，而不是塞进 OutputSettings
 * `OutputSettings` 管的是「结果落在哪、日志多吵」，属于交付面；诊断开关管的是
 * 「多算一遍统计」，属于分析面。两者的生命周期不同：诊断开关会随下一轮归因结束
 * 被删掉或改形，交付面的字段则要长期稳定。混在一个结构体里，删诊断时容易连带
 * 动到输出契约。
 *
 * ## 为什么默认全关（R-034 的口径）
 * 诊断要在 `System::shutdown()` 里遍历整张地图的每条观测。fr2_desk 有 2940 帧、
 * 数万个地图点，这一次遍历是纯额外开销；默认打开等于让所有既有探针的 wall time
 * 平移，历史数字不再可比。需要的人在自己那条序列的 yaml 里显式 opt-in。
 */

#include <string>

namespace sfc_slam::io {

/**
 * @brief 精度诊断开关。
 *
 * 整段 `Diagnostics` 是可选的：旧配置文件里没有这一段时全部取默认（全关）。
 */
struct DiagnosticsSettings {
  /// 是否在关闭时输出前端残差分桶报告（可选，缺省 false）。
  bool frontendResiduals = false;
  /// 残差阈值的「大残差」判定（像素，可选，缺省 4.0）。
  ///
  /// 取 4.0 是为了和 `Tracking.pnpReprojectionError` 用同一把尺子：超过它的观测
  /// 在 PnP 里本来就不算内点，这里的超阈值占比可以直接读成「BA 之后还剩多少
  /// 本该被拒的观测」。
  double inlierThresholdPixels = 4.0;
  /// 图像网格的列数（可选，缺省 8）。
  int gridColumns = 8;
  /// 图像网格的行数（可选，缺省 6）。
  ///
  /// 8×6 = 48 格对应 640×480 上的 80×80 像素块。再细就每格样本太少、均值不稳；
  /// 再粗就看不出「误差集中在图像边缘」这种形态。
  int gridRows = 6;
  /// 是否输出优化图连通性统计（可选，缺省 false）。
  ///
  /// 量的是「一个地图点最多把相隔多少个关键帧连起来」。重投影残差只约束点与它的
  /// 观测者，若所有点都只被相邻几帧共享，长程漂移在优化图上不可观测——这时
  /// 唯一能打断累积的是闭环。要不要继续拧 BA，取决于这个数。
  bool mapConnectivity = false;
  /// 判定「长程」的关键帧序号差（可选，缺省 20）。
  ///
  /// 30 fps、每 12.5 帧一个关键帧时，20 约等于 8 秒的间隔。
  int longRangeKeyFrameGap = 20;
  /// 是否估计焦距缩放（可选，缺省 false）。
  ///
  /// 只报不写：算出「数据希望的焦距 / 标定焦距」，但不改优化里的内参。理由是
  /// 内参比点位置更全局，一旦放开，任何系统性残差都能被它吃掉（参考
  /// `globalBaMinObservations` 4→2 的先例：地图 RMS 从 5.79 降到 3.95 px，
  /// ATE 只动 0.4 mm）。先量出偏多少，才知道值不值得放开。
  bool focalRefinement = false;
};

}  // namespace sfc_slam::io
