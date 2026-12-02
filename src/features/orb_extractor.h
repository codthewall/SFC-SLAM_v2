#pragma once

/**
 * @file orb_extractor.h
 * @brief 基于 OpenCV ORB 的特征提取器实现。
 *
 * 首版直接用 OpenCV 的 ORB（ADR-0003：先库拼装跑通，再逐块自研）。
 * 与 OpenCV 原生用法的两点差别：
 *  1. 提取后做一轮**网格轮询均匀化**，避免 OpenCV 输出在纹理密集区堆积；
 *  2. 每个关键点在提取阶段就把像素换算成去畸变归一化射线（bearing），
 *     顺带丢弃落在畸变有效域之外的角点（见 PinholeRgbdCamera 的说明）。
 */

#include <opencv2/features2d.hpp>
#include <vector>

#include "camera/camera.h"
#include "features/feature_extractor.h"

namespace sfc_slam::features {

/**
 * @brief OrbExtractor 的可配置参数，字段名与 config/tum_rgbd.yaml 的 ORBExtractor 段对应。
 */
struct OrbExtractorConfig {
  /// 每帧目标特征点数。
  int nFeatures = 1000;
  /// 金字塔层数。
  int nLevels = 8;
  /// 金字塔相邻层尺度比。
  double scaleFactor = 1.2;
  /// FAST 角点阈值（映射到 OpenCV ORB 的 fastThreshold）。
  int fastThreshold = 20;
  /// 次低阈值，仅在自研 FAST 回溯时使用；OpenCV ORB 不具备该机制。
  int minFastThreshold = 7;
  /**
   * 降级提取时使用的 FAST 阈值。
   *
   * 只在 `extractRelaxed()` 里生效：当上一帧的特征数塌到目标值的一半以下
   * （弱纹理、运动模糊、大面积过曝），继续用 20 的阈值只会提取出同一批正在
   * 消失的点，跟踪比例断崖下跌、连丢三帧判 LOST。降到 12 能捞回一批对比度
   * 偏低但几何上可用的角点，代价是描述子质量略降——所以只在塌方时用，
   * 恢复到正常水平就立刻退回 `fastThreshold`（判定在 System 侧）。
   *
   * ORB-SLAM 的 iniThFAST/minThFAST 双阈值回溯是自研 FAST 才有的能力，
   * OpenCV 的 ORB 只接受单一阈值，所以这里只降主阈值、不模拟回溯。
   */
  int relaxedFastThreshold = 12;
  /// 均匀化网格边长（像素），<= 0 表示跳过均匀化。
  int gridCellSize = 32;
  /// 边界阈值：靠近图像边缘该距离内的角点被丢弃（ORB 描述子采样不到完整邻域）。
  int edgeThreshold = 31;
  /// 描述子采样窗口边长。
  int patchSize = 31;
  /// 过采样倍数：先提取 oversampleFactor × nFeatures 个点，再均匀化降到 nFeatures。
  ///
  /// 取 1 时均匀化只能丢点、无法补点，容易让总数明显低于目标；
  /// ORB-SLAM 的做法是分层四叉树分裂，这里用「过采样 + 网格轮询」取得近似效果。
  int oversampleFactor = 2;
  /**
   * @brief 关键点亚像素精化窗口半径（像素）；0 表示关闭。
   *
   * OpenCV 的 ORB 输出的 `pt` 是整数像素：同一个物理角点在两帧里会被量化到不同的
   * 整格，量化误差均匀分布在 ±0.5 px。`cornerSubPix` 把它压到约 ±0.1 px，代价是每帧
   * 多一次 5×5 邻域的迭代拟合。
   *
   * 只精化**坐标**，不重算描述子——描述子是 ORB 在原始像素位置算出来的，亚像素位移
   * 不足 1 px，对 32 字节二值描述子的影响远小于重新提取一次带来的不一致。
   */
  int subpixelRefineWindow = 0;
};

/**
 * @brief 基于 OpenCV ORB 的特征提取器。
 *
 * 依赖注入一个 Camera，用于把像素换算成去畸变射线。构造时校验配置，
 * 非法参数直接抛 std::invalid_argument（配置错误属于开发期问题，不该静默降级）。
 *
 * 线程安全性：extract 是 const，但内部复用的 cv::ORB 对象带可变状态，
 * 因此本类**只保证单线程调用安全**。ADR-0005 的首版单线程模型下没有影响；
 * 进入 P2 多线程阶段时需要为每个线程各持一个实例。
 */
class OrbExtractor final : public FeatureExtractor {
 public:
  /// ORB 描述子字节数（256 bit）。
  static constexpr int kDescriptorBytes = 32;

  /**
   * @brief 构造。
   * @param camera 相机模型，生命周期必须覆盖本对象；不持有所有权。
   * @param config 提取参数。
   * @throws std::invalid_argument 参数非法时抛出，附带具体原因。
   */
  OrbExtractor(const camera::Camera& camera, OrbExtractorConfig config);

  /**
   * @brief 在灰度图上提取特征。
   * @param image 单通道 8 位灰度图；三通道会被自动转灰度。空图返回空结果。
   * @param mask 可选掩码，非零像素才参与提取；空矩阵表示全图。
   * @return 关键点与描述子；两者行数严格相等。
   */
  [[nodiscard]] Features extract(const cv::Mat& image, const cv::Mat& mask) const override;

  /**
   * @brief 用降级阈值（`relaxedFastThreshold`）再提取一次。
   *
   * 接口与 `extract()` 完全一致，只是 FAST 阈值更低、能捞回低对比度角点。
   * 由调用方在「上一帧特征数塌方」时选用；本类不自己判断该不该降级，
   * 因为「塌了没有」是帧序列层面的状态，提取器保持无状态才好测。
   *
   * @param image 单通道 8 位灰度图；三通道会被自动转灰度。空图返回空结果。
   * @param mask 可选掩码，非零像素才参与提取；空矩阵表示全图。
   * @return 关键点与描述子；两者行数严格相等。
   */
  [[nodiscard]] Features extractRelaxed(const cv::Mat& image, const cv::Mat& mask) const override;

  [[nodiscard]] const char* name() const override { return "OrbExtractor"; }

  [[nodiscard]] const OrbExtractorConfig& config() const { return mConfig; }

  /**
   * @brief 均匀化：按网格轮询挑选目标数量的关键点索引。
   *
   * 单独暴露为静态函数，便于在单元测试里直接验证均匀化行为，
   * 不必构造图像和相机。
   *
   * @param keyPoints OpenCV 关键点（用 octave 与 response）。
   * @param cellSize 网格边长（像素），<= 0 时直接返回前 target 个索引。
   * @param target 期望保留的数量。
   * @param imageSize 图像尺寸，用于算网格行列数。
   * @return 升序排列的保留索引。
   */
  [[nodiscard]] static std::vector<int> selectUniformly(const std::vector<cv::KeyPoint>& keyPoints,
                                                        int cellSize, int target,
                                                        const cv::Size& imageSize);

 private:
  /// 用指定的 OpenCV ORB 实例跑一遍完整流程（提取 → 均匀化 → 转射线）。
  [[nodiscard]] Features extractWith(const cv::Ptr<cv::ORB>& orb, const cv::Mat& image,
                                     const cv::Mat& mask) const;

  const camera::Camera& mCamera;
  OrbExtractorConfig mConfig;
  /// cv::ORB::detectAndCompute 不是 const 方法，因此这里必须 mutable。
  mutable cv::Ptr<cv::ORB> mOrb;
  /// 降级实例：首次 `extractRelaxed()` 时才创建，正常路径不会构造它。
  mutable cv::Ptr<cv::ORB> mRelaxedOrb;
};

}  // namespace sfc_slam::features
