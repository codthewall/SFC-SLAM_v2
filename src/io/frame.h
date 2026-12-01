#pragma once

/**
 * @file frame.h
 * @brief 一帧已配对、已换算成米制的 RGB-D 输入数据。
 */

#include <opencv2/core.hpp>

#include <string>

namespace sfc_slam::io {

/**
 * @brief 一帧 RGB-D 输入。
 *
 * 深度约定：`depthMeters` 是 CV_32FC1、单位米，**0 表示该像素无有效深度**
 * （与 ORB-SLAM2 的 `d > 0` 判据一致，下游不必再记一套哨兵值）。
 *
 * 之所以在读取阶段就把原始深度换算成米制，而不是把 raw + depthScale 一起往下传：
 * depthScale / depthMin / depthMax 都是**数据集属性**，让每个下游模块各自换算，
 * 迟早会出现两处阈值不一致（一处用 0.1m 起，一处用 0.3m 起），而这种不一致在
 * 轨迹上只表现为「莫名其妙的精度下降」。
 */
struct Frame {
  /// 图像时间戳（秒）。
  double timestamp = 0.0;
  /// 彩色图，CV_8UC3，BGR 通道序。
  cv::Mat color;
  /// 深度图，CV_32FC1，单位米，0 表示无效。
  cv::Mat depthMeters;

  /// 彩色图或深度图为空即视为空帧。
  [[nodiscard]] bool empty() const { return color.empty() || depthMeters.empty(); }
};

/**
 * @brief 把原始深度图换算成米制，并把无效值置 0。
 *
 * 输入类型处理：
 * - CV_16U / CV_16S / CV_8U：视为原始量化值，除以 `depthScale` 得米制；
 * - CV_32F：视为**已经是米制**，只做范围裁剪不再除。
 *
 * 范围裁剪用闭区间 `[depthMin, depthMax]`：区间外的值（0 深度、超出量程的
 * 噪声、以及 depthMax 之外的远景）一律置 0，让下游只有「有效 / 无效」两种状态。
 *
 * @param rawDepth 原始深度图，允许为空（返回空矩阵）。
 * @param depthScale 量化系数，TUM 为 5000（数据集规范里的常数）。
 * @param depthMin 有效下限（米）。
 * @param depthMax 有效上限（米）。
 * @param scaleCorrection 深度通道的标定系数，乘在换算结果上（1.0 表示完全信任
 *        `depthScale`）。它回答的是「这台相机实测的米制深度与真实米制差多少」，
 *        与 `depthScale` 的语义必须分开：前者是数据集规范里的换算常数，后者是
 *        对通道本身的标定。fr2_desk 上 0.9625 把 ATE 从 79.0 mm 压到 33.9 mm，
 *        属于数据侧偏差（交接 §14.20），因此必须能逐序列配置而不是写死。
 * @return CV_32FC1 米制深度图；输入为空时返回空矩阵。
 * @throw std::invalid_argument depthScale 非正、scaleCorrection 非正，或
 *        depthMax <= depthMin。
 */
[[nodiscard]] cv::Mat convertDepthToMeters(const cv::Mat& rawDepth, double depthScale,
                                           double depthMin, double depthMax,
                                           double scaleCorrection = 1.0);

}  // namespace sfc_slam::io
