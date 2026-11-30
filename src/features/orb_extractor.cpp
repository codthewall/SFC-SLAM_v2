#include "features/orb_extractor.h"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace sfc_slam::features {

namespace {

/// 校验配置，非法参数抛 std::invalid_argument 并说明原因。
void validateConfig(const OrbExtractorConfig& config) {
  if (config.nFeatures <= 0) {
    throw std::invalid_argument("OrbExtractor: nFeatures 必须为正，当前 " +
                                std::to_string(config.nFeatures));
  }
  if (config.nLevels <= 0) {
    throw std::invalid_argument("OrbExtractor: nLevels 必须为正，当前 " +
                                std::to_string(config.nLevels));
  }
  if (!(config.scaleFactor > 1.0)) {
    throw std::invalid_argument("OrbExtractor: scaleFactor 必须 > 1，当前 " +
                                std::to_string(config.scaleFactor));
  }
  if (config.fastThreshold <= 0) {
    throw std::invalid_argument("OrbExtractor: fastThreshold 必须为正，当前 " +
                                std::to_string(config.fastThreshold));
  }
  if (config.patchSize % 2 == 0) {
    throw std::invalid_argument("OrbExtractor: patchSize 必须为奇数，当前 " +
                                std::to_string(config.patchSize));
  }
  if (config.oversampleFactor <= 0) {
    throw std::invalid_argument("OrbExtractor: oversampleFactor 必须为正，当前 " +
                                std::to_string(config.oversampleFactor));
  }
  // 降级阈值必须为正且不高于主阈值：比主阈值还高就不是「降级」，
  // 而是悄悄换了另一套更强的提取策略，调参时会得到反直觉的结果。
  if (config.relaxedFastThreshold <= 0) {
    throw std::invalid_argument("OrbExtractor: relaxedFastThreshold 必须为正，当前 " +
                                std::to_string(config.relaxedFastThreshold));
  }
  if (config.relaxedFastThreshold > config.fastThreshold) {
    throw std::invalid_argument("OrbExtractor: relaxedFastThreshold(" +
                                std::to_string(config.relaxedFastThreshold) +
                                ") 不应高于 fastThreshold(" + std::to_string(config.fastThreshold) +
                                ")：降级阈值只能更宽松");
  }
}

/// 把输入图规整成单通道 8 位灰度图；无法转换时返回空矩阵。
cv::Mat toGray(const cv::Mat& image) {
  if (image.empty()) {
    return {};
  }
  if (image.type() == CV_8UC1) {
    return image;
  }
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else if (image.channels() == 4) {
    cv::cvtColor(image, gray, cv::COLOR_BGRA2GRAY);
  } else {
    return {};
  }
  return gray;
}

}  // namespace

OrbExtractor::OrbExtractor(const camera::Camera& camera, OrbExtractorConfig config)
    : mCamera(camera), mConfig(config) {
  validateConfig(mConfig);
  mOrb = cv::ORB::create(
      /*nfeatures=*/mConfig.nFeatures * mConfig.oversampleFactor,
      /*scaleFactor=*/static_cast<float>(mConfig.scaleFactor),
      /*nlevels=*/mConfig.nLevels,
      /*edgeThreshold=*/mConfig.edgeThreshold,
      /*firstLevel=*/0,
      /*WTA_K=*/2,
      /*scoreType=*/cv::ORB::HARRIS_SCORE,
      /*patchSize=*/mConfig.patchSize,
      /*fastThreshold=*/mConfig.fastThreshold);
}

std::vector<int> OrbExtractor::selectUniformly(const std::vector<cv::KeyPoint>& keyPoints,
                                               int cellSize, int target,
                                               const cv::Size& imageSize) {
  if (target <= 0 || keyPoints.empty() || imageSize.width <= 0 || imageSize.height <= 0) {
    return {};
  }

  // 网格退化时直接按响应值取前 target 个。
  if (cellSize <= 0) {
    std::vector<int> indices(keyPoints.size());
    for (std::size_t i = 0; i < indices.size(); ++i) {
      indices[i] = static_cast<int>(i);
    }
    std::stable_sort(indices.begin(), indices.end(), [&keyPoints](int lhs, int rhs) {
      return keyPoints[static_cast<std::size_t>(lhs)].response >
             keyPoints[static_cast<std::size_t>(rhs)].response;
    });
    if (static_cast<int>(indices.size()) > target) {
      indices.resize(static_cast<std::size_t>(target));
    }
    std::sort(indices.begin(), indices.end());
    return indices;
  }

  const int columns = std::max(1, imageSize.width / cellSize);
  const int rows = std::max(1, imageSize.height / cellSize);

  // 每个网格内按响应值降序排好，轮询时每格依次取最优的那个点。
  std::unordered_map<int, std::vector<int>> cells;
  cells.reserve(keyPoints.size());
  for (std::size_t i = 0; i < keyPoints.size(); ++i) {
    const cv::KeyPoint& keyPoint = keyPoints[i];
    const int column = std::clamp(static_cast<int>(keyPoint.pt.x) / cellSize, 0, columns - 1);
    const int row = std::clamp(static_cast<int>(keyPoint.pt.y) / cellSize, 0, rows - 1);
    cells[row * columns + column].push_back(static_cast<int>(i));
  }

  for (auto& [cellIndex, members] : cells) {
    static_cast<void>(cellIndex);
    std::stable_sort(members.begin(), members.end(), [&keyPoints](int lhs, int rhs) {
      return keyPoints[static_cast<std::size_t>(lhs)].response >
             keyPoints[static_cast<std::size_t>(rhs)].response;
    });
  }

  // 轮询：第 round 轮从每个非空网格取第 round 优的点，直到凑够 target。
  // 这样纹理丰富区与贫瘠区以相同权重参与，避免所有点挤在一处。
  std::vector<int> selected;
  selected.reserve(static_cast<std::size_t>(target));
  for (int round = 0; static_cast<int>(selected.size()) < target; ++round) {
    bool pickedAny = false;
    for (int cellIndex = 0; cellIndex < rows * columns; ++cellIndex) {
      const auto iterator = cells.find(cellIndex);
      if (iterator == cells.end()) {
        continue;
      }
      const std::vector<int>& members = iterator->second;
      if (static_cast<std::size_t>(round) >= members.size()) {
        continue;
      }
      selected.push_back(members[static_cast<std::size_t>(round)]);
      pickedAny = true;
      if (static_cast<int>(selected.size()) >= target) {
        break;
      }
    }
    if (!pickedAny) {
      break;  // 所有网格都取完了，点数不足 target 是数据本身的问题
    }
  }

  std::sort(selected.begin(), selected.end());
  return selected;
}

Features OrbExtractor::extract(const cv::Mat& image, const cv::Mat& mask) const {
  return extractWith(mOrb, image, mask);
}

Features OrbExtractor::extractRelaxed(const cv::Mat& image, const cv::Mat& mask) const {
  if (!mRelaxedOrb) {
    mRelaxedOrb = cv::ORB::create(
        /*nfeatures=*/mConfig.nFeatures * mConfig.oversampleFactor,
        /*scaleFactor=*/static_cast<float>(mConfig.scaleFactor),
        /*nlevels=*/mConfig.nLevels,
        /*edgeThreshold=*/mConfig.edgeThreshold,
        /*firstLevel=*/0,
        /*WTA_K=*/2,
        /*scoreType=*/cv::ORB::HARRIS_SCORE,
        /*patchSize=*/mConfig.patchSize,
        /*fastThreshold=*/mConfig.relaxedFastThreshold);
  }
  return extractWith(mRelaxedOrb, image, mask);
}

Features OrbExtractor::extractWith(const cv::Ptr<cv::ORB>& orb, const cv::Mat& image,
                                   const cv::Mat& mask) const {
  const cv::Mat gray = toGray(image);
  if (gray.empty() || !orb) {
    return {};
  }

  std::vector<cv::KeyPoint> detectedKeyPoints;
  cv::Mat detectedDescriptors;
  orb->detectAndCompute(gray, mask, detectedKeyPoints, detectedDescriptors, false);

  if (detectedKeyPoints.empty() || detectedDescriptors.empty()) {
    return {};
  }

  const std::vector<int> selected =
      selectUniformly(detectedKeyPoints, mConfig.gridCellSize, mConfig.nFeatures, gray.size());

  // 先把候选点算成 KeyPoint 并顺手丢掉落在畸变有效域外的点，
  // 再一次性把描述子搬过来 —— 保证关键点与描述子严格一一对应。
  std::vector<KeyPoint> keptKeyPoints;
  std::vector<int> keptSourceRows;
  keptKeyPoints.reserve(selected.size());
  keptSourceRows.reserve(selected.size());

  for (const int index : selected) {
    const cv::KeyPoint& keyPoint = detectedKeyPoints[static_cast<std::size_t>(index)];
    const Pixel pixel(static_cast<double>(keyPoint.pt.x), static_cast<double>(keyPoint.pt.y));

    // 提取阶段就换算出射线方向：跟踪与三角化都要用它，
    // 每个特征点在这里算一次，比在每帧跟踪时重复迭代去畸变便宜得多。
    const std::optional<camera::Point3> bearing = mCamera.unproject(pixel);
    if (!bearing.has_value()) {
      continue;  // 超出畸变有效域或图像范围，该角点无法可靠反投影
    }

    KeyPoint result;
    result.pixel = pixel;
    result.level = keyPoint.octave;
    // ORB 的 size 是描述子采样窗口边长，除以 patchSize 得到该层的相对尺度。
    result.scale = std::pow(mConfig.scaleFactor, keyPoint.octave);
    result.bearing = bearing.value();

    keptKeyPoints.push_back(result);
    keptSourceRows.push_back(index);
  }

  if (keptKeyPoints.empty()) {
    return {};
  }

  Features features;
  features.keyPoints = std::move(keptKeyPoints);
  features.descriptors.create(static_cast<int>(keptSourceRows.size()), kDescriptorBytes, CV_8U);
  for (std::size_t row = 0; row < keptSourceRows.size(); ++row) {
    detectedDescriptors.row(keptSourceRows[row])
        .copyTo(features.descriptors.row(static_cast<int>(row)));
  }

  return features;
}

}  // namespace sfc_slam::features
