#include <gtest/gtest.h>

#include <cmath>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"
#include "features/orb_extractor.h"

namespace sfc_slam::features {
namespace {

/// 无畸变针孔，用于把「提取」与「畸变有效域丢点」两件事分开验证。
camera::CameraIntrinsics makeIdealIntrinsics() {
  camera::CameraIntrinsics k;
  k.fx = 500.0;
  k.fy = 500.0;
  k.cx = 320.0;
  k.cy = 240.0;
  k.width = 640;
  k.height = 480;
  return k;
}

/// TUM freiburg1 标定，带强畸变。
camera::CameraIntrinsics makeTumIntrinsics() {
  camera::CameraIntrinsics k;
  k.fx = 517.3;
  k.fy = 516.5;
  k.cx = 318.6;
  k.cy = 255.3;
  k.k1 = 0.2624;
  k.k2 = -0.9531;
  k.p1 = 0.0054;
  k.p2 = 0.0026;
  k.width = 640;
  k.height = 480;
  return k;
}

OrbExtractorConfig makeConfig() {
  OrbExtractorConfig config;
  config.nFeatures = 200;
  config.nLevels = 4;
  config.scaleFactor = 1.2;
  config.fastThreshold = 20;
  config.gridCellSize = 32;
  config.oversampleFactor = 2;
  return config;
}

/**
 * @brief 合成一张纹理丰富的测试图。
 *
 * 用规则棋盘 + 随机斑点：棋盘保证角点稳定存在（可重复性测试依赖它），
 * 斑点保证响应值有差异、均匀化有可观察的效果。
 */
cv::Mat makeCheckerboard(int size = 480, int squareSize = 40) {
  cv::Mat image(size, size, CV_8UC1, cv::Scalar(0));
  for (int y = 0; y < size; y += squareSize) {
    for (int x = 0; x < size; x += squareSize) {
      const bool isWhite = ((x / squareSize) + (y / squareSize)) % 2 == 0;
      if (isWhite) {
        cv::rectangle(image, cv::Rect(x, y, squareSize, squareSize), cv::Scalar(255), cv::FILLED);
      }
    }
  }
  return image;
}

/// 一张纯色图：没有任何角点。
cv::Mat makeFlatImage(int width = 640, int height = 480) {
  return cv::Mat(height, width, CV_8UC1, cv::Scalar(128));
}

/**
 * @brief 低对比度棋盘：相邻格只差 `contrast` 个灰度级。
 *
 * 用来区分主阈值与降级阈值。实测（480×480、格宽 40 px、OpenCV 4.x HARRIS_SCORE）：
 * 对比度 32 在 fastThreshold=20 下检出 0 点、在 12 下检出 40 点，
 * 正好是自适应的两极样本。
 *
 * 注意 ORB 的有效检出边界并不等于 fastThreshold 本身：对比度 16 要到阈值 4 才出点，
 * 因为金字塔与 HARRIS 打分都在压低弱边界的响应，所以这里用 32 而不是「略高于阈值」的数。
 */
cv::Mat makeLowContrastCheckerboard(int contrast = 32, int size = 480, int squareSize = 40) {
  cv::Mat image(size, size, CV_8UC1, cv::Scalar(100));
  for (int y = 0; y < size; y += squareSize) {
    for (int x = 0; x < size; x += squareSize) {
      const bool isBright = ((x / squareSize) + (y / squareSize)) % 2 == 0;
      if (isBright) {
        cv::rectangle(image, cv::Rect(x, y, squareSize, squareSize),
                      cv::Scalar(100 + contrast), cv::FILLED);
      }
    }
  }
  return image;
}

}  // namespace

// ---------- 配置校验 ----------

TEST(OrbExtractor, RejectsInvalidConfig) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());

  // 注意：EXPECT_THROW 是宏，花括号里的逗号会被当成参数分隔符，
  // 因此这里必须用圆括号构造，不能用 OrbExtractor{a, b}。
  OrbExtractorConfig zeroFeatures = makeConfig();
  zeroFeatures.nFeatures = 0;
  EXPECT_THROW(OrbExtractor(camera, zeroFeatures), std::invalid_argument);

  OrbExtractorConfig badScale = makeConfig();
  badScale.scaleFactor = 0.8;
  EXPECT_THROW(OrbExtractor(camera, badScale), std::invalid_argument);

  OrbExtractorConfig evenPatch = makeConfig();
  evenPatch.patchSize = 32;
  EXPECT_THROW(OrbExtractor(camera, evenPatch), std::invalid_argument);

  OrbExtractorConfig zeroLevels = makeConfig();
  zeroLevels.nLevels = 0;
  EXPECT_THROW(OrbExtractor(camera, zeroLevels), std::invalid_argument);
}

TEST(OrbExtractor, ExposesGivenConfigAndName) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  EXPECT_EQ(extractor.config().nFeatures, 200);
  EXPECT_STREQ(extractor.name(), "OrbExtractor");
}

// ---------- 基本提取行为 ----------

TEST(OrbExtractor, ExtractsFeaturesFromTexturedImage) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());

  const Features features = extractor.extract(makeCheckerboard(), {});
  EXPECT_FALSE(features.empty());
  EXPECT_LE(static_cast<int>(features.size()), makeConfig().nFeatures);
  EXPECT_GT(features.size(), std::size_t{20});
}

TEST(OrbExtractor, KeyPointsAndDescriptorsStayAligned) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());

  const Features features = extractor.extract(makeCheckerboard(), {});
  ASSERT_FALSE(features.empty());
  EXPECT_EQ(features.descriptors.rows, static_cast<int>(features.size()));
  EXPECT_EQ(features.descriptors.cols, OrbExtractor::kDescriptorBytes);
  EXPECT_EQ(features.descriptors.type(), CV_8U);
}

TEST(OrbExtractor, ReturnsEmptyOnBlankImage) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  // 纯色图没有角点：必须返回空结果，而不是抛异常或返回垃圾点。
  EXPECT_TRUE(extractor.extract(makeFlatImage(), {}).empty());
}

TEST(OrbExtractor, ReturnsEmptyOnEmptyInput) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  EXPECT_TRUE(extractor.extract(cv::Mat{}, {}).empty());
}

// ---------- 自适应（降级阈值）提取 ----------

TEST(OrbExtractor, RelaxedThresholdRecoversLowContrastCorners) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  const cv::Mat lowContrast = makeLowContrastCheckerboard();

  // 对比度 32 在主阈值 20 下检不出点，这正是「纹理塌方」的形态。
  EXPECT_TRUE(extractor.extract(lowContrast, {}).empty());
  // 同一张图换 12 的阈值能捞回角点，塌方才有恢复的可能。
  const Features relaxed = extractor.extractRelaxed(lowContrast, {});
  ASSERT_FALSE(relaxed.empty());
  EXPECT_GT(relaxed.size(), std::size_t{20});
  EXPECT_EQ(relaxed.descriptors.rows, static_cast<int>(relaxed.size()));
}

TEST(OrbExtractor, RelaxedThresholdKeepsNormalImagesUnchanged) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  const cv::Mat textured = makeCheckerboard();

  // 高对比度图上两个阈值看过同一批角点，结果应当完全一致——
  // 若不一致，说明降级分支悄悄换了别的提取行为（比如改了层数）。
  const Features normal = extractor.extract(textured, {});
  const Features relaxed = extractor.extractRelaxed(textured, {});
  ASSERT_EQ(normal.size(), relaxed.size());
  EXPECT_EQ(normal.descriptors.rows, relaxed.descriptors.rows);
}

TEST(OrbExtractor, RelaxedThresholdIsReusable) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  const cv::Mat lowContrast = makeLowContrastCheckerboard();

  // 第二次调用走的是已经创建好的降级实例，结果必须与第一次完全相同（确定性）。
  const Features first = extractor.extractRelaxed(lowContrast, {});
  const Features second = extractor.extractRelaxed(lowContrast, {});
  ASSERT_EQ(first.size(), second.size());
  for (std::size_t index = 0; index < first.size(); ++index) {
    EXPECT_EQ(first.keyPoints[index].pixel, second.keyPoints[index].pixel);
  }
}

TEST(OrbExtractor, RejectsRelaxedThresholdHigherThanPrimary) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  OrbExtractorConfig config = makeConfig();
  config.relaxedFastThreshold = config.fastThreshold + 1;
  EXPECT_THROW(OrbExtractor(camera, config), std::invalid_argument);
}

TEST(OrbExtractor, AcceptsColorImageByConvertingToGray) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());

  cv::Mat gray = makeCheckerboard();
  cv::Mat color;
  cv::cvtColor(gray, color, cv::COLOR_GRAY2BGR);

  const Features fromGray = extractor.extract(gray, {});
  const Features fromColor = extractor.extract(color, {});
  EXPECT_EQ(fromGray.size(), fromColor.size());
}

// ---------- 确定性与可重复性 ----------

TEST(OrbExtractor, IsDeterministic) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());
  const cv::Mat image = makeCheckerboard();

  const Features first = extractor.extract(image, {});
  const Features second = extractor.extract(image, {});
  ASSERT_EQ(first.size(), second.size());

  for (std::size_t i = 0; i < first.size(); ++i) {
    EXPECT_DOUBLE_EQ(first.keyPoints[i].pixel.x(), second.keyPoints[i].pixel.x());
    EXPECT_DOUBLE_EQ(first.keyPoints[i].pixel.y(), second.keyPoints[i].pixel.y());
    EXPECT_EQ(first.keyPoints[i].level, second.keyPoints[i].level);
    // 描述子逐字节相同 —— 同一张图同一配置，特征必须是可复现的。
    EXPECT_EQ(cv::norm(first.descriptors.row(static_cast<int>(i)),
                       second.descriptors.row(static_cast<int>(i)), cv::NORM_L1),
              0.0);
  }
}

// ---------- 均匀化 ----------

TEST(OrbExtractor, SelectUniformlyRespectsTargetCount) {
  std::vector<cv::KeyPoint> keyPoints;
  for (int i = 0; i < 500; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(i % 640), static_cast<float>(i % 480),
                                       31.0f, -1.0f, static_cast<float>(i)));
  }

  const std::vector<int> selected = OrbExtractor::selectUniformly(keyPoints, 32, 100, cv::Size(640, 480));
  EXPECT_EQ(selected.size(), std::size_t{100});
}

TEST(OrbExtractor, SelectUniformlyReturnsSortedIndices) {
  std::vector<cv::KeyPoint> keyPoints;
  for (int i = 0; i < 200; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>((i * 37) % 640),
                                       static_cast<float>((i * 53) % 480), 31.0f, -1.0f,
                                       static_cast<float>(i)));
  }

  const std::vector<int> selected = OrbExtractor::selectUniformly(keyPoints, 40, 50, cv::Size(640, 480));
  EXPECT_TRUE(std::is_sorted(selected.begin(), selected.end()));
  // 索引必须唯一，否则复制描述子时会重复搬同一行。
  EXPECT_EQ(std::adjacent_find(selected.begin(), selected.end()), selected.end());
}

TEST(OrbExtractor, SelectUniformlySpreadsAcrossImage) {
  // 构造极不均衡的输入：90% 的点挤在左上角一个网格里，其余散布全图。
  std::vector<cv::KeyPoint> keyPoints;
  for (int i = 0; i < 900; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(i % 30), static_cast<float>(i % 30),
                                       31.0f, -1.0f, 100.0f));
  }
  for (int i = 0; i < 100; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>((i * 61) % 620),
                                       static_cast<float>((i * 47) % 460), 31.0f, -1.0f, 1.0f));
  }

  const std::vector<int> selected = OrbExtractor::selectUniformly(keyPoints, 32, 100, cv::Size(640, 480));
  ASSERT_EQ(selected.size(), std::size_t{100});

  // 统计落在左上角 (0,0)-(32,32) 这个网格里的点。
  // 轮询策略保证任何单个网格**每轮**最多贡献 1 个点；这里的散布点大多每格只有
  // 1 个候选，所以能轮询的轮数就很少，该格最终也就贡献 1~3 个。
  // 关键判据是「远小于 target」：若按响应值直接取前 100，这个格子会独占全部名额。
  int crowdedCellCount = 0;
  for (const int index : selected) {
    const cv::KeyPoint& keyPoint = keyPoints[static_cast<std::size_t>(index)];
    if (keyPoint.pt.x < 32.0f && keyPoint.pt.y < 32.0f) {
      ++crowdedCellCount;
    }
  }
  EXPECT_LT(crowdedCellCount, 10)
      << "密集网格占了 " << crowdedCellCount << "/100，均匀化没有生效";
}

TEST(OrbExtractor, SelectUniformlyNeverLetsOneCellDominateTurns) {
  // 更严格的版本：构造足够多的散布点，让轮询能跑满很多轮，
  // 此时密集网格每轮最多贡献 1 个，总数应恰好等于轮数而不是 target。
  std::vector<cv::KeyPoint> keyPoints;
  // 1000 个点全挤在左下角一个网格。
  for (int i = 0; i < 1000; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(i % 30), static_cast<float>(i % 30),
                                       31.0f, -1.0f, 100.0f));
  }
  // 其余网格各放 5 个点，让轮数可达 5。
  for (int column = 1; column < 20; ++column) {
    for (int row = 1; row < 15; ++row) {
      for (int k = 0; k < 5; ++k) {
        keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(column * 32 + k),
                                           static_cast<float>(row * 32 + k), 31.0f, -1.0f,
                                           static_cast<float>(k)));
      }
    }
  }

  const std::vector<int> selected =
      OrbExtractor::selectUniformly(keyPoints, 32, 100, cv::Size(640, 480));
  ASSERT_EQ(selected.size(), std::size_t{100});

  int crowdedCellCount = 0;
  for (const int index : selected) {
    const cv::KeyPoint& keyPoint = keyPoints[static_cast<std::size_t>(index)];
    if (keyPoint.pt.x < 32.0f && keyPoint.pt.y < 32.0f) {
      ++crowdedCellCount;
    }
  }
  // 5 轮轮询 → 该格最多 5 个，绝不可能靠 1000 个候选点抢占多数名额。
  EXPECT_LE(crowdedCellCount, 5);
  EXPECT_LT(crowdedCellCount, 100 / 10);
}

TEST(OrbExtractor, SelectUniformlyHandlesFewerPointsThanTarget) {
  std::vector<cv::KeyPoint> keyPoints;
  for (int i = 0; i < 10; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(i * 10), 10.0f, 31.0f, -1.0f, 1.0f));
  }
  // 候选点比 target 少时返回全部，不填充假数据。
  const std::vector<int> selected = OrbExtractor::selectUniformly(keyPoints, 32, 500, cv::Size(640, 480));
  EXPECT_EQ(selected.size(), std::size_t{10});
}

TEST(OrbExtractor, SelectUniformlyWithoutGridFallsBackToResponseRanking) {
  std::vector<cv::KeyPoint> keyPoints;
  for (int i = 0; i < 50; ++i) {
    keyPoints.emplace_back(cv::KeyPoint(static_cast<float>(i), static_cast<float>(i), 31.0f, -1.0f,
                                       static_cast<float>(i)));
  }
  const std::vector<int> selected = OrbExtractor::selectUniformly(keyPoints, 0, 10, cv::Size(640, 480));
  ASSERT_EQ(selected.size(), std::size_t{10});
  // 无网格时按响应值取前 10：原索引 40..49 的 response 最高。
  EXPECT_EQ(selected.front(), 40);
  EXPECT_EQ(selected.back(), 49);
}

TEST(OrbExtractor, UniformizationActuallyChangesDistribution) {
  // 端到端对照：过采样 + 均匀化后的特征不应全挤在图像一角。
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  OrbExtractorConfig config = makeConfig();
  config.nFeatures = 120;
  const OrbExtractor extractor(camera, config);

  // 左半张是密集棋盘、右半张接近空白，模拟真实场景里的纹理偏置。
  cv::Mat image = makeFlatImage(640, 480);
  makeCheckerboard(480, 40).copyTo(image(cv::Rect(0, 0, 480, 480)));

  const Features features = extractor.extract(image, {});
  ASSERT_GT(features.size(), std::size_t{20});

  int leftCount = 0;
  int rightCount = 0;
  for (const KeyPoint& keyPoint : features.keyPoints) {
    if (keyPoint.pixel.x() < 320.0) {
      ++leftCount;
    } else {
      ++rightCount;
    }
  }
  // 右侧虽然纹理稀少，均匀化后仍应有少量点存在（不是 0）。
  EXPECT_GT(rightCount, 0);
  EXPECT_GT(leftCount, rightCount);
}

// ---------- 射线方向（bearing） ----------

TEST(OrbExtractor, EachKeyPointCarriesUnitDepthBearing) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());

  const Features features = extractor.extract(makeCheckerboard(), {});
  ASSERT_FALSE(features.empty());

  for (const KeyPoint& keyPoint : features.keyPoints) {
    EXPECT_NEAR(keyPoint.bearing.z(), 1.0, 1e-12);
    // 射线投回去必须落回原像素，证明 bearing 与该像素确实对应。
    const auto reprojected = camera.project(keyPoint.bearing);
    ASSERT_TRUE(reprojected.has_value());
    EXPECT_LT((reprojected.value() - keyPoint.pixel).norm(), 1e-6);
  }
}

TEST(OrbExtractor, DropsKeyPointsOutsideDistortionValidDomain) {
  // TUM 内参下图像四角超出畸变有效域。这些位置即使检出角点也不能用，
  // 必须被提取器丢弃 —— 否则后续跟踪会拿到无效射线。
  const camera::PinholeRgbdCamera camera(makeTumIntrinsics());
  OrbExtractorConfig config = makeConfig();
  config.nFeatures = 400;
  config.gridCellSize = 16;  // 细网格，更容易在角落保留点
  const OrbExtractor extractor(camera, config);

  const cv::Mat image = makeCheckerboard(480, 20);
  const Features features = extractor.extract(image, {});
  ASSERT_FALSE(features.empty());

  // 每个保留下来的点都必须能独立反投影成功，且落在图像内。
  for (const KeyPoint& keyPoint : features.keyPoints) {
    EXPECT_TRUE(camera.isInsideImage(keyPoint.pixel))
        << "pixel = " << keyPoint.pixel.transpose();
    const auto ray = camera.unproject(keyPoint.pixel);
    ASSERT_TRUE(ray.has_value()) << "pixel = " << keyPoint.pixel.transpose()
                                 << " 保留了点却无法反投影";
    EXPECT_LT((ray.value() - keyPoint.bearing).norm(), 1e-9);
  }
}

// ---------- 尺度与层号 ----------

TEST(OrbExtractor, ScaleFollowsConfiguredFactor) {
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  const OrbExtractor extractor(camera, makeConfig());

  const Features features = extractor.extract(makeCheckerboard(), {});
  ASSERT_FALSE(features.empty());

  for (const KeyPoint& keyPoint : features.keyPoints) {
    EXPECT_GE(keyPoint.level, 0);
    EXPECT_LT(keyPoint.level, makeConfig().nLevels);
    EXPECT_NEAR(keyPoint.scale, std::pow(makeConfig().scaleFactor, keyPoint.level), 1e-9);
  }
}
TEST(OrbExtractor, SubpixelRefinementNeverMovesAKeyByMoreThanOnePixel) {
  // 二值棋盘的角点落在平坦区上，cornerSubPix 的法方程接近奇异，实测会给出 2.4–3.8 px 的
  // 荒谬位移；保护必须把它们全部挡掉（宁可保留 ORB 的整数坐标，也不能把点搬走）。
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  OrbExtractorConfig refined = makeConfig();
  refined.subpixelRefineWindow = 5;
  const OrbExtractor plainExtractor(camera, makeConfig());
  const OrbExtractor refinedExtractor(camera, refined);
  const Features plain = plainExtractor.extract(makeCheckerboard(), {});
  const Features shifted = refinedExtractor.extract(makeCheckerboard(), {});
  ASSERT_FALSE(plain.empty());
  ASSERT_EQ(plain.size(), shifted.size());
  for (std::size_t index = 0; index < plain.size(); ++index) {
    const Eigen::Vector2d delta = shifted.keyPoints[index].pixel - plain.keyPoints[index].pixel;
    EXPECT_LE(delta.norm(), 1.0 + 1e-9);
  }
}

TEST(OrbExtractor, SubpixelRefinementIsOffByDefault) {
  // 默认窗口 0 必须与旧实现逐位相同（R-034：新行为只能在显式打开时出现）。
  const camera::PinholeRgbdCamera camera(makeIdealIntrinsics());
  ASSERT_EQ(makeConfig().subpixelRefineWindow, 0);
  const OrbExtractor implicitExtractor(camera, makeConfig());
  OrbExtractorConfig explicitZero = makeConfig();
  explicitZero.subpixelRefineWindow = 0;
  const OrbExtractor explicitExtractor(camera, explicitZero);
  const Features implicit = implicitExtractor.extract(makeCheckerboard(), {});
  const Features explicitFeatures = explicitExtractor.extract(makeCheckerboard(), {});
  ASSERT_EQ(implicit.size(), explicitFeatures.size());
  for (std::size_t index = 0; index < implicit.size(); ++index) {
    EXPECT_DOUBLE_EQ(implicit.keyPoints[index].pixel.x(), explicitFeatures.keyPoints[index].pixel.x());
    EXPECT_DOUBLE_EQ(implicit.keyPoints[index].pixel.y(), explicitFeatures.keyPoints[index].pixel.y());
  }
}

}  // namespace sfc_slam::features
