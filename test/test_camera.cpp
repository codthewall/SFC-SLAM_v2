#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "camera/pinhole_rgbd_camera.h"

namespace sfc_slam::camera {
namespace {

/// TUM freiburg1 标定参数（含明显畸变，用来验证去畸变确实在起作用）。
CameraIntrinsics makeTumIntrinsics() {
  CameraIntrinsics k;
  k.fx = 517.3;
  k.fy = 516.5;
  k.cx = 318.6;
  k.cy = 255.3;
  k.k1 = 0.2624;
  k.k2 = -0.9531;
  k.p1 = 0.0054;
  k.p2 = 0.0026;
  k.k3 = 0.0;
  k.width = 640;
  k.height = 480;
  return k;
}

/// 无畸变的理想针孔，用于把「投影本身」与「畸变模型」分开验证。
CameraIntrinsics makeIdealIntrinsics() {
  CameraIntrinsics k;
  k.fx = 500.0;
  k.fy = 500.0;
  k.cx = 320.0;
  k.cy = 240.0;
  k.width = 640;
  k.height = 480;
  return k;
}

/// 在图像中部采样一批像素（远离边缘，避免越界干扰）。
std::vector<Pixel> samplePixels() {
  std::vector<Pixel> pixels;
  for (double x = 80.0; x <= 560.0; x += 60.0) {
    for (double y = 60.0; y <= 420.0; y += 60.0) {
      pixels.emplace_back(x, y);
    }
  }
  return pixels;
}

}  // namespace

// ---------- 构造与参数校验 ----------

TEST(PinholeRgbdCamera, RejectsNonPositiveFocalLength) {
  CameraIntrinsics k = makeTumIntrinsics();
  k.fx = 0.0;
  EXPECT_THROW(PinholeRgbdCamera{k}, std::invalid_argument);

  CameraIntrinsics negative = makeTumIntrinsics();
  negative.fy = -1.0;
  EXPECT_THROW(PinholeRgbdCamera{negative}, std::invalid_argument);
}

TEST(PinholeRgbdCamera, RejectsNonPositiveImageSize) {
  CameraIntrinsics k = makeTumIntrinsics();
  k.width = 0;
  EXPECT_THROW(PinholeRgbdCamera{k}, std::invalid_argument);

  CameraIntrinsics negative = makeTumIntrinsics();
  negative.height = -480;
  EXPECT_THROW(PinholeRgbdCamera{negative}, std::invalid_argument);
}

TEST(PinholeRgbdCamera, KeepsIntrinsicsAsGiven) {
  const CameraIntrinsics k = makeTumIntrinsics();
  const PinholeRgbdCamera camera(k);
  EXPECT_DOUBLE_EQ(camera.intrinsics().fx, k.fx);
  EXPECT_DOUBLE_EQ(camera.intrinsics().cy, k.cy);
  EXPECT_EQ(camera.intrinsics().width, k.width);
}

// ---------- 投影 ----------

TEST(PinholeRgbdCamera, PrincipalPointProjectsToCenter) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  const auto pixel = camera.project(Point3(0.0, 0.0, 1.0));
  ASSERT_TRUE(pixel.has_value());
  EXPECT_NEAR(pixel->x(), 320.0, 1e-12);
  EXPECT_NEAR(pixel->y(), 240.0, 1e-12);
}

TEST(PinholeRgbdCamera, PointBehindCameraIsRejected) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  EXPECT_FALSE(camera.project(Point3(0.0, 0.0, -1.0)).has_value());
  EXPECT_FALSE(camera.project(Point3(1.0, 1.0, 0.0)).has_value());
}

TEST(PinholeRgbdCamera, ProjectedPixelMatchesHandComputation) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  const auto pixel = camera.project(Point3(0.5, -0.25, 2.0));
  ASSERT_TRUE(pixel.has_value());
  // fx * X/Z + cx = 500 * 0.25 + 320 = 445；fy * Y/Z + cy = 500 * (-0.125) + 240 = 177.5
  EXPECT_NEAR(pixel->x(), 445.0, 1e-12);
  EXPECT_NEAR(pixel->y(), 177.5, 1e-12);
}

TEST(PinholeRgbdCamera, ProjectionScalesLinearlyWithDepth) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  const auto near = camera.project(Point3(0.3, 0.2, 1.0));
  const auto far = camera.project(Point3(0.6, 0.4, 2.0));
  ASSERT_TRUE(near.has_value());
  ASSERT_TRUE(far.has_value());
  EXPECT_NEAR(near->x(), far->x(), 1e-9);
  EXPECT_NEAR(near->y(), far->y(), 1e-9);
}

// ---------- 反投影 ----------

TEST(PinholeRgbdCamera, UnprojectReturnsUnitDepthRay) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  const auto ray = camera.unproject(Pixel(320.0, 240.0));
  ASSERT_TRUE(ray.has_value());
  EXPECT_NEAR(ray->z(), 1.0, 1e-12);
  EXPECT_NEAR(ray->x(), 0.0, 1e-12);
  EXPECT_NEAR(ray->y(), 0.0, 1e-12);
}

TEST(PinholeRgbdCamera, UnprojectRejectsPixelOutsideImage) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  EXPECT_FALSE(camera.unproject(Pixel(-1.0, 100.0)).has_value());
  EXPECT_FALSE(camera.unproject(Pixel(100.0, -1.0)).has_value());
  EXPECT_FALSE(camera.unproject(Pixel(640.0, 100.0)).has_value());
  EXPECT_FALSE(camera.unproject(Pixel(100.0, 480.0)).has_value());
}

TEST(PinholeRgbdCamera, UnprojectAcceptsBorderPixel) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  // 右下角最后一个像素是 (639, 479)。
  EXPECT_TRUE(camera.unproject(Pixel(639.0, 479.0)).has_value());
  EXPECT_TRUE(camera.unproject(Pixel(0.0, 0.0)).has_value());
}

// ---------- 无畸变情形：投影 / 反投影严格互逆 ----------

TEST(PinholeRgbdCamera, ProjectUnprojectRoundTripWithoutDistortion) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  for (const Pixel& pixel : samplePixels()) {
    const auto ray = camera.unproject(pixel);
    ASSERT_TRUE(ray.has_value()) << "pixel = " << pixel.transpose();

    // 沿射线取一个正深度 3D 点，投回去必须落回原像素。
    const Point3 point = ray.value() * 2.5;
    const auto reprojected = camera.project(point);
    ASSERT_TRUE(reprojected.has_value()) << "pixel = " << pixel.transpose();
    EXPECT_LT((reprojected.value() - pixel).norm(), 1e-6)
        << "pixel = " << pixel.transpose() << " reprojected = " << reprojected->transpose();
  }
}

// ---------- 有畸变情形 ----------

TEST(PinholeRgbdCamera, PrincipalPointIsFixedUnderDistortion) {
  const PinholeRgbdCamera camera(makeTumIntrinsics());
  // 主点本身在畸变模型下不动：r = 0 时所有畸变项都为 0。
  const auto center = camera.project(Point3(0.0, 0.0, 1.0));
  ASSERT_TRUE(center.has_value());
  EXPECT_NEAR(center->x(), 318.6, 1e-9);
  EXPECT_NEAR(center->y(), 255.3, 1e-9);
}

TEST(PinholeRgbdCamera, DistortionIsNotIdentity) {
  const PinholeRgbdCamera distortedCamera(makeTumIntrinsics());
  const PinholeRgbdCamera idealCamera(makeIdealIntrinsics());

  // 同一归一化点，带畸变与不带畸变的投影结果必须显著不同，否则说明畸变没生效。
  const Point3 target(0.4, 0.3, 1.0);
  const auto distorted = distortedCamera.project(target);
  const auto ideal = idealCamera.project(target);
  ASSERT_TRUE(distorted.has_value());
  ASSERT_TRUE(ideal.has_value());

  // 去掉主点差异后比较归一化半径。
  const Pixel distortedOffset = distorted.value() - Pixel(318.6, 255.3);
  const Pixel idealOffset = ideal.value() - Pixel(320.0, 240.0);
  const double distortedRadius =
      std::hypot(distortedOffset.x() / 517.3, distortedOffset.y() / 516.5);
  const double idealRadius = std::hypot(idealOffset.x() / 500.0, idealOffset.y() / 500.0);
  EXPECT_GT(std::abs(distortedRadius - idealRadius), 1e-3);
}

TEST(PinholeRgbdCamera, ProjectUnprojectRoundTripWithDistortion) {
  // 关键验收：有效域内，去畸变必须把像素还原到 1e-6 以内。
  const PinholeRgbdCamera camera(makeTumIntrinsics());
  double worstError = 0.0;
  int checked = 0;

  for (const Pixel& pixel : samplePixels()) {
    const auto ray = camera.unproject(pixel);
    ASSERT_TRUE(ray.has_value()) << "pixel = " << pixel.transpose();

    const Point3 point = ray.value() * 4.0;
    const auto reprojected = camera.project(point);
    ASSERT_TRUE(reprojected.has_value()) << "pixel = " << pixel.transpose();

    const double error = (reprojected.value() - pixel).norm();
    worstError = std::max(worstError, error);
    ++checked;
    EXPECT_LT(error, 1e-6) << "pixel = " << pixel.transpose() << " error = " << error;
  }
  EXPECT_GT(checked, 40);  // 采样点数量本身也是测试的一部分
  // 记录实测最坏误差，便于回归时观察精度走势。
  EXPECT_LT(worstError, 1e-6);
}

TEST(PinholeRgbdCamera, CornersFallOutsideDistortionValidDomain) {
  // TUM freiburg1 的 k2 = -0.9531 让径向映射 r_d = r(1 + k1 r² + k2 r⁴)
  // 在 r ≈ 0.74 处折返，r_d 的最大值只有约 0.635（对应像素半径 ~328px）。
  // 图像四角的 r_d ≈ 0.79 已超出该上界，模型下无唯一解 —— 必须返回 nullopt。
  const PinholeRgbdCamera camera(makeTumIntrinsics());
  const std::vector<Pixel> corners{{0.0, 0.0}, {639.0, 0.0}, {0.0, 479.0}, {639.0, 479.0}};

  for (const Pixel& corner : corners) {
    EXPECT_FALSE(camera.unproject(corner).has_value())
        << "corner = " << corner.transpose() << " 本应落在畸变模型有效域之外";
  }
}

TEST(PinholeRgbdCamera, ValidDomainBoundaryMatchesClosedFormFoldBack) {
  // 把「有效域上界」这件事固定成可回归的数字。
  // 径向映射 r_d = r(1 + k1 r² + k2 r⁴)，k1 = 0.2624、k2 = -0.9531。
  // 令 d(r_d)/dr = 0：1 + 3k1 r² + 5k2 r⁴ = 0 → r ≈ 0.7403
  // 代回得 r_d 上界 ≈ 0.6348（归一化坐标），换算成像素约 0.6348 * 517 ≈ 328px。
  // 超过这个半径的像素在模型下没有唯一解，必须由 unproject 拒绝。
  const PinholeRgbdCamera camera(makeTumIntrinsics());

  // 恰好落在上界以内的像素（半径 320px，归一化 ~0.62）：可解。
  const Pixel inside(318.6 + 320.0, 255.3);
  EXPECT_TRUE(camera.unproject(inside).has_value());

  // 略超上界的像素：不可解。用归一化坐标直接构造，避免被图像边界挡住。
  const double foldBackNormalized = 0.6348;
  const Pixel justOutside(318.6 + foldBackNormalized * 517.3 + 1.0, 255.3);
  EXPECT_FALSE(camera.unproject(justOutside).has_value());
}

TEST(PinholeRgbdCamera, PixelsInsideValidDomainAreUndistortable) {
  // 有效域内且落在图像内的像素必须稳定可解。
  // 半径上限取 220px：既在图像内（主点距上边缘 255px、下边缘 225px），
  // 也在畸变有效域内（220/516.5 ≈ 0.43 < 0.635）。
  const PinholeRgbdCamera camera(makeTumIntrinsics());
  const Pixel center(318.6, 255.3);
  int checked = 0;

  for (int radiusPixels : {20, 60, 120, 160, 200, 220}) {
    for (int degrees = 0; degrees < 360; degrees += 30) {
      const double radians = static_cast<double>(degrees) * 3.14159265358979323846 / 180.0;
      const Pixel pixel(center.x() + static_cast<double>(radiusPixels) * std::cos(radians),
                        center.y() + static_cast<double>(radiusPixels) * std::sin(radians));

      const auto ray = camera.unproject(pixel);
      ASSERT_TRUE(ray.has_value())
          << "pixel = " << pixel.transpose() << " radius = " << radiusPixels;
      ASSERT_TRUE(std::isfinite(ray->x()) && std::isfinite(ray->y()))
          << "pixel = " << pixel.transpose();

      const auto reprojected = camera.project(ray.value());
      ASSERT_TRUE(reprojected.has_value());
      EXPECT_LT((reprojected.value() - pixel).norm(), 1e-6)
          << "pixel = " << pixel.transpose() << " radius = " << radiusPixels;
      ++checked;
    }
  }
  EXPECT_EQ(checked, 72);
}

TEST(PinholeRgbdCamera, IdealCameraHasNoValidDomainBoundary) {
  // 对照组：无畸变镜头不存在折返问题，四角必须能正常反投影 —— 证明上一个测试
  // 的 nullopt 来自畸变模型本身，而不是 isInsideImage 或别处的边界检查。
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  EXPECT_TRUE(camera.unproject(Pixel(0.0, 0.0)).has_value());
  EXPECT_TRUE(camera.unproject(Pixel(639.0, 479.0)).has_value());
}

// ---------- 深度换算 ----------

TEST(Camera, RawDepthToMetersUsesScaleFactor) {
  const auto depth = Camera::rawDepthToMeters(5000, 5000.0);
  ASSERT_TRUE(depth.has_value());
  EXPECT_DOUBLE_EQ(depth.value(), 1.0);
}

TEST(Camera, RawDepthZeroMeansNoMeasurement) {
  EXPECT_FALSE(Camera::rawDepthToMeters(0, 5000.0).has_value());
  EXPECT_FALSE(Camera::rawDepthToMeters(-1, 5000.0).has_value());
}

TEST(Camera, RawDepthRejectsNonPositiveScale) {
  EXPECT_FALSE(Camera::rawDepthToMeters(1000, 0.0).has_value());
  EXPECT_FALSE(Camera::rawDepthToMeters(1000, -5000.0).has_value());
}

// ---------- 越界判定 ----------

TEST(PinholeRgbdCamera, IsInsideImageRespectsExclusiveUpperBound) {
  const PinholeRgbdCamera camera(makeIdealIntrinsics());
  EXPECT_TRUE(camera.isInsideImage(Pixel(0.0, 0.0)));
  EXPECT_TRUE(camera.isInsideImage(Pixel(639.999, 479.999)));
  EXPECT_FALSE(camera.isInsideImage(Pixel(640.0, 100.0)));
  EXPECT_FALSE(camera.isInsideImage(Pixel(100.0, 480.0)));
  EXPECT_FALSE(camera.isInsideImage(Pixel(-0.001, 100.0)));
}

}  // namespace sfc_slam::camera
