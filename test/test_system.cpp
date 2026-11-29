/**
 * @file test_system.cpp
 * @brief P0 冒烟测试：系统能被构造、版本可查、能正常关闭。
 */

#include <gtest/gtest.h>

#include <stdexcept>

#include "system/system.h"

namespace {

using sfc_slam::system::System;

TEST(SystemSmoke, ConstructsWithValidPath) {
  EXPECT_NO_THROW({ System slam{"config/tum_rgbd.yaml"}; });
}

TEST(SystemSmoke, RejectsEmptyPath) {
  EXPECT_THROW({ System slam{""}; }, std::invalid_argument);
}

TEST(SystemSmoke, ReportsVersion) {
  System slam{"config/tum_rgbd.yaml"};
  EXPECT_EQ(slam.version(), "0.1.0");
}

TEST(SystemSmoke, TrackNextReturnsFalseWithoutDataSource) {
  System slam{"config/tum_rgbd.yaml"};
  EXPECT_FALSE(slam.trackNext());
}

TEST(SystemSmoke, ShutdownIsIdempotent) {
  System slam{"config/tum_rgbd.yaml"};
  EXPECT_NO_THROW({
    slam.shutdown();
    slam.shutdown();
  });
}

}  // namespace
