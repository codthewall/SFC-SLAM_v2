cmake_minimum_required(VERSION 3.25)

project(SFC_SLAM_V2
  VERSION 0.1.0
  DESCRIPTION "SFC-SLAM_v2: 从零实现的模块化 RGB-D 视觉 SLAM 库"
  LANGUAGES CXX
)

# ---------------------------------------------------------------------------
# 全局编译选项
# ---------------------------------------------------------------------------
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
  add_compile_options(/W4 /EHsc /permissive- /utf-8 /Zc:__cplusplus)
  # 屏蔽第三方头文件的警告噪音
  add_compile_options(/external:W0)
else()
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 默认构建类型
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "构建类型" FORCE)
endif()

# ---------------------------------------------------------------------------
# 第三方依赖（全部来自 vcpkg manifest）
# ---------------------------------------------------------------------------
find_package(Eigen3 CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
find_package(g2o CONFIG QUIET)

if(NOT g2o_FOUND)
  message(WARNING "g2o 未找到：优化后端模块暂不编译，P5 之前不影响其他模块。")
endif()

# ---------------------------------------------------------------------------
# 源码模块
# ---------------------------------------------------------------------------

# utils：几何与数学工具，被所有模块依赖（当前仅头文件，故为 INTERFACE 库）
add_library(sfc_utils INTERFACE)
target_include_directories(sfc_utils INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(sfc_utils INTERFACE Eigen3::Eigen)

# 系统编排模块（P0 阶段只有占位实现）
add_library(sfc_system
  src/system/system.h
  src/system/system.cpp
)

target_link_libraries(sfc_system
  PUBLIC
    sfc_utils
    spdlog::spdlog
)

# ---------------------------------------------------------------------------
# 可执行文件
# ---------------------------------------------------------------------------
add_executable(sfc_slam_run src/main.cpp)
target_link_libraries(sfc_slam_run PRIVATE sfc_system)

# ---------------------------------------------------------------------------
# 测试（GoogleTest，P0 阶段先放一个 smoke 测试）
# ---------------------------------------------------------------------------
enable_testing()
find_package(GTest CONFIG REQUIRED)

add_executable(test_system test/test_system.cpp)
target_link_libraries(test_system PRIVATE sfc_system GTest::gtest GTest::gtest_main)
add_test(NAME test_system COMMAND test_system)
