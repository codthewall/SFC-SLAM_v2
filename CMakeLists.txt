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

# 所有目标共用同一份头文件根目录与 C++ 标准
add_library(sfc_common INTERFACE)
target_include_directories(sfc_common INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(sfc_common INTERFACE cxx_std_20)

# ---------------------------------------------------------------------------
# 第三方依赖（全部来自 vcpkg manifest）
# ---------------------------------------------------------------------------
find_package(Eigen3 CONFIG REQUIRED)
find_package(OpenCV CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(spdlog CONFIG REQUIRED)
# fmt 单独查找：settings 模块要拼错误文本，不必为了一个 format 就拉进整个 spdlog 头
find_package(fmt CONFIG REQUIRED)
find_package(g2o CONFIG REQUIRED)

# ---------------------------------------------------------------------------
# 源码模块
# ---------------------------------------------------------------------------

# utils：几何与数学工具，被所有模块依赖
add_library(sfc_utils
  src/utils/so3.cpp
  src/utils/se3.cpp
)
target_link_libraries(sfc_utils PUBLIC sfc_common Eigen3::Eigen)

# camera：相机模型（抽象接口 + 针孔 RGB-D 实现）
add_library(sfc_camera
  src/camera/camera.cpp
  src/camera/pinhole_rgbd_camera.cpp
)
target_link_libraries(sfc_camera PUBLIC sfc_common sfc_utils Eigen3::Eigen)

# features：特征提取与匹配（抽象接口 + OpenCV ORB 实现）
# opencv_calib3d 供匹配器的 RANSAC 基础矩阵校验使用
add_library(sfc_features
  src/features/orb_extractor.cpp
  src/features/feature_matcher.cpp
  src/features/line_extractor.cpp
  src/features/world_line.cpp
  src/features/depth_sampling.cpp
)
target_link_libraries(sfc_features PUBLIC
  sfc_common
  sfc_camera
  opencv_core
  opencv_features2d
  opencv_imgproc
  opencv_calib3d
  spdlog::spdlog
)

# io：配置读取、数据源（P3.1 settings，P3.2 frame + frame_source）
# 依赖 camera / features 是因为 Settings 直接持有它们的 Config 值对象——配置层
# 必须认识下游模块的参数结构，否则调用方还得自己搬一遍字段。
# P8.2 追加轨迹读写与评测：格式契约（TUM 八列）与 ATE/RPE 指标都在这一层，
# 评测需要 utils 的 SE(3) 运算，故显式链 sfc_utils。
add_library(sfc_io
  src/io/settings.cpp
  src/io/frame.cpp
  src/io/frame_source.cpp
  src/io/tum_dataset.cpp
  src/io/trajectory_writer.cpp
  src/io/pose_oracle.cpp
    src/io/trajectory_smoother.cpp
  src/io/trajectory_evaluation.cpp
)
target_link_libraries(sfc_io PUBLIC
  sfc_common
  sfc_utils
  sfc_camera
  sfc_features
  yaml-cpp::yaml-cpp
  fmt::fmt
  Eigen3::Eigen
  spdlog::spdlog
  opencv_core
  opencv_imgproc
  opencv_imgcodecs
)

# map：关键帧 / 地图点 / 共视图。Map 是观测关系与共视图的唯一写入口，
# 依赖 features（KeyFrame 持有 Features）与 utils（位姿类型）。
add_library(sfc_map
  src/map/map_point.cpp
  src/map/key_frame.cpp
  src/map/covisibility_graph.cpp
  src/map/map.cpp
)
target_link_libraries(sfc_map PUBLIC
  sfc_common
  sfc_features
  sfc_camera
  sfc_utils
  Eigen3::Eigen
  opencv_core
)

# optimization：LM 优化后端。抽象接口 + g2o 实现，
# 依赖 camera（去畸变与内参）与 utils（SE3 位姿类型）。
add_library(sfc_optimization
  src/optimization/optimizer.cpp
  src/optimization/reprojection_edge.cpp
  src/optimization/depth_edge.cpp
  src/optimization/depth_xyz_edge.cpp
  src/optimization/g2o_optimizer.cpp
  src/optimization/pose_graph.cpp
)
target_link_libraries(sfc_optimization PUBLIC
  sfc_common
  sfc_camera
  sfc_utils
  Eigen3::Eigen
  g2o::core
  g2o::stuff
  g2o::types_slam3d
  g2o::types_sba
  g2o::solver_eigen
)

# tracking：跟踪与初始化。初始化需要 map（写关键帧/地图点）与 camera（去畸变），
# 跟踪需要 optimization（motion-only BA 精化）与 opencv_calib3d（solvePnPRansac）。
add_library(sfc_tracking
  src/tracking/depth_gate.cpp
  src/tracking/initializer.cpp
  src/tracking/keyframe_decision.cpp
  src/tracking/local_map.cpp
  src/tracking/line_pose_refinement.cpp
  src/tracking/line_matching.cpp
  src/tracking/matching.cpp
  src/tracking/motion_model.cpp
  src/tracking/pnp_solver.cpp
  src/tracking/projection_match.cpp
  src/tracking/relocalizer.cpp
  src/tracking/tracker.cpp
  src/tracking/tracking_session.cpp
)
target_link_libraries(sfc_tracking PUBLIC
  sfc_common
  sfc_map
  sfc_camera
  sfc_features
  sfc_utils
  sfc_io
  sfc_optimization
  Eigen3::Eigen
  opencv_core
  opencv_calib3d
  # spdlog 必须显式链：vcpkg 的 spdlog 目标会带上 SPDLOG_COMPILED_LIB 定义，
  # 不链的翻译单元会退回 header-only 模式，把这些函数编译成非内联的强符号；
  # 一旦同一个可执行文件里既有 header-only 又有编译版，链接期必然 LNK2005。
  spdlog::spdlog
)

# mapping：局部建图（三角化 + 局部 BA + 剔除）。依赖 map（读写关键帧/地图点与共视图）、
# camera（反投影与投影）、utils（SE3 位姿）。三角化本身是闭式解，只有 local_ba
# 需要 optimization（localBundleAdjustment），所以 P7.2 起这个目标链上 sfc_optimization。
# P7.3 的 local_culling 只用 map 的读写接口与共视图，不引入新依赖。
add_library(sfc_mapping
  src/mapping/global_ba.cpp
  src/mapping/async_local_ba.cpp
    src/mapping/local_ba.cpp
  src/mapping/local_ba_window.cpp
  src/mapping/plane_cache.cpp
  src/mapping/depth_scale.cpp
  src/mapping/local_culling.cpp
  src/mapping/local_fuse.cpp
  src/mapping/depth_fold.cpp
  src/mapping/local_match.cpp
  src/mapping/local_mapper.cpp
  src/mapping/loop_closure.cpp
  src/mapping/loop_detector.cpp
  src/mapping/plane_extractor.cpp
  src/mapping/gravity_prior.cpp
  src/mapping/triangulation.cpp
  src/mapping/intrinsics_refinement.cpp
)
target_link_libraries(sfc_mapping PUBLIC
  sfc_common
  sfc_map
  sfc_camera
  sfc_features
  sfc_utils
  sfc_optimization
  Eigen3::Eigen
  opencv_core
  # 闭环校验在 mapping 内部直接调 cv::solvePnPRansac（原因见 loop_detector.h）
  opencv_calib3d
  spdlog::spdlog
)

# system：系统编排入口。P8.1 起真正串起整条链路，因此它依赖全部下游模块：
# io（配置与数据源）、camera（相机模型）、features（提取器抽象）、map（地图）、
# tracking（初始化/跟踪/会话/关键帧判定）、mapping（三角化/局部 BA/剔除）、
# optimization（后端）。依赖方向仍然单向：下游模块都不知道 system 的存在。
add_library(sfc_system
  src/system/module_configs.cpp
  src/system/system.cpp
  src/system/system_frame.cpp
  src/system/system_observation.cpp
  src/system/stage_timings.cpp
  src/system/frontend_residuals.cpp
  src/system/frontend_residuals_log.cpp
  src/system/map_connectivity.cpp
  src/system/system_mapping.cpp
  src/system/trajectory_correction.cpp
)
# 三份 system*.cpp 按调用频率切分：对外接口（一次运行一次）、逐帧流水线（每帧
# 一次）、关键帧级建图（几十帧一次）。三者共享 system_impl.h 里的同一份 Impl。
# 轨迹写出已在 P8.2 合到 sfc_io（trajectory_writer），这里只剩类型别名头
# trajectory_sink.h，它不产生目标文件，所以源码列表里不再有 trajectory_sink.cpp。
target_link_libraries(sfc_system PUBLIC
  sfc_common
  sfc_utils
  sfc_io
  sfc_camera
  sfc_features
  sfc_map
  sfc_tracking
  sfc_mapping
  sfc_optimization
  Eigen3::Eigen
  opencv_core
  spdlog::spdlog
)

# ---------------------------------------------------------------------------
# 可执行文件
# ---------------------------------------------------------------------------
add_executable(sfc_slam_run src/main.cpp)
target_link_libraries(sfc_slam_run PRIVATE sfc_system)

# 轨迹评测工具：不依赖 Python/evo，读同一份 TUM 八列文件、用同一份指标实现，
# 所以它的数字与 tools/evaluate.py（走 evo）可以直接对照。
add_executable(sfc_evaluate tools/evaluate_trajectory.cpp)
target_link_libraries(sfc_evaluate PRIVATE sfc_io)

# 稠密建图离线工具：用已算好的轨迹把 RGB-D 反投影成彩色点云（Ply + 预览 CSV）。
add_executable(sfc_dense_map tools/dense_map.cpp)
target_link_libraries(sfc_dense_map PRIVATE sfc_io sfc_camera sfc_utils opencv_core)

add_executable(sfc_tsdf_map tools/tsdf_map.cpp)
target_link_libraries(sfc_tsdf_map PRIVATE sfc_io sfc_camera sfc_utils opencv_core spdlog::spdlog)

add_executable(sfc_probe_depth_scale tools/probe_depth_scale.cpp)
target_link_libraries(sfc_probe_depth_scale PRIVATE sfc_io sfc_camera sfc_mapping sfc_utils opencv_core spdlog::spdlog)

add_executable(sfc_probe_depth_icp tools/probe_depth_icp.cpp)
target_link_libraries(sfc_probe_depth_icp PRIVATE sfc_io sfc_camera sfc_mapping sfc_utils opencv_core spdlog::spdlog)
add_executable(sfc_probe_lines tools/probe_lines.cpp)
target_link_libraries(sfc_probe_lines PRIVATE sfc_io sfc_camera sfc_features sfc_utils opencv_core opencv_imgproc opencv_imgcodecs spdlog::spdlog)


# ---------------------------------------------------------------------------
# 测试
# ---------------------------------------------------------------------------
enable_testing()
find_package(GTest CONFIG REQUIRED)

# 每个模块一个测试可执行文件，命名 test_<module>；模块较大时允许按子主题拆多个源文件
function(sfc_add_test target)
  add_executable(test_${target} ${ARGN})
  target_link_libraries(test_${target}
    PRIVATE
      sfc_${target}
      GTest::gtest
      GTest::gtest_main
  )
  add_test(NAME test_${target} COMMAND test_${target})
endfunction()

# utils 按子主题拆成 so3/se3 两个测试文件，归入同一个 test_utils 目标
sfc_add_test(utils test/test_so3.cpp test/test_se3.cpp)
sfc_add_test(camera test/test_camera.cpp)
# features 拆两个源文件：匹配判据（...）与极线几何校验（..._geometry）失败含义不同。
sfc_add_test(features
  test/test_features.cpp
  test/test_feature_matcher.cpp
  test/test_feature_matcher_geometry.cpp
  test/test_line_extractor.cpp
  test/test_world_line.cpp
  test/test_features_depth_sampling.cpp
)
# io 的测试按「配置 / 数据源 / 轨迹」三块分文件。P8.2 追加轨迹读写与评测：
# 轨迹写读要闭环（写出去能被读回来且含义不变），评测要数值对拍（ATE/RPE 已知真值）。
sfc_add_test(io
  test/test_settings.cpp
  test/test_settings_validation.cpp
  test/test_frame_source.cpp
  test/test_tum_rgbd_source.cpp
  test/test_tum_dataset.cpp
  test/test_trajectory_writer.cpp
    test/test_trajectory_smoother.cpp
  test/test_trajectory_evaluation.cpp
  test/test_trajectory_evaluation_similarity.cpp
  test/test_pose_oracle.cpp
)
sfc_add_test(map test/test_covisibility_graph.cpp test/test_map.cpp)
# optimization 拆两个源文件：雅可比对拍（reprojection_edge）与求解器行为（optimizer）。
sfc_add_test(optimization
  test/test_reprojection_edge.cpp
  test/test_optimizer.cpp
  test/test_optimizer_ba.cpp
  test/test_optimizer_prior.cpp
  test/test_optimization_depth.cpp
  test/test_optimization_pose_graph.cpp
)
# system：P8.1 的集成测试。按「主线 / 轨迹 / 接线 / 配置」拆四个源文件：
# 主干看建图跑不跑通，轨迹看关掉时写了什么，接线看待替换性，配置看构造期报错。
sfc_add_test(system
  test/test_system.cpp
  test/test_system_trajectory.cpp
  test/test_system_wiring.cpp
  test/test_system_config.cpp
  test/test_system_module_configs.cpp
  test/test_system_stage_timings.cpp
  test/test_system_observation_equivalence.cpp
  test/test_system_frontend_residuals.cpp
  test/test_system_map_connectivity.cpp
  test/test_system_trajectory_correction.cpp
  test/test_system_observation.cpp
)

# mapping：三角化几何（test_triangulation*）与局部建图编排（test_local_mapper*）职责不同。
# P7.2 起 LocalBA 的测试也归到这个目标。P7.3 追加 local_culling：判定闸门（..._decisions，
# 不搭图）与剔除后一致性（..._culling，要搭图）拆两个文件，让两类失败在测试名上就能区分。
# P8.2 之后按 R-012（单文件 ≤400 行）继续拆：
#   triangulation  → 几何还原 / 拒绝关卡
#   local_mapper   → 主路径 / 失败分类 / 配置面
sfc_add_test(mapping
  test/test_mapping_gravity.cpp
  test/test_mapping_plane_cache.cpp
  test/test_mapping_plane_extractor.cpp
  test/test_mapping_depth_scale.cpp
  test/test_triangulation.cpp
  test/test_intrinsics_refinement.cpp
  test/test_triangulation_rejection.cpp
  test/test_local_mapper.cpp
  test/test_local_mapper_failures.cpp
  test/test_local_mapper_config.cpp
  test/test_mapping_depth_points.cpp
  test/test_mapping_depth_fold.cpp
  test/test_local_fuse.cpp
  test/test_mapping_async_ba.cpp
  test/test_local_ba.cpp
  test/test_local_culling_decisions.cpp
  test/test_local_culling.cpp
  test/test_mapping_loop_detector.cpp
  test/test_mapping_loop_closure.cpp
  test/test_mapping_global_ba.cpp
)

# tracking 目前只有初始化；P6.2 起 tracker / motion_model 的测试一起归到这个目标。
# 拆两个源文件：反投影与跳过策略（test_initializer）跟失败路径与配置（..._errors）职责不同。
# P6.2 追加 motion_model（恒速外推）与 tracker（PnP+BA 端到端）。
# P6.3 追加 keyframe_decision（三条闸门与阈值边界）。
# P6.4 追加 tracking_session（LOST 状态机与重定位）。
# 2026-11-30 鲁棒性轮：追加 relocalizer（全局重定位）与 keyframe_decision_parallax
# （c4 视差闸门）。decision 的两条闸门组职责不同，拆开也守住单文件 ≤400 行。
sfc_add_test(tracking
  test/test_initializer.cpp
  test/test_initializer_errors.cpp
  test/test_keyframe_decision.cpp
  test/test_tracking_local_map.cpp
  test/test_tracking_assignment.cpp
  test/test_tracking_depth.cpp
  test/test_motion_model.cpp
  test/test_tracker.cpp
  test/test_tracker_errors.cpp
  test/test_tracker_prior.cpp
  test/test_tracking_session.cpp
  test/test_tracking_session_relocalization.cpp
  test/test_relocalizer.cpp
  test/test_keyframe_decision_parallax.cpp
  test/test_keyframe_decision_hysteresis.cpp
  test/test_tracking_pyramid.cpp
  test/test_line_pose_refinement.cpp
  test/test_line_matching.cpp
)

# test_settings 要读仓库里那份 config/tum_rgbd.yaml：用源码目录的绝对路径而不是
# 相对路径，否则 ctest 在不同工作目录下启动就会找不到文件。
target_compile_definitions(test_io PRIVATE SFC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
