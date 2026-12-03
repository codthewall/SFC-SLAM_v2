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
  src/io/prefetch_frame_source.cpp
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
  src/optimization/depth_field.cpp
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
  spdlog::spdlog
)

# tracking：跟踪与初始化。初始化需要 map（写关键帧/地图点）与 camera（去畸变），
# 跟踪需要 optimization（motion-only BA 精化）与 opencv_calib3d（solvePnPRansac）。
add_library(sfc_tracking
  src/tracking/depth_gate.cpp
  src/tracking/initializer.cpp
  src/tracking/keyframe_decision.cpp
  src/tracking/keypoint_grid.cpp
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
  src/system/system_dense_map.cpp
  src/system/system_dense.cpp
  src/system/dense_map_geometry.cpp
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

# 时间戳体检：配对质量、相邻帧间隔的洞、滚动快门量级。只读数据集与 GT。
add_executable(sfc_probe_time_sync tools/probe_time_sync.cpp)
target_link_libraries(sfc_probe_time_sync PRIVATE sfc_io sfc_utils spdlog::spdlog)

# ORB 耗时构成（计划 P6 的 F0）：detect / compute / 均匀化 / 反投影各占多少，
# 以及 OpenCV 线程数是否改变描述子字节。
add_executable(sfc_probe_orb_cost tools/probe_orb_cost.cpp)
target_link_libraries(sfc_probe_orb_cost PRIVATE sfc_io sfc_camera sfc_features sfc_utils
  opencv_core opencv_imgproc opencv_features2d opencv_imgcodecs spdlog::spdlog)

# 深度形变场测量（计划 P2）：8×6 网格的多视比方程，判「深度误差是否逐位置变化」。
add_executable(sfc_probe_depth_field tools/probe_depth_field.cpp)
target_link_libraries(sfc_probe_depth_field PRIVATE sfc_io sfc_camera sfc_utils opencv_core
                                                Eigen3::Eigen spdlog::spdlog)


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
  test/test_system_backend_stats.cpp
  test/test_system_observation_equivalence.cpp
  test/test_system_frontend_residuals.cpp
  test/test_system_map_connectivity.cpp
  test/test_system_trajectory_correction.cpp
  test/test_system_dense_map.cpp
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
  test/test_tracking_keypoint_grid.cpp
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

# ---------------------------------------------------------------------------
# 查看器（Qt6 Widgets）
# ---------------------------------------------------------------------------
# 默认关闭：不装 Qt 的机器照常配置、编译、跑测试（交接 §15 第一条验收）。
#
# 为什么必须用 Release 配置构建：vcpkg 的 x64-windows triplet 只生产 Release 库
# （`/MD`），而 Qt 的 Debug 库是 `/MDd`。两者混进同一个可执行文件会在链接期撞
# LNK2038（RuntimeLibrary 不匹配）。所以查看器只在 `msvc-release` 预设下构建：
#   cmake --preset msvc-release -DSFC_BUILD_VIEWER=ON -DCMAKE_PREFIX_PATH=C:/Qt/6.12.1/msvc2022_64
option(SFC_BUILD_VIEWER "构建 Qt 可视化调试器 sfc_viewer" OFF)

if(SFC_BUILD_VIEWER)
  find_package(Qt6 6.5 REQUIRED COMPONENTS Core Gui Widgets Network)

  # 版本号只有这一个来源；「检查更新」拿它跟 GitHub Release 的 tag 比大小。
  set(SFC_VIEWER_VERSION "0.1.0" CACHE STRING "sfc_viewer 的语义化版本号（不含 v 前缀）")
  # 提交号与构建时间烧进二进制：用户报「哪个版本有问题」时能直接对上代码。
  # 允许外部指定 -DSFC_VIEWER_COMMIT=xxxxxxx 来发版：此时不追加 -dirty，
  # 因为发版时工作区里常有别的线的未提交改动，不该把发行版标成 dirty。
  set(SFC_VIEWER_COMMIT "" CACHE STRING "sfc_viewer 的提交号（留空则自动从 git 取）")
  if(SFC_VIEWER_COMMIT STREQUAL "")
    execute_process(
      COMMAND git rev-parse --short HEAD
      WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
      OUTPUT_VARIABLE SFC_VIEWER_COMMIT
      OUTPUT_STRIP_TRAILING_WHITESPACE
      ERROR_QUIET
      RESULT_VARIABLE _sfc_git_result)
    if(NOT _sfc_git_result EQUAL 0 OR SFC_VIEWER_COMMIT STREQUAL "")
      set(SFC_VIEWER_COMMIT "unknown")
    else()
      execute_process(
        COMMAND git status --porcelain --untracked-files=no
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        OUTPUT_VARIABLE _sfc_git_status
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET)
      if(NOT _sfc_git_status STREQUAL "")
        string(APPEND SFC_VIEWER_COMMIT "-dirty")
      endif()
    endif()
  endif()
  string(TIMESTAMP SFC_VIEWER_BUILD_TIME "%Y-%m-%dT%H:%M:%SZ" UTC)
  configure_file(
    "${CMAKE_SOURCE_DIR}/src/viewer/viewer_version.h.in"
    "${CMAKE_BINARY_DIR}/generated/viewer/viewer_version.h"
    @ONLY)

  # 界面逻辑单独成库：exe 只剩一个 main，后续要给它写测试（或做无窗口的命令行
  # 冒烟）时可以直接链这个库，不必拉起 QApplication。
  add_library(sfc_viewer_core STATIC
    src/viewer/panel_widget.cpp
    src/viewer/monitor_panel.cpp
    src/viewer/playback_bar.cpp
    src/viewer/image_canvas.cpp
    src/viewer/map_accumulator.cpp
    src/viewer/trajectory_error.cpp
    src/viewer/metric_text.cpp
    src/viewer/map_canvas.cpp
    src/viewer/map_canvas_layers.cpp
    src/viewer/observation_display.cpp
    src/viewer/process_meter.cpp
    src/viewer/frame_cache.cpp
    src/viewer/log_store.cpp
    src/viewer/log_sink.cpp
    src/viewer/log_panel.cpp
    src/viewer/parameter_dialog.cpp
    src/viewer/dataset_registry.cpp
    src/viewer/dataset_dialog.cpp
    src/viewer/update_feed.cpp
    src/viewer/update_installer.cpp
    src/viewer/update_service.cpp
    src/viewer/update_dialog.cpp
    src/viewer/slam_worker.cpp
    src/viewer/main_window.cpp
    src/viewer/main_window_worker.cpp
    src/viewer/main_window_layout.cpp
    src/viewer/main_window_playback.cpp
    src/viewer/main_window_log.cpp
    src/viewer/main_window_update.cpp
    src/viewer/style_sheet.cpp
  )
  # AUTOMOC 逐目标开启：全局开会让所有已有目标都去扫头文件，拖慢增量构建。
  set_target_properties(sfc_viewer_core PROPERTIES AUTOMOC ON)
  # 生成的 viewer_version.h 落在构建目录里，用 "viewer/xxx.h" 的写法引用它。
  target_include_directories(sfc_viewer_core PUBLIC "${CMAKE_BINARY_DIR}/generated")
  # 默认配置文件路径烧进二进制：这是个在源码树里跑的调试工具，让它在运行时猜
  # 「可执行文件往上第几层是源码根」不可靠。要换配置用环境变量 SFC_SLAM_SETTINGS。
  # PUBLIC 而不是 PRIVATE：`viewer_paths.h` 是公开头文件，用到它的测试目标
  # （test_viewer）也必须看到这个宏，否则头文件里那句字面量会展开成语法错误。
  target_compile_definitions(sfc_viewer_core PUBLIC
    "SFC_VIEWER_DEFAULT_SETTINGS=\"${CMAKE_SOURCE_DIR}/config/tum_freiburg1_desk2.yaml\""
  )
  target_link_libraries(sfc_viewer_core PUBLIC
    sfc_common
    sfc_utils
    sfc_io
    sfc_features
    sfc_system
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    # 检查更新要发 HTTPS 请求；Qt 在 Windows 上走系统 Schannel，不需要额外带 OpenSSL。
    Qt6::Network
    # GetProcessMemoryInfo（进程资源读数）在 Psapi 里；GetProcessTimes 属 kernel32，默认已链。
    psapi
  )

  # 界面里唯一会「算数」的地方有两处：位姿对齐与误差统计（算偏了会让人误判 SLAM
  # 精度），以及回放缓存（命中/淘汰判错会让「上一帧」显示错帧）。都放在这个分支里
  # 是因为它们必须链 Qt。
  add_executable(test_viewer
    test/test_viewer_main.cpp
    test/test_viewer_trajectory_error.cpp
    test/test_viewer_frame_cache.cpp
    test/test_viewer_log_store.cpp
    test/test_viewer_dataset_registry.cpp
    test/test_viewer_dialogs.cpp
    test/test_viewer_update.cpp
  )
  # 不用 GTest::gtest_main：对话框与画布需要先有 QApplication，见 test_viewer_main.cpp。
  target_link_libraries(test_viewer
    PRIVATE
      sfc_viewer_core
      GTest::gtest
  )
  add_test(NAME test_viewer COMMAND test_viewer)

  # 版式核对用的小工具：把更新对话框分别以三种状态渲染成 PNG，不进 ctest。
  # 单独成 exe 而不是塞进测试：截图要摆三个状态，写在 gtest 里会互相干扰窗口状态。
  add_executable(shot_update_dialog tools/shot_update_dialog.cpp)
  target_link_libraries(shot_update_dialog PRIVATE sfc_viewer_core)

  # WIN32 子系统：双击不弹控制台窗口（交接 §15）。
  add_executable(sfc_viewer WIN32 src/viewer/viewer_main.cpp)
  target_link_libraries(sfc_viewer PRIVATE sfc_viewer_core)

  # 把 Qt 运行库拷到 exe 旁边，否则双击报「找不到 Qt6Core.dll」。
  # 不带 --no-compiler-runtime：连 MSVC 运行库一起拷，拿到的目录拷到没有装过
  # Visual Studio / Qt 的机器上也能直接双击运行。
  get_target_property(_sfc_qt_qmake Qt6::qmake IMPORTED_LOCATION)
  get_filename_component(_sfc_qt_bin "${_sfc_qt_qmake}" DIRECTORY)
  find_program(SFC_WINDEPLOYQT windeployqt HINTS "${_sfc_qt_bin}")
  if(SFC_WINDEPLOYQT)
    add_custom_command(TARGET sfc_viewer POST_BUILD
      COMMAND "${SFC_WINDEPLOYQT}" --no-translations
              "$<TARGET_FILE:sfc_viewer>"
      COMMENT "windeployqt: 复制 Qt 运行库到 sfc_viewer.exe 旁边"
      VERBATIM)
  else()
    message(WARNING "未找到 windeployqt，sfc_viewer.exe 需要手动补 Qt DLL")
  endif()
endif()
