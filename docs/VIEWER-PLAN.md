# SFC-SLAM_v2 前端可视化程序 — 实施计划

状态：**待批准，未动工**（设计门禁：计划批准前不写实现代码）
规格来源：`docs/VIEWER-HANDOFF.md`（829 行） / 设计稿 `../SFC-SLAM_v2_wibe_viewer/UI示意图/{UI示意图,参数子界面}.svg`
本文件只写**怎么做、按什么顺序做、做到什么算完**，不重复 handoff 的设计论证。

---

## 0. 已锁定决策

| # | 问题 | 决策 | 理由 |
|---|------|------|------|
| A | Qt 工具链 | `C:\Qt\MaintenanceTool.exe` 增装 **Qt 6.12.1 MSVC 2022 64-bit** | MinGW Qt 无法链接 MSVC 核心库（ABI 冲突）；vcpkg qtbase 只有 Release 且 MinGW kit 作废 |
| B | 代码落位 | 核心仓库 `E:\forwork\FishBot\SFC-SLAM_v2\src\viewer\` | 一套 CMake、传递依赖自动解决、ctest 统一；CMakeLists 干净，只做加法 |
| C | 交付范围 | **L2 完整调试器** = handoff T1–T8 + T11 | 观测闭环 + 3D + 完整播放语义 + 日志；**T9 参数对话框、T10 数据集对话框移出 v1** |
| D | 还原度 | **F3**：QSS 打底 → 截图/SVG 并排逐项贴合至接近像素级 | |
| E | 废弃 | `_wibe_viewer\VSLAM`（Qt 默认模板）保留但不参与构建 | |

v2 预留（本计划不实现，但接口不堵死）：参数对话框（`io::Settings` 值对象 + YAML 定点文本替换）、数据集注册表、关键帧跳转、导出 PNG、EuRoC/视频源。

---

## 1. 交付物

```
src/system/system_observation.h        # 观测结构体 + SystemObserver 接口（无 Qt 依赖）
src/system/system_observation.cpp      # 观测装配：id 水位线、参考帧投影、回放缓存索引
src/viewer/main_window.{h,cpp}
src/viewer/image_canvas.{h,cpp}        # QWidget + QPainter 主图像区
src/viewer/map_canvas.{h,cpp}          # QOpenGLWidget 点云/轨迹/视锥
src/viewer/monitor_panel.{h,cpp}
src/viewer/playback_bar.{h,cpp}
src/viewer/slam_worker.{h,cpp}         # worker 线程 + 命令队列
src/viewer/playback_controller.{h,cpp} # 纯逻辑状态机（可单测，无 Qt Widget 依赖）
src/viewer/observation_slot.h          # 单槽快照
src/viewer/theme.h / style_sheet.cpp   # 唯一允许 hex 的地方
src/viewer/log_sink.{h,cpp}
src/io/tum_dataset.{h,cpp}             # 随机访问数据集
src/viewer/viewer_main.cpp
test/test_system_observation.cpp
test/test_tum_dataset.cpp
test/test_viewer_playback.cpp
docs/VIEWER-PLAN.md                    # 本文件
CMakeLists.txt / CMakePresets.json     # 增 viewer option 与 preset
```

---

## 2. handoff 未写死、本计划定下来的 6 件事

### 2.1 观测在哪一层装配
不新增 `SystemObserver` 的第二个实现，也不让 UI 摸 `Map`。数据流：

```
System::trackRgbd(frame)            ← worker 线程独占
  ├─ 特征提取 / 线段提取（已有）
  ├─ Impl::initializeFrame | Impl::trackFrame
  └─ Impl::publishObservation(frame, features, report, elapsed)   ← 新增，唯一出口
        ├─ 取 pose / status / inlierCount / frameMillis
        ├─ 参考关键帧投影 → FeatureObservation.refU/refV
        ├─ 水位线 diff → newKeyFrames / newMapPoints
        └─ observer->onFrame(FrameObservation)  (observer==nullptr 时整段 skip)
```

`TrackResult` / `StageTimings` 的拷贝留在 `Impl` 内部（`std::optional<TrackResult> lastResult_`），`trackRgbd` 末尾一次性装配。理由：`afterTracking` 有 5 条 return 路径（失败/丢失/重定位/插帧），在每条路径插 3 行必然漏；集中到 `trackRgbd` 单点只有一处。

**匹配线的参考帧像素必须在这里抓**：`afterTracking` 入口处的 `currentKeyFrame` 就是本帧参考帧，插帧后它会被替换，之后再取就错了。参考像素 = 用参考位姿把 `pointWorld` 投到图像上（针孔 + 该帧 camera），与本帧像素（直接用 `correspondences[i].pixel` 实测值，不重投）配成一对。

### 2.2 逐条内点标记（handoff 漏了）
`TrackResult` 只有 `inlierCount`，**没有逐条内点标记** → 内点高亮画不出来。两个方案，T1 开工第一件事二选一：

- **方案 A（首选）**：`TrackResult` 增 `std::vector<std::uint8_t> inlierMask`，与 `correspondences` 同序。填充点放在**重算 inlierCount 的那一处**（`tracker.cpp` 的 `countInliers` 调用 + `applyRefinement` 内部的重算），保证 mask 与最终 `inlierCount` 同口径。这就是 handoff 担心的「两个口径混比」的同一处，一次修对。
- **方案 B（退路，零侵入 tracker）**：观测层用最终位姿 + `settings.tracker.pnpReprojectionError` 自己重算 mask。代价是复制 20 行投影逻辑，且改阈值时两处要同步。

判定成本：A 约 40 行改动 + 2 个测试断言；B 约 25 行新代码。**先按 A 做，如果 `applyRefinement` 内部结构不适合埋点再退 B。**

已知陷阱：`tracker.cpp` 里 `pnpInliers`（RANSAC 产出）**不能直接当 mask 用** —— `result.inlierCount` 是用最终 PnP 位姿重算的，BA 精化和线精化还会再改位姿与计数，两者根本不是同一批点。

### 2.3 回放缓存的内存上限
handoff 只说 `maxCachedFrames` 默认 600，没说图像。实测单帧 640×480 BGR ≈ 0.9 MB，600 帧原图 = 552 MB，不可接受。**定案**：

- 观测缓存：600 帧 ×（特征 ≤ 600 × ~40 B）≈ **14 MB**
- 图像缓存：`cv::imencode(".jpg", 85)` ≈ 50 KB/帧 × 300 帧 ≈ **15 MB**（回放时解码 1–3 ms，可接受；实时播放不读缓存，直接显示当前帧）
- 常量集中在 `theme.h` 旁的一个 `viewer/limits.h`，不散落

### 2.4 播放语义的边界
| 操作 | 做什么 | 不做什么 |
|------|--------|----------|
| 暂停 / 继续 | 置原子标志 + 唤醒 cv | 不动 System |
| 上一帧 / 拖回 | 只改 `displayIndex`，从缓存取观测+JPEG | 不碰 SLAM 状态 |
| 重放到第 N 帧 | 析构 System → 重建 → 快进 N 帧 → 继续 | 不回滚，成本 O(N)，UI 显示进度且禁用其它命令 |
| 超出缓存范围拖回 | clamp 到缓存头部并提示 | 不静默乱跳 |

「回放中」状态必须在监控面板上可见（handoff §6.3 明确要求），且此时「当前帧率」显示为 `—` 而不是 0。

### 2.5 线程与生命周期
- `SlamWorker` 持 `System`，构造与析构**都在 worker 线程**（`System::shutdown` 会跑全局 BA + 平滑 + 写轨迹，放主线程会卡死 UI）。
- 命令队列 `std::deque<SlamCommand>` + `condition_variable`；命令：`Pause/Resume/StepForward/ReplayTo/OpenDataset/Quit`。
- 观测投递：单槽 `SnapshotSlot{mutex; shared_ptr<const FrameObservation> latest; uint64_t version}`，UI 用 16 ms `QTimer` 按 version 变化重建，**不排队、不丢帧阻塞**。
- 关窗顺序：`pause → quit 命令 → join → 销毁 slot`。任何一步反过来都会在 SLAM 写轨迹时抢 Map。

### 2.6 只读 Settings
v1 **不做参数写回**。`io::Settings` 是值对象、无 setter，UI 只 `<read>` 展示（监控面板右侧如有「当前配置」就别画，避免画了不能改）。工具栏参数的入口到 v2 再加。这条必须写进界面：v1 里任何「看起来能改」的控件都是 bug。

---

## 3. 里程碑

工作量按「首次写这块代码」估，不含 Qt 安装等待。

### T1 观测层（1.5 天）
- `system_observation.h/.cpp`：5 个结构体 + `SystemObserver` + id 水位线纯函数 `ObservationDiff`
- `System::setObserver()`（默认 nullptr，零开销）；`Impl::lastResult_`；`publishObservation` 单点装配
- 2.2 的内点 mask（方案 A）
- `test_system_observation.cpp`：水位线增量正确性、observer 为 null 时不崩、mask 长度 == correspondences 长度
- **验收**：`sfc_slam_run` 跑 633 帧轨迹**逐字节不变**；装一个打日志的 observer，新关键帧/新地图点总数与 `Map` 终态一致

### T2 确认异步 BA 写回线程（0.5 天）
- 读 `async_ba` 实现，确认写回发生在 SLAM 线程（`applyReady()` 内），观测采集点在其之后
- 若发现写回在后台线程 → 观测层加 `std::mutex` 或把采集挪进 `applyReady` 之后（handoff 已预警）
- **验收**：一段注释 + 一个断言，写清楚「为什么这里是安全的」

### T3 TumDataset + 数据集底座（1 天）
- `io/tum_dataset.{h,cpp}`：`open/size/frameAt(i)/timestampAt(i)`，内部复用现有关联逻辑（`mPairs`）
- `TumRgbdSource` 改成薄包装（对外行为不变，`test_io_*` 全绿）
- `test_tum_dataset.cpp`：越界返回 nullopt、时间戳单调、与 `TumRgbdSource` 逐帧结果一致
- **验收**：不装 Qt 的机器 ctest 全绿

> T1–T3 不依赖 Qt，可在 Qt 组件装好之前完成。**T4 起必须等 `Desktop Qt 6.12.1 MSVC2022 64bit` kit 就位。**

### T4 空壳窗口（1 天）
- `main_window` + `theme.h` + `style_sheet.cpp`：1600×940、最小 1280×800、工具栏/左主区/右上/右下面板/状态栏按 SVG 坐标落位
- 五个 toggle pill、播放条、状态徽章先画成静态假数据
- **验收**：截图与 `UI示意图.svg` 并排，面板外框位置误差 ≤ 4 px；关窗无崩溃；DPI 150% 下不错位

### T5 线程接通（1 天）
- `SlamWorker` + `SnapshotSlot` + 命令队列；worker 里开 `TumDataset` + `System`（`SystemDependencies.frameSource` 留空）
- 图像帧从 worker 走**同一个 slot** 带给 UI（`cv::Mat` → `QImage` 用 `Format_BGR888`，注意 `QImage` 不持有 Mat 内存，必须 `.copy()`）
- **验收**：633 帧跑完不崩不卡；暂停能立刻停住；连续播放 CPU 单核 < 40%

### T6 ImageCanvas（1.5 天）
- QPainter 双缓冲：图像缩放（保持宽高比、letterbox）、特征点圆点、内点高亮（红 `#E0605F` / 普通 `#79B5A4`）、匹配线（`#9BB8D6`）
- 左上叠层 `Cam0: {w}x{h} @ {fps}Hz`
- **验收**：633 帧任意时刻拖窗口不变形；toggle 关闭后该图层 0 绘制（用 paint 计数断言）

### T7 MapCanvas（1.5 天）
- `QOpenGLWidget` + `glDrawArrays(GL_POINTS / GL_LINES)`；点云 `#79B5A4`、轨迹 `#5B8DB8`、参考轨迹 `#B9B3A6`、视锥 `#C6E9D3`
- 轨道相机（左键转、滚轮缩、右键平移），`Map` 数据只在 worker 线程读、以 `MapPointObservation` 数组的形式送到 UI
- **验收**：3D 区不闪、不黑屏；10000 点下 60 fps；缩放极限不翻车

### T8 播放语义（1 天）
- `playback_controller.{h,cpp}` 纯逻辑：暂停/单步/拖回/重放 状态机，无 Qt Widget 依赖
- `test_viewer_playback.cpp` 覆盖：拖回超界 clamp、重放期间命令拒绝、暂停中单步只前进 1
- **验收**：单测全绿 + 手动按 handoff §6.3 三种语义逐条走一遍

### T11 日志面板（0.5 天）
- `spdlog::default_logger()->sinks().push_back(QtLogSink)`，`QPlainTextEdit` + `setMaximumBlockCount`
- **验收**：中文不乱码、日志不涨内存（跑满 633 帧后工作集稳定）

### 联调与贴合（1 天）
- 逐项对照 SVG 调间距/字号/阴影；三张关键截图存档到 `docs/screenshots/`
- 全量 `ctest`；Release viewer 双击不弹控制台；轨迹与 `sfc_slam_run` 逐字节比对

合计 **约 10 个工作日**（含等待与踩坑余量）。

---

## 4. 构建接入

```cmake
option(SFC_BUILD_VIEWER "构建 Qt 可视化前端" OFF)      # 默认 OFF，不装 Qt 的机器行为不变

if(SFC_BUILD_VIEWER)
  find_package(Qt6 6.12 REQUIRED COMPONENTS Core Gui Widgets OpenGLWidgets)
  set(CMAKE_AUTOMOC ON)                                # 只在此分支打开
  add_library(sfc_viewer_core STATIC src/viewer/...)
  target_link_libraries(sfc_viewer_core PUBLIC sfc_system Qt6::Widgets Qt6::OpenGLWidgets)
  add_executable(sfc_viewer WIN32 src/viewer/viewer_main.cpp)
  target_link_libraries(sfc_viewer PRIVATE sfc_viewer_core)
  # /W4 对 Qt 头：target_include_directories 的 SYSTEM 属性由 Qt6 imported target 自带，
  # 若仍有警告，用 set_property(SOURCE ... PROPERTY COMPILE_OPTIONS "/wd...") 收敛，不改全局
endif()
```

- `CMakePresets.json` 增 `msvc-release-viewer`（inherits `msvc-release`，加 `-DSFC_BUILD_VIEWER=ON`）
- **只支持 Release**：vcpkg `x64-windows` 是 release-only 二进制，与 Debug 核心库混链会 LNK2038（`_ITERATOR_DEBUG_LEVEL` 不匹配）。Debug 下 `SFC_BUILD_VIEWER` 保持 OFF，不做 Qt Debug 构建。
- 部署：`windeployqt --release --no-translations sfc_viewer.exe`，第一步先跑通再谈打包

---

## 5. 测试策略

不用 QtTest 做 widget 测试（慢且脆）。可测逻辑全部下沉到无 Qt 依赖的类：

| 测试 | 覆盖 | 依赖 |
|------|------|------|
| `test_system_observation` | id 水位线、mask 长度、observer null 安全 | 无 Qt |
| `test_tum_dataset` | 随机访问、边界、与顺序读取一致 | 无 Qt |
| `test_viewer_playback` | 播放状态机 3 种语义 | 无 Qt |
| 手动清单 | 视觉贴合、3D 不闪、633 帧轨迹一致、双击无控制台 | Release viewer |

`SFC_BUILD_VIEWER=OFF` 时上述三个测试仍要能编译运行（它们不链接 Qt）。

---

## 6. 风险表

| 风险 | 影响 | 对策 |
|------|------|------|
| Qt MSVC 组件没装好 | T4 起全线停摆 | T1–T3 先做；装好后先跑一个 20 行 hello-QOpenGLWidget 验证 kit |
| Debug/Release 混链 LNK2038 | 编不过 | viewer 只走 Release preset |
| 结构体改动后增量构建→ 0xc0000005 | 运行期随机崩 | 改 `FrameObservation` 布局后 `rm -rf build/msvc-release` 重建 |
| `Map` 无锁 | 数据竞争、偶发崩 | 只有 worker 线程读；UI 只见 POD 数组；代码审查卡这一条 |
| 观测层每帧拷贝 | 633 帧下变慢 | `FeatureObservation` 用 POD + `reserve`；实测单帧装配 < 0.2 ms，超了就换成复用缓冲 |
| 中文写文件乱码 | 源码损坏 | 一律用 write/edit 工具，禁止 PowerShell 重定向 |
| QOpenGLWidget 套 QGraphicsDropShadowEffect | 3D 区黑屏 | 阴影只加在普通 QWidget 卡片上，3D 卡片用边框替代 |

---

## 7. 明确不做

单目视频模式（控件禁用 + tooltip）、EuRoC/KITTI/自定义 reader、运行期热改参数、真时间回溯、参数对话框（T9）、数据集对话框（T10）、关键帧点击跳转、导出 PNG、多相机、地图编辑、跨平台。

---

## 8. 开工条件

1. 本计划经用户批准
2. `C:\Qt\MaintenanceTool.exe` → `Qt 6.12.1 → MSVC 2022 64-bit` 装完（用户操作，我无法代登录）
3. 装完我跑一次 `cmake --preset msvc-release -DSFC_BUILD_VIEWER=ON` 验证 kit 能被找到

T1–T3 可在 2 完成前先动手。
