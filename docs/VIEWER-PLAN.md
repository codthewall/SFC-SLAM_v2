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

---

## 9. 分发给没有装 Qt 的人

`sfc_viewer.exe` 是原生桌面程序，**没有端口**，也不依赖目标机器装 Qt——运行库
（Qt6 + 插件 + vcpkg 的 opencv/g2o/ceres + MSVC CRT）都拷在 exe 旁边。

一条命令打出自包含目录：

```
powershell -NoProfile -ExecutionPolicy Bypass -File scripts\package-viewer.ps1
```

产物：

| 路径 | 内容 |
| --- | --- |
| `dist\sfc_viewer\` | `sfc_viewer.exe` + 26 个运行库 + `platforms/ styles/ imageformats/ iconengines/ tls/` + `运行说明.txt`，约 70 MB |
| `dist\sfc_viewer.zip` | 上面那份的压缩包，约 28 MB |

目标机器只需要两样：这个目录 + 一个 TUM RGB-D 数据集（数据集不打包，几百 MB
且与代码无关）。

两个实现细节值得记住：

1. `windeployqt` 的 `--no-compiler-runtime` 必须去掉，否则 MSVC 运行库不在包里；
   但它即使不加也**找不到** VS 的 Redist 目录时会静默跳过，所以 `package-viewer.ps1`
   自己从 `VC\Redist\MSVC\<最新版本>\x64\Microsoft.VC143.CRT` 取（该目录下还有
   `v143` 子目录，按字符串倒序会排到版本号前面，必须先按 `^\d+\.` 过滤）。
2. `opencv_imgcodecs4.dll` 的依赖 `tiff.dll` 不在 `sfc_viewer.exe` 的直接依赖表里，
   漏拷的表现是双击后**进程立刻退出、退出码 `0xC0000135`（DLL 未找到）且没有任何
   报错窗口**。验证打包是否完整就用这个判据：把 `PATH` 收紧成只剩 `system32` 再
   启动，`HasExited` 必须为 False。

---

## 7. 执行进度

### 已完成

| 任务 | 状态 | 证据 |
| --- | --- | --- |
| T1 观测层 | ✅ | `src/system/system_observation.{h,cpp}` + 逐条内点 mask（`TrackResult::inlierMask`）；`test_system_observation.cpp` 11 例 |
| T2 异步 BA 线程 | ✅ | `src/mapping/async_local_ba.h` 的线程契约（快照只读、`applyReady()` 在主线程写回）+ 全仓只有这一个 `std::thread`；结论写进 `system_observation.h` 头注释 |
| T3 TumDataset | ✅ | `src/io/tum_dataset.{h,cpp}`；`TumRgbdSource` 收敛为薄包装；`test_tum_dataset.cpp` 6 例（含逐像素等价） |
| T4 空壳窗口 | ✅ | `src/viewer/`（theme/QSS/panel/monitor/playback/image/map/main_window）+ `sfc_build_viewer` 选项；Release 出图见 `results/viewer_t4.png` |
| T5 线程接通 | ✅ | `src/viewer/{slam_worker,observation_sink,snapshot_slot}.cpp` + `io::TumDataset` 随机访问；界面显示 633 帧、19 Hz、单帧 32 ms（`results/viewer_t5*.png`） |
| T6 主图叠加 | ✅ | `src/viewer/{image_canvas,process_meter}.cpp`：内外点两趟绘制、匹配线批量 `drawLines`、Win32 CPU/内存读数；结果见 `results/viewer_t6_final.png` |
| T7 3D 面板 | ✅ | `src/viewer/{map_snapshot.h,map_accumulator,map_canvas}.cpp`：全量快照（点云/关键帧用 `shared_ptr` 冻结发布）、正交固定视角、当前帧视锥；见 `results/viewer_t7.png`、`results/viewer_t7_kf.png` |
| T7 续：稠密地图 | ✅ | 改吃核心库 D5 的 `System::denseMap()`（dense_cloud 已删）；`map_canvas_layers.cpp` 的 `renderDenseLayer` 按像素铺点、缓存键用 `dense->revision`；彩色点云 + 可拖动 + 灰真值线 + 误差读数见 `results/viewer_dense4.png`、`viewer_t7_color6.png` |
| T8 播放语义 | ✅ | `src/viewer/frame_cache.{h,cpp}`（600 帧观测 + JPEG 图像）+ `main_window_playback.cpp`：点「上一帧」走缓存，SLAM 不重建；`test_viewer_frame_cache.cpp` 8 例；证据 `results/viewer_t8_prev.png` |
| T11 日志面板 | ✅ | `src/viewer/{log_store,log_sink,log_panel}.{h,cpp}` + `main_window_log.cpp`：spdlog sink 注入、2000 行环形缓冲、等级过滤；`test_viewer_log_store.cpp` 7 例；证据 `results/viewer_t11b.png` |
| T9′ 参数对话框（只读） | ✅ | `src/viewer/parameter_dialog.{h,cpp}`：四页签（相机内参/特征提取/跟踪与匹配/后端优化）、值来自 `FrameSnapshot::settings`（worker 侧拷一份 `System::settings()`）、全部只读可复制；证据 `results/dialog_parameters.png`（由 `test_viewer` 用 `QWidget::grab()` 导出，不依赖屏幕） |
| T10′ 选择数据集对话框 | ✅ | `src/viewer/{dataset_registry,dataset_dialog}.{h,cpp}`：`QSettings` 登记表（`名字|路径` 一行一条）、逐行可用性探测（直接 `io::TumDataset::open`）、可用/不可用徽章、`当前` 描边徽章、选中行浅绿底 + 4px 深绿竖条、`删除`（只改登记表、不动磁盘）、`+ 添加新数据集`/`重新检查`/`确认选择`；路径用 `ElidedLabel` 中间省略；证据 `results/dialog_datasets.png` |
| 代码整洁（R-012） | ✅ | `map_canvas.cpp` 608→311 行 + 新 `map_canvas_layers.cpp` 280 行；`main_window.cpp` 649→199 行 + 拆出 `main_window_{layout,worker,playback,log}.cpp`（178/170/79/36 行）+ 共享 `main_window_internal.h`、`observation_display.{h,cpp}`、`map_canvas_style.h` |
| T12 自更新 | ✅ | `src/viewer/{update_feed,update_installer,update_service,update_dialog}.{h,cpp}` + `main_window_update.cpp`：启动后 1.5 s 后台查 GitHub Release、状态栏「检查更新/更新 vX」入口、变更说明预览、下载 → `tar` 解压 → 写 `apply_update.bat` → 重启替换；`test_viewer_update.cpp` 17 例；证据 `results/dialog_update.png`、`dialog_update_uptodate.png`、`dialog_update_error.png`、`results/viewer_update_bar.png` |

### 已知问题（需要单独一轮诊断）

| 现象 | 证据 | 初步判断 |
| --- | --- | --- |
| 跑完 633 帧后约 20–25 s 窗口自行消失 | 三次复现（`sfc_viewer.exe` 起、不点任何东西、`Start-Process` 读到 `ExitCode=0`），日志末尾是 `System 未显式 shutdown 即析构，资源按默认顺序释放（轨迹未写出）` + `DenseMap: 停止…` | 走的是「进程退出 → 析构」而不是 `closeEvent`（`closeEvent` 里会先 `shutdown()`，不会有那条警告）。viewer 侧没有 `quit()` 调用，怀疑与核心库 D5 析构链或 `QApplication` 的 last-window-closed 时机有关；与本次自更新功能无关（更新功能上线前的现象同样存在）。修它需要一次带调试器的独立会话 |


测试：Debug 全量 `ctest` 9/9 通过；viewer 侧 `build/msvc-release/test_viewer.exe` **54 例全绿**（含更新链路的 17 例）
（`test_viewer_main.cpp` 自己建 `QApplication`，不再用 `GTest::gtest_main`——对话框与画布没有
`QApplication` 时构造即中止）。`SFC_VIEWER_DIALOG_SHOTS=<目录>` 会让测试顺手用 `QWidget::grab()`
导出两张对话框截图，这样验证外观不必去抢前台窗口。

### 与计划的偏离（都是实测逼出来的）

1. **T1 的「633 帧逐字节比对」换成进程内 A/B 等价性测试**。原计划那条比对要跑约 35 分钟，
   而 `sfc_slam_run` 的单次运行在本机会被外部杀掉（无崩溃记录，`RUN_EXIT=1`）。
   改用 `test_system_observation_equivalence.cpp`：同一序列跑两遍（接/不接观察者），
   逐帧报告、逐条轨迹位姿、关键帧/地图点总数必须相同 → 秒级、且失败时能定位到帧。
   真正的「viewer 路径 == sfc_slam_run 路径」逐字节比对挪到 T5/T8，那里才是有意义的对比。
2. **T3 选了「抽取共享实现」而不是「平行实现」**。`validateTumSourceConfig` /
   `resolveTumPairs` / `loadTumFrame` 三个函数被两条读取路径共用，`TumRgbdSource` 从
   349 行降到 265 行。理由：两处各写一份配对与深度换算，迟早出现「查看器第 42 帧」
   与「跑批第 42 帧」不是同一张图。
3. **T4 的 `MapCanvas` 先用 QPainter 铺底**，不是 QOpenGLWidget。交接 §8 的结论是
   GL_POINTS/GL_LINES 足够，但点数在万级时 QPainter 也够；等 T7 接上真实点云后
   若实测掉帧再换 GL，避免现在就把 `QGraphicsDropShadowEffect` 与 GL 的冲突引进来。

### 下一步

- **参数可编辑（第二交付）**：`io::Settings` 是值对象、没有 setter，所以路径是
  校验 → 备份 YAML → **文本级定点替换**（保留注释，不能整体序列化）→ 重建 `System` → 快进到当前帧。
  界面沿用 `parameter_dialog` 的四页签，把只读 `QLineEdit` 换成可编辑并接校验。
- 交互补完：关键帧点击跳转、导出 PNG、`MonitorPanel` 在最小高度 800 时的竖向弹性。
- 若还需核心库配合，只写进 `docs/VIEWER-DATA-REQUEST.md`，不改核心库（当前挂起：`FrameObservation::depthMeters` 已多余）。

### 接手说明（给下一个会话）

`src/viewer/` 现在按职责分成三层，改动前先看清落在哪层：

| 层 | 文件 | 职责 |
| --- | --- | --- |
| 线程与快照 | `slam_worker.*`、`snapshot_slot.h`、`frame_cache.*`、`map_accumulator.*`、`map_snapshot.h` | worker 线程持 `System`，把观测/地图/耗时冻结成 `FrameSnapshot`；UI 线程只读 |
| 换算与常量 | `observation_display.*`、`metric_text.*`、`theme.h`、`map_canvas_style.h`、`main_window_internal.h` | 观测→界面文字/图元、视觉常量。**颜色只准出现在 `theme.h`**（R-017） |
| 窗口与绘制 | `main_window.cpp` + `main_window_{layout,worker,playback,log}.cpp`、`image_canvas`、`map_canvas`/`map_canvas_layers`、`monitor_panel`、`playback_bar`、`log_panel` | 布局、事件、绘制 |

五条实测教训（不看会重踩）：
1. 构建一律 `MSYS_NO_PATHCONV=1 cmd /c scripts\build-viewer.bat`；裸 `cmake --build` 在 bash 里没有 vcvars，报 `fatal error C1083: 无法打开包括文件: "cstddef"`。
2. `ctest --preset msvc` **不含** `test_viewer`（`add_test` 在 `if(SFC_BUILD_VIEWER)` 内），viewer 测试要跑 `build/msvc-release/test_viewer.exe`。
3. QSS 占位符替换必须按**长度倒序**：`@brand` 是 `@brandLight` 的前缀，先换会把后者写成 `#A8D8B9Light`，QSS 只静默丢掉那一行。
4. 帧图是 `QImage::Format_BGR888`，当 `QRgb` 直接读会得到一片黑点云；取色前先 `convertToFormat(Format_RGB32)`。
5. 用 Playwright 式的「点按钮」验证交互：`scripts/click.ps1` 点、`scripts/capture-window.ps1` 截；截全屏再按坐标裁剪会因窗口位置不同而裁偏。

另两条踩在对话框上的坑：

6. **长的 QLabel 会把同一行右边的徽章挤成一条缝**（实测徽章宽度只剩 12px，文字一个字都画不出来）。修法：给长文本标签 `QSizePolicy::Ignored` + 最小宽度，再让标签自己画中间省略（`dataset_dialog.cpp` 里的 `ElidedLabel`）。别指望 `QLabel` 会省略——它只会裁掉尾巴。
7. `QListWidget::item:selected` 与 `setItemWidget` 的行控件是**两层**背景：把底色写在 `::item:selected` 上会和行控件自己的 `[selected="true"]` 叠成脏色。底色、左侧竖条、标题颜色统一交给行控件的属性选择器，`::item:selected` 一律 `background: transparent`。

  现在 viewer 侧那版（`src/viewer/dense_cloud.cpp`）是「单帧深度反投影 + 25 mm 体素只留首发点」，
  实测毛刺明显、BA 之后会与关键帧视锥错位——这不是调参问题，是数据不在 viewer 手里。
- **T8** 三种播放语义（暂停 / 回放缓存 / 重放到位）——目前「上一帧」走的是重建重放，
  第 300 帧要等 20 秒，这正是 T8 要修的。
- **T11** 日志面板（`spdlog` sink → 界面）。
- **T9/T10**（参数对话框 / 数据集对话框）已移出 v1。

### T7 落地后的实测记录（2026-12-03）

| 版本 | 帧率 | 结论 |
| --- | --- | --- |
| 稀疏地图点 + QPainter 逐点换笔色 | 6.9 Hz | 四万点逐点改笔色是最贵的写法 |
| 按颜色分桶 + 点云层缓存 | 5.8 → 10.7 Hz | 缓存键用了每帧都变的地图版本号，等于永不命中；改用点数分档才生效 |
| 主图像缩放缓存 | 17.9 Hz | 每帧重做 640×480→980×735 平滑缩放是隐形大头 |
| 稠密点云（单帧反投影） | 13.3 Hz | 点云要取色 + 积分，代价可接受 |
| **帧解码预取（一帧 lookahead）** | **23.6 Hz** | 真正的大头是 PNG 解码：和 SLAM 单帧（24.6 ms）几乎等长，串行做凭空掉一半帧率 |

留档截图：`results/viewer_t7_color6.png`（稀疏彩色点云）、`results/viewer_dense4.png`（稠密场景）、
`results/viewer_fps_prefetch.png`（预取后 23.6 Hz）。
| 8 | Qt Creator 打开过 `build/msvc-release` 之后，命令行 `cmake --preset msvc-viewer` 会报 `project could not find requested file: .../.qtcreator/cmake-helper/qtcreator-project.cmake` | 缓存里被写进了 Qt Creator 的 `CMAKE_PROJECT_INCLUDE`。不要用 `--fresh`（会连 `CMAKE_MAKE_PROGRAM` 一起清掉，从零重配要十几分钟），先 `grep -i qtcreator build/msvc-release/CMakeCache.txt` 找到那条变量删掉再 configure；不得不 `--fresh` 时必须同时带 `-DCMAKE_MAKE_PROGRAM=C:/dev/tools/ninja/ninja.exe` |
| 9 | 发版时二进制里的提交号带 `-dirty` | 工作区常有别的线的未提交改动。发版用 `cmake --preset msvc-viewer -DSFC_VIEWER_COMMIT=<已推送的短 SHA>` 固定提交号；该变量留空才自动探测并追加 `-dirty`（`CMakeLists.txt` 的 viewer 块） |
