# SFC-SLAM_v2 Qt 可视化调试工具 · 交接文档

> 本文档写给**下一个会话**。读完本文就能直接开工，不需要再解析设计稿 SVG、不需要重新摸一遍现有代码。
> 文档里的每条路径、签名、键名都取自当前工作区实况（2026-12-02 20:2x 采样）。

---

## 0. 给下一个会话的开场提示词（可直接复制）

```
读 docs/VIEWER-HANDOFF.md，按里面的 §12 任务队列开工。

硬约束先记住：
1) 只做 §13 列出的 v1 范围，不要顺手改 SLAM 算法；
2) 现有工作区有未提交改动（§2.4），不要 commit、不要 stash、不要 checkout，也不要格式化那些文件；
3) 新增代码落 src/viewer/，测试落 test/test_viewer_*.cpp，单文件 ≤400 行、单函数 ≤60 行（CODE-RULES R-001/R-002/R-012/R-013）；
4) Qt 走 vcpkg manifest feature，CMake option SFC_BUILD_VIEWER 默认 OFF —— 不装 Qt 的机器必须还能照常构建核心库；
5) 观测层（§5）是必须先做的一步，没有它 UI 拿不到匹配线和内点，别跳过直接画界面。

先做 T1（观测层 + 单测），把 test_system_observation 跑绿再动 UI。
```

---

## 1. 一句话现状

`SFC-SLAM_v2` 是一个从零实现的 RGB-D 视觉 SLAM 库（C++20 / MSVC / CMake+Ninja / vcpkg），
已经能跑通 TUM `freiburg1_desk2` 全 633 帧并写出 TUM 八列轨迹、能用 `sfc_evaluate` 出 ATE/RPE。
**但它现在只有命令行**：`sfc_slam_run` 一次性跑完数据集、写日志和轨迹，中途看不到任何东西。
这次要补的是一个 **Qt 桌面调试工具**——逐帧看特征点、匹配线、3D 点云、轨迹与关键帧，
并能改参数重跑。

关键判断：**这不是「写个界面」的任务，而是一次「给流水线加观测层」的重构 + 一个 Qt 外壳。**
界面本身大约占工作量 40%，观测层与线程/播放语义占 60%。如果直接照着设计稿摆控件，
会在第 3 天撞上「System 什么都不往外给」这堵墙。

---

## 2. 环境与构建（新会话必须照抄，别自己找路径）

### 2.1 工作目录

```
E:\forwork\FishBot\SFC-SLAM_v2          # 仓库根（当前工作目录）
E:\forwork\FishBot\SFC-SLAM_v2_wibe_viewer\UI示意图.svg      # 主界面设计稿
E:\forwork\FishBot\SFC-SLAM_v2_wibe_viewer\参数子界面.svg    # 两个 Modal 设计稿
```

设计稿在仓库**外面**。开工第一步把两张 SVG 复制进 `docs/design/`（保留中文文件名，
写文件用 write/edit 工具，不要用 PowerShell `Set-Content`，见 §14.1）。

### 2.2 工具链（都不在 PATH 里，脚本里已硬编码）

| 项 | 值 |
| --- | --- |
| vcvars | `C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat` |
| CMake | `C:\Users\1\AppData\Local\Microsoft\WinGet\Packages\Kitware.CMake_Microsoft.Winget.Source_8wekyb3d8bbwe\cmake-4.4.4-windows-x86_64\bin` |
| Ninja | `C:\dev\tools\ninja` |
| VCPKG_ROOT | `C:\dev\vcpkg` |
| vcpkg 已装包 | `vcpkg_installed/x64-windows`（Eigen / OpenCV / yaml-cpp / spdlog / fmt / g2o / GTest） |
| **Qt** | **尚未安装**，`vcpkg_installed` 里没有任何 qt 目录 |

构建入口是 `scripts/build.ps1`（内部自己 import vcvars64、拼 PATH）：

```powershell
.\scripts\build.ps1              # 配置 + 构建 + 测试（Debug，build/msvc）
.\scripts\build.ps1 -Release     # Release，build/msvc-release
.\scripts\build.ps1 -Configure   # 只配置
.\scripts\build.ps1 -Test        # 只跑 ctest
```

现有预设（`CMakePresets.json`）：`msvc`（Debug）、`msvc-release`、`msvc-probe`。
已有产物：`build/msvc/sfc_slam_run.exe`、`sfc_evaluate.exe`、`sfc_dense_map.exe`、`sfc_tsdf_map.exe`、
若干 `sfc_probe_*.exe`、`test_*.exe`。

### 2.3 数据集

TUM `freiburg1_desk2`（路径见 `config/tum_freiburg1_desk2.yaml` 的 `DataSource.datasetPath`，
实际在 `E:\forwork\FishBot\rgbd_dataset_freiburg1_desk2\`），633 帧配对。
另有 fr2_desk / fr3 相关配置在 `config/` 与 `build/*.yaml` 里（那些是历史探针，别当正式配置用）。

**本机没有可用的 Python**（Store 占位符，退出码 9009）。所有数据处理走 Node + PowerShell，
出图走 `tools/figures/`（JS 备数据 → `render_*.ps1` 用 System.Drawing 画 PNG）。
Qt 工具不依赖这条链，但**不要**顺手引入 Python 依赖。

### 2.4 Git 实况（重要：工作区是脏的）

```
分支 main，最新提交 ac63eab feat(mapping): 建点深度取样可配…默认关
标签最新 v0.4-round4
```

**未提交改动（别人的在制工作，绝对不要动）：**

```
 M CMakeLists.txt
 M src/io/settings.cpp / settings.h
 M src/system/module_configs.cpp / module_configs.h / system.cpp / system_frame.cpp / system_impl.h
 M src/tracking/tracker.cpp / tracker.h
?? scripts/probe_depth_fold.sh
?? src/mapping/depth_fold.cpp / depth_fold.h
?? test/test_mapping_depth_fold.cpp
```

`CMakeLists.txt` 已被改过（`sfc_io`/`sfc_mapping` 里加了 `depth_fold` 相关源文件）。
你要加 viewer 目标时**只做加法**，不要重排现有 target 顺序、不要重写文件头。

---

## 3. 设计稿的完整规格（我看过 SVG，这里把每个数字都抄下来了）

两个文件的画布尺寸：主界面 **1600×940**，参数子界面 **1600×940**（两个 Modal 叠在同一画布上）。

### 3.1 配色（照抄，别自己调）

| 语义 | 色值 |
| --- | --- |
| 画布底 | `#F5F1E8` |
| 面板底 | `#FCFAF4` |
| 工具栏 / 状态栏底 | `#FAF6ED` |
| 描边 | `#E6E0D2`；虚线分隔用 `#E6E0D2` + `dasharray 4,4` |
| 主文字 | `#3B3A35` |
| 次要文字 | `#8C877A` |
| 更淡 / 禁用文字 | `#9A9486`、`#B5AFA1` |
| 品牌绿（主按钮、toggle 开、进度填充、品牌圆点） | `#A8D8B9` |
| 浅绿（次按钮底、选中项描边氛围） | `#C6E9D3`、`#D7EDDF` |
| 绿底上的文字 | `#2F5D45` / `#2C5D44` |
| 徽章底（可用 / TRACKING） | `#C8E6D2` |
| 强调红（估计轨迹、当前位姿视锥、部分特征点） | `#E0605F`，深一档 `#C44D4C` |
| 强调青绿（3D 点云、部分特征点） | `#79B5A4` |
| 强调蓝（部分特征点、匹配线） | `#5B8DB8`；匹配线实际用 `#9BB8D6` |
| 琥珀（内存条、检查中进度条） | `#F5C452`；警告文字 `#B57B14`；警告底 `#FDE6B4` |
| 凹槽 / 分段控件底 | `#EFEAE0` |
| 视频占位底 | `#E7E3D8`；3D 画布底 `#F8F5EE` |
| 参考轨迹 / 网格 | `#B9B3A6`（6,4 虚线）、`#E6E0D2`（网格） |

字体：`'PingFang SC','Microsoft YaHei',Helvetica Neue,Arial`。
字号：面板标题 15–18px/600，正文 13px，小字 11–12px，数值 13px/500。
圆角：面板 14，按钮 8–10，pill/toggle 17 或 13，输入框 6。
阴影：`feDropShadow dy=4 stdDeviation=8 flood-opacity=0.04`（主面板，非常淡）。

### 3.2 主界面布局

```
┌──────────────────────────────────────────────────────────────────────┐ 1600×940
│ 工具栏 h=64：圆点+标题 | [数据集模式|视频模式] | 5 个 pill toggle | [打开数据集] [⏸ 暂停]
├───────────────────────────────────┬──────────────────────────────────┤
│ 左侧主图像区                      │ 运行状态与资源监控                │
│ x16 y80 w1080 h802                │ x1112 y80 w472 h320               │
│  └ 视频画面 x32 y96 w1048 h700     ├──────────────────────────────────┤
│  └ 左上叠层 "Cam0: 752x480 @ 20Hz" │ 实时建图与轨迹                    │
│  └ 播放控制器 y812                 │ x1112 y416 w472 h466              │
├───────────────────────────────────┴──────────────────────────────────┤
│ 状态栏 h=41：绿点+就绪文案 | 快捷键提示 | 版本号                       │
└──────────────────────────────────────────────────────────────────────┘
```

**工具栏**
- 左：`circle r=15 #A8D8B9` + 深绿播放三角 + 标题 `VSLAM Viewer` 17px/600。
- 分段控件（x≈200）：外框 180×32 r8 `#EFEAE0`，选中段 84×24 r6 `#FCFAF4` 带淡阴影，
  文字 13px/600 深绿；「数据集模式」选中，「视频模式」未选中（见 §9）。
- 5 个 pill toggle（x≈420 起，86–96×34 r17）：
  **特征点 / 3D点云 / 实时轨迹** = 开（`#A8D8B9` 底、白圆点、深绿 600 字）；
  **关键帧 / 匹配线** = 关（`#EFEAE0` 底、`#DDD6C7` 描边、`#C2BCAD` 圆点、`#9A9486` 字）。
- 右：「打开数据集」140×36 r10 实绿；「⏸ 暂停」100×36 r10 浅绿底 + 绿描边。

**主图像区**（自绘，见 §8）
- 视频帧按 `Qt::KeepAspectRatio` 居中；尺寸未缩放到满宽时左右留 `#E7E3D8`。
- 左上角半透明黑 30% 叠层 240×32 r6，白字 `Cam0: {w}x{h} @ {fps}Hz`。
- 特征点：直径 5–10px 圆，颜色在红/青绿/蓝之间按 `mapPointId % 3` 循环。
- 匹配线：`#9BB8D6`、`width 1.5`、`opacity 0.6`，连「参考帧点 → 当前帧点」。
- 播放控制器（画面下方 y=812，x=32 起）：
  `⏮ 上一帧` 72×32 r6 白底描边 → `⏸/▶` 72×32 r6 绿底 → `下一帧 ⏭` 同白底 →
  时间 `00:12.847` → 进度条 580×6 r3（轨道 `#E6E0D2`、已播 `#A8D8B9`、拖柄 r9 白底绿描边）→
  右字 `共 3000 帧 · 21.400 s`（本数据集实为 633 帧，数值实时算）。

**运行状态与资源监控**（右上，4×16 绿竖条 + 标题）
两列 label(灰)/value(深)：

| 左列 | 右列 |
| --- | --- |
| 当前数据集 | 实时帧率 |
| 跟踪状态（徽章 80×22 r11） | 单帧耗时 |
| 提取特征点 | 3D地图点 |
| 有效内点 | |

下方虚线上两条进度条（各 160×8 r4，右字 13px）：`CPU 占用`（绿填充）、`内存占用`（琥珀填充）。

**实时建图与轨迹**（右下）
- 图例三行：`#B9B3A6` 6,4 虚线 = 官方参考轨迹；`#E0605F` width 3 = 估计轨迹；`#79B5A4` 圆点 = 3D 地图点。
- 3D 画布 `x=1132 y=500 w=432 h=362` r8 底 `#F8F5EE`，网格 `#E6E0D2`。
- 点云点半径 2–5px，opacity 0.6/0.8/0.9 按远近分三档。
- 当前相机位姿 = 渐变三角视锥（`#E0605F` 0.9→0.1 线性渐变、描边 `#C44D4C`）+ 两条虚线轴（红 x、绿 y）。

**状态栏**（h=41）：绿点 + `系统就绪 · 已加载 <数据集名> · 正在渲染`；
中部键帽样式的快捷键提示（`#EFEAE0` 底 + `#D1CCBD` 边 + r4，内含 11px `#8C877A` 字）：
`Space` 播放/暂停、`←` `→` 逐帧微调；右端 `VSLAM Viewer v2.1`（版本号改成项目实际版本 0.1.0 + 自增构建号）。

### 3.3 参数子界面（Modal A「参数调整」`x=180 y=90 w=720 h=760` r16）

遮罩：`#2B2A26` 40% 全屏。

- 头部 h=64：绿竖条 + 标题 18px/600 + 右上 ⌀24 关闭圆钮。
- Tab 行 y=80：选中 pill 100×32 r16 绿底深绿字；未选中为纯文字灰：**相机内参 / 特征提取 / 跟踪与匹配 / 后端优化**；y=126 分隔线。
- 表单两列：label 13px/500，输入框 200×32 r6（底 `#FAF6ED`、边 `#D1CCBD`），值 13px。
  - 行1 `焦距 fx` / `焦距 fy`
  - 行2 `光心 cx` / `光心 cy`
  - 行3 `畸变参数 (k1,k2,p1,p2)` 单框 440×32，逗号分隔
  - 虚线（4,4）分隔后：`最大特征点数` / `特征提取` toggle 48×26 r13；
    `特征匹配阈值` 滑块 460×6 r3 + r9 拖柄，右值；`RANSAC 误差阈值` / `回环检测` toggle
- 底部 y=680 分隔线，y=696 按钮 h=40 r8：`恢复默认` 100 白底描边 | 右侧 `取消` 100 白底 + `保存并应用` 100 绿底深绿字。

**字段 → YAML 键的对应关系（必须按这张表实现，不要自己发明键名）**

| UI 字段 | YAML 键 | 现状值（fr1_desk2） |
| --- | --- | --- |
| 焦距 fx / fy | `Camera.fx` / `Camera.fy` | 525.0 / 525.0 |
| 光心 cx / cy | `Camera.cx` / `Camera.cy` | 319.5 / 239.5 |
| 畸变 k1,k2,p1,p2 | `Camera.k1` `k2` `p1` `p2`（另有 `k3`） | 全 0 |
| （只读显示） | `Camera.width` / `height` / `depthScale` / `depthMin` / `depthMax` / `fps` | 640/480/5000/0.1/10/30 |
| 最大特征点数 | `ORBExtractor.nFeatures` | 1000 |
| 特征提取（开关） | **无对应键** | 见下 |
| 特征匹配阈值 | `FeatureMatcher.nnRatio` | 0.7 |
| RANSAC 误差阈值 | `FeatureMatcher.ransacThreshold` | 3.0 |
| 回环检测（开关） | `LoopClosure.enabled`（键名以 `src/io/settings.cpp` 为准） | 关 |
| 特征提取补充项 | `ORBExtractor.nLevels/scaleFactor/iniThFAST/minThFAST/relaxedFAST/gridCellSize` | 8/1.2/20/7/12/32 |
| 跟踪与匹配 tab | `Tracking.minInliers/pnpReprojectionError/pnpIterations/pnpConfidence/motionModelWindow/matchSearchRadius/matchRatioTest/minFramesBetweenKeyFrames/maxFramesBetweenKeyFrames/keyFrameMaxTrackedRatio/keyFrameMinInlierRatio/keyFrameEmergencyTrackedRatio/keyFrameMinInlierCount/keyFrameMinParallaxDeg/localMapKeyFrames/motionPrior*` | 见 `config/tum_freiburg1_desk2.yaml` |
| 后端优化 tab | `Optimization.*`、`LoopClosure.*`、`LocalMapping.*` | 键名以 `src/io/settings.cpp` 为准 |

「特征提取」toggle 在配置里**没有等价开关**——`OrbExtractor` 总会被调用。
v1 的诚实做法：**置灰**，tooltip 写「当前流水线无此开关（特征提取始终开启）」。
不要去改 `nFeatures=0` 来"实现"它，那会触发配置校验失败。

### 3.4 参数子界面（Modal B「选择数据集」`x=960 y=160 w=600 h=620` r16）

- 头部：标题 + 右上 `+ 添加新数据集` 132×28 r14 浅绿描边。
- 说明文字 13px 灰：「程序启动时会自动校验列表中的数据。校验通过的数据集将一直保留在列表中供选择。」
- 列表项 552×96 r10：单选圆点 + 名称 14px/600 + `路径: …` + `类型: …`，
  右上状态徽章 68×24 r12：
  - `可用` → `#C8E6D2` / `#2C5D44`
  - `正在检查...` → `#FDE6B4` / `#B57B14`，下方 128×4 进度条（`#E6E0D2` + `#F5C452`）
  - `不可用` → `#EFEAE0` / `#9A9486`，下方 `重新检查` 68×24 r12 白底描边
  - 选中项额外 1.5px 绿描边；不可用项整行文字降为 `#9A9486`。
- 底部 `确认选择` 104×36 r8 绿底。

设计稿里的四个示例项（EuRoC MH_01、TUM VI Room 1、KITTI 00、自定义录制）只是**示意**。
本项目只有 TUM RGB-D reader，EuRoC（双目+IMU）/ KITTI（双目）/ 自定义录制**读不了**，
所以真实列表要如实显示 `不可用 · 缺少对应 reader`，README 写清楚「v1 仅支持 TUM RGB-D」。

---

## 4. 现有代码能给 UI 什么（已核实，不是推测）

### 4.1 `sfc_slam::system::System`（`src/system/system.h`）

```cpp
explicit System(std::string settingsPath);                                   // :98
explicit System(io::Settings settings, SystemDependencies dependencies = {}); // :106
~System();  // 析构里会 shutdown
System(const System&) = delete;

[[nodiscard]] const io::Settings& settings() const;      // :114
[[nodiscard]] FrameReport trackRgbd(const io::Frame& frame); // :123 —— 逐帧驱动入口
bool trackNext();                                        // :131 —— 内部自取一帧再 trackRgbd
void shutdown();                                          // :136 —— 全局 BA + 写轨迹
```

`FrameReport`（`system.h`）只有三个字段：

```cpp
struct FrameReport {
  FrameStatus status = FrameStatus::kIdle;
  std::size_t inlierCount = 0;
  std::string message = "";
};
```

`FrameStatus`（`system.h:47` 起）：
`kIdle / kInitialized / kTracked / kKeyFrameInserted / kTrackFailed / kInitializationFailed / kLost`。

**这就是全部对外观测面。** 三个致命缺口：

1. **没有 `map()` 访问器**（已 grep 确认 `system.h` 里不存在 `Map&` / `map()`）。UI 拿不到地图、关键帧、位姿。
2. **没有匹配线信息**。`TrackResult`（`tracking/tracker.h`）里有内点/对应关系，但它在
   `System::Impl::afterTracking(frame, features, result)`（`src/system/system_frame.cpp:186/190`）里就被消费掉了，没有外泄。
3. **没有逐帧耗时**。`StageTimings`（`src/system/stage_timings.h`）是**整轮累加**（io/extract/line/track/fuse/triangulate/ba/cull/loop + frames/keyFrames），只在 `logSummary()` 打印一次，不逐帧。

所以 §5 的观测层不是"优化"，是**前置条件**。

### 4.2 数据侧（可以直接用）

| 类型 | 位置 | 说明 |
| --- | --- | --- |
| `io::Frame` | `src/io/frame.h:25` | `{ double timestamp; cv::Mat color /*CV_8UC3 BGR*/; cv::Mat depthMeters /*CV_32FC1 米*/; bool empty() }` |
| `io::convertDepthToMeters` | `src/io/frame.h:60` | `(rawDepth, depthScale, depthMin, depthMax, scaleCorrection=1.0) -> cv::Mat`，16U/16S/8U 除 scale，32F 视为已是米 |
| `io::FrameSource` | `src/io/frame_source.h:99` | 只有 `next() / isDone() / size() / name()` —— **没有 seek，也没有 rewind** |
| `io::TumRgbdSource` | `src/io/frame_source.h:148` | 一次性顺序消费 |
| `io::writeTrajectoryFile` | `src/io/trajectory_writer.h:71` | `(path, vector<TrajectorySample>) -> size_t` |
| `io::parseTrajectoryFile` | `src/io/trajectory_writer.h:83` | `-> variant<vector<TrajectorySample>, TrajectoryErrors>` |
| `TrajectorySample` | `src/io/trajectory_writer.h:30` | `{ double timestamp; utils::Mat4 pose; }`（TUM 八列语义） |
| `io::Settings` | `src/io/settings.h:575` | 值对象，含 `orbExtractor` / `featureMatcher` / 各段配置；**构造后无 setter** |
| `camera::Camera` | `src/camera/camera.h` | `intrinsics()`、`project(Point3)->optional<Pixel>`、`unproject(Pixel)->optional<Point3>`、静态 `rawDepthToMeters` |
| `map::Map` | `src/map/map.h` | `keyFrameCount()` `mapPointCount()` `keyFrame(id)` `mapPoint(id)` `keyFrames()` `mapPoints()` `covisibility()` `bestCovisibilityKeyFrames()` `revision()`。**无锁、非线程安全** |
| `tracking::TrackingState` | `src/tracking/tracking_session.h` | 只有 `kTracking` / `kLost` 两态 |

`TrackingState` 只有两态，而设计稿的徽章需要区分 `INITIALIZING / TRACKING / LOST / RELOCALIZING`。
映射写在 §5.4，别指望库直接给出 `RELOCALIZING`——库内部有重定位（`relocalizer`），但状态机上不体现。

### 4.3 已有离线产物（可以当"回放模式"的素材，但不是主线）

`results/` 里有 `dense_fr1_new.ply`（27 MB 彩色点云）、`dense_fr1_new.csv`（14 MB 抽样）、
`dense_fr1_viewer.html`（7 MB 自包含三维视图）、大量 `*_traj.txt`（TUM 八列）、
`fig_*.png`。`tools/figures/` 是 Node + PowerShell 的出图链。
这些东西证明**点云与轨迹的渲染规格已经存在**，viewer 的三维视图可以照着 `make_pointcloud_viewer.js`
的相机/着色逻辑抄一遍，省一轮调参。

踩坑：仓库根有个 10 MB 的 `debug.txt`，是历史残留日志，**不要读它、不要 grep 它**。

---

## 5. 必须先做的观测层（本次改动的核心）

### 5.1 设计目标

- **纯加法**：不新建流水线、不复制算法、不改变任何现有行为；关掉观测时性能回到基线。
- **只在一个线程采集**：观测在 SLAM 线程上采集完再交给 UI，UI 线程**永远不碰 `Map`**。
- **带背压**：SLAM 能跑到 100+ FPS，UI 只有 60 FPS，绝不能因为 UI 卡住而反压 SLAM。
- **可单测**：观测结构体与增量逻辑不依赖 Qt，能用 GoogleTest 直接测。

### 5.2 新增文件

```
src/system/system_observation.h     # 纯数据结构 + SystemObserver 接口（不产生目标文件也无妨）
src/system/system_observation.cpp   # 观测装配：从 Map 算增量、从 TrackResult 取匹配
test/test_system_observation.cpp    # 单测
```

### 5.3 结构体（照这个落，字段够 UI 用且不多余）

```cpp
namespace sfc_slam::system {

/// 当前帧检测到的特征点，以及在参考帧上的对应位置（画匹配线用）。
struct FeatureObservation {
  float u = 0.0f, v = 0.0f;                 ///< 当前帧像素坐标
  float refU = 0.0f, refV = 0.0f;           ///< 参考帧像素坐标；hasMatch=false 时无意义
  bool hasMatch = false;                    ///< 本帧是否找到对应
  bool isInlier = false;                    ///< 是否通过 PnP RANSAC 判为内点
  std::uint64_t mapPointId = 0;             ///< 0 = 未关联到地图点
};

/// 本帧新增的关键帧（已含位姿与 id）。
struct KeyFrameObservation {
  std::uint64_t id = 0;
  utils::Mat4 poseWorldToCamera = utils::identityTransform();
};

/// 本帧新增的地图点（世界坐标）。
struct MapPointObservation {
  std::uint64_t id = 0;
  Eigen::Vector3f positionWorld = Eigen::Vector3f::Zero();
};

/// 一帧的完整观测。SLAM 线程构造、UI 线程只读。
struct FrameObservation {
  std::uint64_t frameIndex = 0;             ///< 从 0 开始的帧序号（viewer 计数）
  double timestamp = 0.0;
  FrameStatus status = FrameStatus::kIdle;
  std::string message;                      ///< 直接来自 FrameReport

  int imageWidth = 0, imageHeight = 0;      ///< 实际帧尺寸（设计稿 752x480 只是示意）

  std::size_t detectedFeatures = 0;         ///< 本帧检测到的特征总数
  std::size_t inlierCount = 0;              ///< = FrameReport::inlierCount
  double frameMillis = 0.0;                 ///< 本帧 wall time（steady_clock）

  bool hasPose = false;
  utils::Mat4 poseWorldToCamera = utils::identityTransform();  ///< 当前位姿（无位姿时忽略）

  std::vector<FeatureObservation> features;      ///< 画 2D 特征点 + 匹配线
  std::vector<KeyFrameObservation> newKeyFrames; ///< 增量：本帧新插入的关键帧
  std::vector<MapPointObservation> newMapPoints; ///< 增量：本帧新三角化的点

  std::size_t mapKeyFramesTotal = 0;             ///< 全量计数（右侧面板显示）
  std::size_t mapPointsTotal = 0;
  std::uint64_t mapRevision = 0;                 ///< Map::revision()，UI 用来判"地图变了"
  bool relocalizing = false;                     ///< 本帧走了重定位分支
};

/// 观测回调。实现者必须假定 onFrame 在 SLAM 线程被调用。
class SystemObserver {
 public:
  virtual ~SystemObserver() = default;
  virtual void onFrame(const FrameObservation& observation) = 0;
};

}  // namespace sfc_slam::system
```

`System` 新增一行公开接口（默认空指针 = 不采集，零开销）：

```cpp
void setObserver(SystemObserver* observer);   ///< 传 nullptr 关闭观测
```

### 5.4 采集点与字段来源

| 字段 | 从哪来 |
| --- | --- |
| `status` / `inlierCount` / `message` | `FrameReport`，`trackRgbd` 拿到就有 |
| `features[].{u,v,refU,refV,hasMatch}` | `TrackResult` 的匹配结果（在 `system_frame.cpp` 的 `afterTracking` 里可见，`tracker.h` 有对应结构） |
| `features[].isInlier` | `TrackResult` 的内点标记（`matchedPointIds` / 内点索引集合） |
| `features[].mapPointId` | 同上 |
| `newKeyFrames` | `Map::keyFrames()` 全量 + **id 水位线**算增量（id 单调递增，比插桩 mapping 更稳） |
| `newMapPoints` | `Map::mapPoints()` 全量 + id 水位线 |
| `mapKeyFramesTotal` / `mapPointsTotal` | `Map::keyFrameCount()` / `mapPointCount()` |
| `mapRevision` | `Map::revision()` |
| `frameIndex` / `timestamp` / `frameMillis` | System 侧计数器 + `steady_clock` |
| `imageWidth/Height` | `frame.color.cols/rows` |

**为什么用 id 水位线而不是在 `local_mapper` 里插桩**：插桩要改 4 个文件、加状态、破坏局部建图的
纯函数性；而 `Map` 的 id 单调递增，用「上次见到的最大 id」做增量只需要在观测装配处留一个 `uint64_t`。
代价是每帧遍历一次 `mapPoints()`（15k 量级，几微秒），可忽略。

### 5.5 线程安全的三条硬要求（会踩）

1. **`Map` 无锁**（`src/map/map.h` 只有 `touch()/revision()`，没有 mutex）。
   UI 线程读 `Map` = 与跟踪线程竞争，必崩或读到撕裂位姿。
   → 观测装配**只能**在 SLAM 线程做，UI 只读 `FrameObservation` 的副本。
2. **异步局部 BA 线程**（`mapping/async_local_ba.h`，`System::Impl` 持有 `asyncBa`）。
   `shutdown()` 里才 `applyReady()/stop()`。采集点必须确认「后台线程只写自己的缓冲区、
   由 SLAM 线程 `applyReady()` 写回地图」，即采集要放在 `applyReady()` **之后**。
   这一条**要在 T1 里读 `async_local_ba.cpp` 确认并写进注释**——如果后台线程直接改
   `KeyFrame` 位姿，就得在采集时加锁或只读 `applyReady()` 之后的快照。
3. **`System` 不可复制**，`reset` 只能靠重建对象（见 §10）。

### 5.6 观测层单测（`test/test_system_observation.cpp`）

照现有 system 测试的写法：注入合成帧源 + 假提取器（`SystemDependencies` 支持注入帧源/提取器/优化器，
参考 `test/test_system_wiring.cpp`），然后断言：

- 无 observer 时行为与基线完全一致（`FrameReport` 序列逐帧相等）；
- 挂上 observer 后，`frameIndex` 从 0 连续递增，`timestamp` 非降；
- `status == kKeyFrameInserted` 的帧，`newKeyFrames` 非空；`status == kTracked` 的帧，`newKeyFrames` 为空；
- `mapPointsTotal` 单调不减；`newMapPoints` 的 id 全局不重复；
- 每个 `FeatureObservation.isInlier == true` 的个数等于 `inlierCount`（这是最容易写错的一条）；
- 关闭观测（`setObserver(nullptr)`）后 `onFrame` 不再被调用。

---

## 6. 视频画面与播放语义（最容易做错的一块）

### 6.1 帧源：`FrameSource` 没有 seek

`io::FrameSource` 只有 `next()`。要「上一帧 / 下一帧 / 拖进度条」就必须能随机访问，两条路：

**推荐：在 `io` 里抽 `TumDataset`（可随机访问的目录索引）**

```cpp
namespace sfc_slam::io {
struct TumFrameEntry { std::string colorPath, depthPath; double timestamp; };

/// TUM RGB-D 目录的随机访问索引：扫一次 rgb.txt/depth.txt/associations.txt，
/// 之后按索引取帧。TumRgbdSource 变成它的顺序薄包装，viewer 用它随机访问。
class TumDataset {
 public:
  static std::variant<TumDataset, FrameSourceError> open(const std::string& datasetDir);
  [[nodiscard]] std::size_t size() const;
  [[nodiscard]] std::optional<Frame> frameAt(std::size_t index) const;
  [[nodiscard]] double timestampAt(std::size_t index) const;
};
}
```

好处：解析逻辑只有一份（`TumRgbdSource` 已有 associations 解析），加单测，
`FrameSource` 接口不动（不破坏 ADR-0002 的可替换性）。

**不推荐**：在 viewer 里自己写一套 rgb.txt 解析——两份实现迟早对不上（一个用
associations、一个用时间戳最近邻，跑出来的帧配对不一样）。

### 6.2 由谁驱动 SLAM

viewer 自己持有 `TumDataset` 与 `System`，**逐帧调 `System::trackRgbd(frame)`**，
**不要**用 `trackNext()`：

- `trackNext()` 内部才 `ensureFrameSource()`（`src/system/system.cpp:180`），
  也就是只要不调它，`System` 就不会自己去开文件、也不会抢占帧序；
- `trackRgbd` 是 `[[nodiscard]]`，直接吃 `io::Frame`，帧源完全由 viewer 掌握。

构造 `System` 时把 `SystemDependencies.frameSource` 留空（`{}` 默认），别注入。

### 6.3 三种「往回走」的语义（必须区分，不要混）

| 操作 | 语义 | 实现 |
| --- | --- | --- |
| **暂停** | SLAM 状态留在原地，不再喂帧 | 原子 `paused` 标志；worker 循环里等条件变量 |
| **上一帧 / 拖到更早** | SLAM **不能回滚**。v1 只回放**观测缓存** | 缓存最近 N 帧 `FrameObservation`（`maxCachedFrames`，默认 600，可配）+ 缓存对应图像帧（按 stride 抽帧省内存）。UI 进入「回放中（SLAM 已暂停）」状态，顶部显示明确标识，此时所有 toggle 只影响渲染 |
| **从头重跑到第 N 帧** | 重建 `System` + 快进 | 显式按钮「重放到此帧」，重建对象后从 0 跑到 N（可「静默快进」不渲染），UI 提示「将重建会话并重跑 N 帧」 |

**绝对不要**把「拖回去」伪装成无损操作——`System` 的位姿历史、参考关键帧、失败计数都不可逆。
用户拖回去看到的是「历史观测的重放」，不是「SLAM 回到过去」。状态栏文案要把这件事说出来。

### 6.4 播放速度

两个模式（配合工具栏左侧的分段控件语义）：

- **实时**：按 `timestamp` 差值与数据集 fps 节流（`fps` 来自 `Camera.fps`，fr1 为 30）。
- **极速**：不节流，跑完即停（调试吞吐、找 LOST 帧用）。

默认「实时」。两种模式都要显示实际 FPS（右侧面板 `实时帧率`），且**鼠标悬停显示
「跟踪帧率 / 渲染帧率」两个数**——两者不等是正常的（UI 会合并掉中间帧，见 §7）。

### 6.5 视频模式（工具栏那个 Tab）

项目只有 RGB-D 跟踪，没有「单目视频无深度」这条通道。v1 的处理：

- 「视频模式」按钮**禁用 + tooltip**「当前仅支持 RGB-D 数据集（需要深度图）」；
- 若后期要做，正确做法是「只播放图像、不跑 SLAM」的预览模式，不是把视频喂给 `trackRgbd`。

设计稿里它画成可用状态，那是通用播放器的惯性；按项目实际能力降级，别硬造。

---

## 7. 线程与背压模型

```
┌──────────── UI 线程 (Qt 事件循环) ────────────┐
│  QTimer(16ms) → 从 SnapshotSlot 取最新一帧    │
│  只做绘制；不做 cv::imread、不碰 Map          │
└───────────────▲───────────────────────────────┘
                │ mutex 保护的单槽（覆盖语义，天然合并）
┌───────────────┴───────────────────────────────┐
│  SlamWorker 线程                              │
│  loop: 取帧 → trackRgbd → 装配 FrameObservation│
│        → SnapshotSlot.put()  ← 永不阻塞       │
│  暂停/步进/重跑命令走 command queue            │
└───────────────────────────────────────────────┘
```

具体约定：

- **单槽覆盖**：`SnapshotSlot { std::mutex m; std::shared_ptr<const FrameObservation> latest; std::uint64_t version; }`。
  worker 每帧 `put()`（覆盖旧值，加 `frameDroppedCount`），UI 按 `version` 判断有没有新东西。
  **不要用无界队列**——SLAM 100+ FPS、渲染 60 FPS，队列会无限涨。
- **图像也走单槽**：`cv::Mat color` 拷贝一份（约 640×480×3 = 0.9 MB），或转 `QImage` 后放槽。
  注意 `cv::Mat` 引用计数跨线程共享是安全的（原子引用计数），但**不要**在 UI 线程做 `cvtColor`
  的重活——在 worker 线程转成 `QImage::Format_BGR888` 更省事，且 Qt 6 支持该格式直接绘制。
- **命令走队列**：`pause / resume / stepForward / replayTo(index) / reopen(settingsPath)`，
  用 `QMutex + QWaitCondition` 或 `QMetaObject::invokeMethod` 投递；worker 每帧检查一次。
- **`System` 的创建与销毁都在 worker 线程**（`shutdown()` 会跑全局 BA，可能几秒；
  在 UI 线程跑会冻结界面）。销毁前必须停下 worker 并等 join。
- **UI 关闭时**：先 `pause` → worker 退出循环 → `System::~System()`（内部 `shutdown()` 写轨迹）
  → join → 再销毁窗口。别在 `closeEvent` 里同步等几秒还画着进度框，容易看起来假死（给个"正在收尾"遮罩）。

---

## 8. 渲染实现选型（有明确推荐，别纠结）

| 区域 | 推荐 | 理由 |
| --- | --- | --- |
| 主图像 + 特征点 + 匹配线 | `QWidget` + `QPainter`（自绘） | 一次 drawImage + N 条 line，最省事；`QPainter::drawPoints` 批量画点很快。**不要**用 `QLabel` 贴图再叠加子控件 |
| 右侧 3D 轨迹/点云 | `QOpenGLWidget` + `GL_POINTS`/`GL_LINES`，配 `QMatrix4x4` 手写 MVP | Qt3D 已半废弃；QQuick3D 要拉 QML 栈；点云 15k 点用 OpenGL 点精灵足够。抄 `tools/figures/make_pointcloud_viewer.js` 的相机与配色逻辑 |
| 参数表单 | `QDialog` + `QTabWidget`（自绘 tab 样式）+ `QFormLayout` | 设计稿的 pill tab 用 QSS 就能做出 90% 效果 |
| 数据集列表 | `QListWidget` + `setItemWidget` 自定义行 | 行高 96、状态徽章 + 进度条都要塞进去，用 delegate 更好但更费时，v1 用 itemWidget |
| 资源监控（CPU/内存） | Windows API：`GetProcessTimes` + `GetProcessMemoryInfo`（`psapi.h`） | 显示的是**本进程**占用，不是系统总占用。设计稿写 `CPU 45%`，按「占单核百分比」算，别按全机百分比（会显得永远很低） |

QSS 落地要点：面板圆角 14 要用 `QFrame#Panel { border-radius:14px; }` + 单独 1px 描边；
设计稿的淡阴影用 `QGraphicsDropShadowEffect`（注意：**带阴影效果的控件不能用 OpenGL 子控件**，
`QOpenGLWidget` 放在带 `QGraphicsEffect` 的父级里会渲染异常——把阴影只加在纯 QWidget 面板上）。

---

## 9. 参数对话框的落地口径（第 3.3 节那张表的执行方式）

硬事实：`io::Settings` 是**值对象，构造后没有 setter**；`System` 在构造时把配置分发给各模块并
固化（`System::Impl` 持有 `settings` 副本）。所以**运行期无法热改 SLAM 参数**。

因此「保存并应用」的正确语义是：

1. 校验输入（复用 `io` 的校验逻辑，`src/io/settings.cpp` 里每个 Config 都有 `validate`，
   错误信息格式是带 `field` 的 `SettingsError`——直接把 `field`+`message` 显示在对应输入框下方）；
2. 备份原 YAML 到 `config/<name>.bak.<时间戳>`；
3. **文本级定点替换**写回（保留注释）。⚠️ 不能用 yaml-cpp 序列化整棵树——它会丢掉
   `config/tum_freiburg1_desk2.yaml` 里那些宝贵的行内注释（比如 `matchRatioTest: 0.90  # 0.75 在 desk2 第 167 帧…`），
   这些注释是项目知识。写回失败（解析不到键）就报错不改文件；
4. 弹确认框：「应用后将从第 N 帧重建会话并重跑」，用户确认后：worker 停 → 销毁 `System`
   → 用新配置重建 → `replayTo(N)`。

**绝不热改的白名单**：`Camera.*`、`ORBExtractor.*`、`FeatureMatcher.*`、`Tracking.*`、
`LocalMapping.*`、`LoopClosure.*`、`Optimization.*` —— 一律走重建。
**可以即时生效的**：渲染开关（特征点/点云/轨迹/关键帧/匹配线）、播放速度、点云最大点数、
缓存帧数、配色/字号。这两类在代码里要分开放（`RenderOptions` vs `Settings`），别混在一个结构里。

「恢复默认」= 从 `config/` 里选一份基准配置读值（如 `config/tum_freiburg1_desk2.yaml`），
**不是**硬编码常量——硬编码迟早与 Settings 的默认值漂移。

---

## 10. 数据集列表与校验（纯逻辑，可单测，先写这个）

```
src/viewer/dataset_registry.h / .cpp     # 不依赖 Qt：扫描 + 校验 + 持久化
test/test_viewer_dataset_registry.cpp
```

```cpp
namespace sfc_slam::viewer {

enum class DatasetStatus { kAvailable, kChecking, kUnavailable };

struct DatasetEntry {
  std::string name;
  std::string path;
  std::string type;        ///< "TUM RGB-D" / "EuRoC (无 reader)" / ...
  DatasetStatus status = DatasetStatus::kChecking;
  std::string message;     ///< 不可用原因，直接显示在行上
  int framePairCount = 0;  ///< 关联成功的帧对数
};

/// TUM RGB-D 目录校验（只读、无副作用）：
/// 1) 目录存在；2) rgb.txt / depth.txt 存在且可解析；
/// 3) groundtruth.txt 缺失 -> kAvailable 但 message="缺失 ground_truth（无法算 ATE）"；
/// 4) 抽样最多 5 对，cv::imread 非空（防止路径指向空目录/坏文件）。
DatasetEntry validateTumDataset(const std::string& name, const std::string& path);

}  // namespace sfc_slam::viewer
```

- 持久化：`config/viewer_datasets.json`（`{version, entries:[{name,path,type}]}`），
  手写序列化或 yaml-cpp 都行——**别引新依赖**，项目已有 yaml-cpp。
- 启动时后台线程逐项校验，每校验完一项回传状态（`kChecking → kAvailable/kUnavailable`），
  进度条只是装饰（校验很快，别做假动画）。
- 「可用」的项目才允许「确认选择」；「不可用」项禁用单选，但保留在列表里 + 「重新检查」。
- 设计稿的四个示例中，EuRoC / KITTI / 自定义录制在本项目**没有 reader**，如实标 `不可用 · 缺少 reader`。

---

## 11. 文件落位与构建接入

### 11.1 目录（遵守 CODE-RULES R-001/R-002）

```
src/viewer/
  viewer_main.cpp            # main()：QApplication + MainWindow（≤60 行，只做装配）
  main_window.h/.cpp         # 布局、状态栏、快捷键、菜单
  image_canvas.h/.cpp        # 视频帧 + 特征点 + 匹配线（QWidget 自绘）
  map_canvas.h/.cpp          # 3D 点云 + 轨迹 + 视锥（QOpenGLWidget）
  monitor_panel.h/.cpp       # 右上状态与资源监控
  playback_bar.h/.cpp        # 播放控制器（按钮 + 滑块 + 时间）
  param_dialog.h/.cpp        # Modal A
  dataset_dialog.h/.cpp      # Modal B
  style_sheet.cpp            # 一份 QSS 常量（§3.1 的色值集中在这里）
  theme.h                    # 颜色/间距/圆角常量的唯一来源
  slam_worker.h/.cpp         # QThread 承载 System，命令队列 + SnapshotSlot
  observation_slot.h         # SnapshotSlot（mutex + 单槽 + version）
  log_sink.h/.cpp            # spdlog sink -> Qt 信号（日志面板）
  dataset_registry.h/.cpp    # 纯逻辑，无 Qt
  yaml_patch.h/.cpp          # 文本级 YAML 定点替换（保留注释）
test/
  test_viewer_dataset_registry.cpp
  test_viewer_yaml_patch.cpp
  test_viewer_observation_slot.cpp     # 单槽覆盖/版本号/丢弃计数（无 Qt，纯逻辑）
```

`theme.h` 是唯一允许出现魔法色值的地方；其余文件一律 `theme::kPanel`，别散落 hex。

### 11.2 vcpkg manifest

`vcpkg.json` 目前依赖里**没有 Qt**。加 feature（默认不启用，不影响核心库构建）：

```json
"features": {
  "viewer": {
    "description": "Qt 可视化调试工具（Debug 构建不受支持，见 docs/VIEWER-HANDOFF.md §11.4）",
    "dependencies": ["qtbase"]
  }
}
```

安装：`C:\dev\vcpkg\vcpkg install --triplet x64-windows --feature-flags=manifests` 由 manifest 驱动，
或用 `-DVCPKG_MANIFEST_FEATURES=viewer` 让 CMake 配置期自动装。
**首次构建 qtbase 预期 30–60 分钟**（拉 icu / pcre2 / zlib / freetype 等），别以为是卡死；构建日志留在
`vcpkg_installed/vcpkg/buildtrees/`。

### 11.3 CMake 接入（只做加法）

```cmake
option(SFC_BUILD_VIEWER "构建 Qt 可视化调试工具" OFF)

if(SFC_BUILD_VIEWER)
  if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    message(FATAL_ERROR
      "viewer 只能在 Release 下构建：vcpkg 的 x64-windows triplet 只出 Release Qt，"
      "Debug 配置会撞 LNK2038 RuntimeLibrary mismatch。用 preset msvc-viewer。")
  endif()
  find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGLWidgets)
  add_library(sfc_viewer_core STATIC ...)   # 除 viewer_main.cpp 外的全部
  target_link_libraries(sfc_viewer_core PUBLIC sfc_system Qt6::Core Qt6::Gui Qt6::Widgets Qt6::OpenGLWidgets)
  add_executable(sfc_viewer src/viewer/viewer_main.cpp)
  target_link_libraries(sfc_viewer PRIVATE sfc_viewer_core)
  # Windows 目标需要 WIN32 子系统（不要弹出控制台）
  set_target_properties(sfc_viewer PROPERTIES WIN32_EXECUTABLE TRUE)
endif()
```

`sfc_viewer_core` 拆成静态库是为了让 `test_viewer_*` 能链接纯逻辑部分而不起 GUI。

### 11.4 构建陷阱（每条都会真的踩到）

1. **Debug + Qt = 链接失败**。vcpkg 默认 triplet `x64-windows` 只产出 Release 库；
   Debug 的 `/MDd` 与 Release Qt 的 `/MD` 触发 `LNK2038: mismatch detected for 'RuntimeLibrary'`。
   → viewer 只在 Release 构建。新增 preset `msvc-viewer`：
   ```json
   { "name": "msvc-viewer", "inherits": "msvc-release",
     "cacheVariables": { "SFC_BUILD_VIEWER": "ON", "VCPKG_MANIFEST_FEATURES": "viewer" } }
   ```
   核心库仍用 `msvc`（Debug）跑测试，两条线并行。
2. **Qt 运行时 DLL/插件**。Ninja 产物在 `build/msvc-release/`，Qt DLL 在
   `vcpkg_installed/x64-windows/bin`。第一次运行前跑一次
   `windeployqt.exe --release --no-translations build/msvc-release/sfc_viewer.exe`，
   否则报 `could not find or load the Qt platform plugin "windows"`。
   或者 CMake 里加 post-build copy `platforms/qwindows.dll` + 必要 DLL 到产物目录。
3. **`/W4` + Qt 头文件**。项目全局开了 `/W4 /external:W0`，Qt 头会刷警告。
   viewer 目标上加 `target_include_directories(... SYSTEM ...)` 或对该目标关 `/W4`→`/W3`。
4. **`/permissive-` + Qt** 一般没问题，但 `QT_NO_KEYWORDS` 别开（会破坏 `signals/slots`）。
5. **Q_OBJECT 与 Ninja**：`set(CMAKE_AUTOMOC ON)` 必须有（在 `if(SFC_BUILD_VIEWER)` 里开），
   否则 `undefined reference to vtable for Xxx`。
6. **中文源码**：文件一律 UTF-8 无 BOM；`/utf-8` 已在全局编译选项里。**不要**用 PowerShell
   `Set-Content`/`Out-File` 改含中文的文件（会把 UTF-8 转成 GBK 或加 BOM，见 §14.1）。

---

## 12. 任务队列（按顺序做，每步都有验收）

| # | 任务 | 产出 | 验收 |
| --- | --- | --- | --- |
| **T1** | 观测层（§5）：结构体 + `setObserver` + 采集装配 + 单测 | `src/system/system_observation.*`、`test/test_system_observation.cpp` | `ctest -R test_system` 全绿；无 observer 时 `FrameReport` 序列与改前逐帧相等；`isInlier` 数与 `inlierCount` 严格相等 |
| **T2** | 确认异步 BA 的写回线程（§5.5 第 2 条），在采集处写注释说明「为何不加锁」或补锁 | 注释 + 必要时一个 `applyReady()` 前的屏障 | 压测 633 帧 × 3 次，`ThreadSanitizer` 不可用（MSVC），改用「开 observer 跑满 633 帧，轨迹与关 observer 时逐字节相同」 |
| **T3** | `io::TumDataset` 随机访问索引（§6.1）+ 把 `TumRgbdSource` 改成薄包装 | `src/io/tum_dataset.*`、`test/test_tum_dataset.cpp` | `test_io` 全绿；`frameAt(i)` 与顺序 `next()` 第 i 帧 `timestamp` 完全一致 |
| **T4** | `sfc_viewer_core` 骨架：`theme.h`/QSS、`MainWindow` 布局、空面板（先不接数据） | 能空跑起来的窗口，尺寸 1600×940，五个面板位置正确 | 截图与设计稿并排比对，面板坐标误差 ≤4px；窗口可缩放（最小 1280×800） |
| **T5** | `SlamWorker` + `SnapshotSlot` + `TumDataset` 接线：能跑起来、图像在动、右侧数值在变 | 可跑完整 633 帧 | 实时 FPS 与设计稿同量级（fr1_desk2 现在约 100 FPS）；UI 不卡顿；关闭窗口能正常收尾（轨迹文件写出） |
| **T6** | `ImageCanvas`：特征点三色 + 匹配线 + 五个 toggle 生效 | 主视图完成 | 关掉「特征点」后绘制时间下降（用 `QElapsedTimer` 打点验证）；匹配线只画 `hasMatch==true` 的点 |
| **T7** | `MapCanvas`：点云 + 估计轨迹 + 参考轨迹（读 `groundtruth.txt`）+ 当前视锥 | 右下完成 | 轨迹与 `tools/figures/` 出的 `fig_result.png` 俯视图形状一致（肉眼可比）；拖拽旋转/滚轮缩放可用 |
| **T8** | 播放语义（§6.3）：暂停/单步/回放缓存/「重放到此帧」 | 播放条完成 | 拖回播放不改变 SLAM 状态（顶部有「回放中」标识）；「重放到此帧」后状态与直接跑到该帧一致（对比 `FrameReport` 序列） |
| **T9** | `ParamDialog`：读 YAML → 表单 → 校验 → 定点写回 → 重建 | Modal A 完成 | 改 `Camera.fx` 保存后，`config/*.yaml` 的**注释仍在**，只有那一行数字变了；非法值（fx=0）拦在对话框里不写盘 |
| **T10** | `DatasetDialog` + `dataset_registry`：校验、持久化、切换数据集 | Modal B 完成 | 指向空目录 → `不可用 · 缺少 rgb.txt`；`groundtruth.txt` 缺失 → `可用` 但提示缺真值；重启程序列表还在 |
| **T11** | 日志面板（spdlog sink → Qt）与状态栏快捷键 | 收尾 | 日志行数与 `results/*.log` 一致（同一个 logger）；日志中文不乱码 |

T1–T3 **必须先于**任何 UI 代码；T4–T7 可以并行排人；T9/T10 独立，谁有空谁做。

---

## 13. v1 范围（明确不做，别扩）

不做：
- 视频（单目）模式 —— 没有这条通道（§6.5）；
- EuRoC / KITTI / 自定义格式 reader —— 没有 reader，列表里如实标不可用；
- 运行期热改 SLAM 参数 —— 架构不支持（§9）；
- 真·时间回溯（SLAM 状态回滚）—— 只做观测回放（§6.3）；
- 远程/网络共享视图、录制导出视频、多相机、地图编辑（删点/删关键帧）；
- 跨平台 —— 只保证 Windows + MSVC + vcpkg。

做（但可以分两次交付）：
- 三维视图的交互（旋转/缩放/平移、「跟随当前位姿」开关）；
- 关键帧高亮 + 点击关键帧跳到对应帧；
- 把当前帧导出 PNG（调试截图给报告用）。

---

## 14. 已知的坑（项目历史踩过，别重踩）

### 14.1 PowerShell 改含中文的文件 = 毁文件
`docs/HANDOFF.md §5.1`：用 PowerShell `Set-Content`/`Out-File` 写中文会改编码/加 BOM，
后续 CMake 与编译器读到的就是乱码或解析失败。**一律用 write/edit 工具写文件**。
同理：不要用 `sed -i` 处理含中文的源码。

### 14.2 提交信息/文件必须是无 BOM UTF-8
见 `docs/HANDOFF.md §5.2`。git 提交信息含中文时尤其注意。

### 14.3 改结构体后增量构建会留下旧 obj → 0xc0000005
`docs/HANDOFF.md §5.3`：改了头文件里的结构体布局，Ninja 增量可能没重编所有依赖 TU，
运行期就是访问违例。观测层的结构体会被 system 与 viewer 共用，**改完结构体就 `-Clean` 一次**。

### 14.4 spdlog 必须显式链接
`docs/HANDOFF.md §5.5`：vcpkg 的 spdlog 目标带 `SPDLOG_COMPILED_LIB`，不链会退回 header-only，
同一 exe 内混用 → `LNK2005`。`sfc_viewer_core` 链 `sfc_system` 已经带上，但**如果你在 viewer 里
直接用 spdlog，也要显式链 `spdlog::spdlog`**。

### 14.5 日志注入点
`System` 只在 `src/system/system.cpp:102` 与 `:108` 调 `spdlog::set_level(...)`，
**不替换 default logger**。所以 viewer 可以在构造 `System` 之前把自己的 sink 挂上去：

```cpp
auto sink = std::make_shared<QtLogSink>();          // 内部 emit 到 UI（Qt::QueuedConnection）
spdlog::default_logger()->sinks().push_back(sink);
```

注意 `set_level` 会把级别设成 `settings.output.logLevel`（默认 `info`），
UI 上的「日志级别」下拉框要在 `System` 构造**之后**再设一次，否则被覆盖。

### 14.6 `Map` 不可复制不可移动
`docs/HANDOFF.md §5.8`。观测层只读指针、只拷值（`Eigen::Vector3f` / `Mat4`），别想着"快照一份 Map"。

### 14.7 构建产物日志是 GBK 乱码
`docs/HANDOFF.md §5.9`：控制台看日志乱码是终端编码问题，不是日志内容坏了。
viewer 的日志面板按 UTF-8 渲染即可；**不要**为了"修乱码"去改 spdlog 的格式串。

### 14.8 测试里别把 variant 临时对象喂给 `xxxOf(outcome)`
`docs/HANDOFF.md §5.7`。观测层单测里 `SessionOutcome` 同理。

### 14.9 `system` 里 `using io::writeTrajectoryFile;` 会 ADL 歧义
`docs/HANDOFF.md §5.4`。viewer 里需要写轨迹时直接 `io::writeTrajectoryFile(...)` 限定调用。

---

## 15. 验收 checklist（交付前逐条对）

- [ ] 不装 Qt 的机器上 `.\scripts\build.ps1`（Debug）照常全绿——viewer 是纯加法；
- [ ] `.\scripts\build.ps1 -Release` + `-DSFC_BUILD_VIEWER=ON` 能出 `sfc_viewer.exe`；
- [ ] 双击 `sfc_viewer.exe` 不弹控制台、不报 platform plugin；
- [ ] 打开 fr1_desk2，跑满 633 帧，轨迹文件与 `sfc_slam_run` 跑出来的**逐字节相同**
      （证明观测层零副作用）；
- [ ] 五个 rendering toggle 全部生效，关掉后绘制耗时下降（有打点数字，不是"感觉快了"）；
- [ ] 「上一帧」不改变 SLAM 状态，顶部有「回放中」标识；
- [ ] 参数对话框保存后 YAML 注释全在（`git diff config/` 只该有一行数字变化）；
- [ ] 数据集对话框：空目录、缺 ground_truth、正常目录 三种状态都对；
- [ ] `ctest` 全绿，新增测试文件不超过 400 行；
- [ ] `CODE-RULES.md` 若新增了约定（比如「viewer 的色值只在 theme.h」），用 `rules_update` 写进去，
      别静默改代码。
