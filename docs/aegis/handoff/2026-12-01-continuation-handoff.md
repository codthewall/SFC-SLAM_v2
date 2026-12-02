# SFC-SLAM_v2 交接：从「精度瓶颈定位」到「前沿方案落地」

> 起笔 2026-12-01（HEAD `7eaeb57`），**持续追加到 2026-12-02**（HEAD `0fce6b2`，工作树 76 项未提交改动，`ctest` 9/9）。
> 面向新会话：这份文档自带环境、口径、代码地图、已证伪清单与任务队列，读完即可动手，不需要回看历史会话。
> 老文档 `2026-11-30-slam-accuracy-handoff.md`（1668 行，§1–§14.20）是完整的逐轮账本，只在需要考古时查。
>
> **章节演进**：§0–§13 是原始交接（2026-12-01 起笔）；§14–§25 是 12-01→12-02 连续五轮的追加（T1 残差归因、混沌发现与滞回、单观测点进 BA、线特征/动态/内参、开工清单）；
> **如果时间有限，读 §0 → §21（混沌发现）→ §22（下一轮该做什么）→ §24（最新一轮）→ §25（开工清单）。**
> §21 会推翻你对前面所有毫米级数字的信任，必须先读。

---

## 0. 一页速览

| 项目 | 值 |
| --- | --- |
| 仓库 | `E:\forwork\FishBot\SFC-SLAM_v2`（Windows + MSVC 2022 + Ninja + vcpkg） |
| 分支 / HEAD | `main` / `0fce6b2`（**工作树 76 项未提交改动**，见 §24.8） |
| 验收序列 A | `fr2_desk`，2940 帧，2241 关联对，**ATE 32.463 mm / RPE 平移 2.154 mm / RPE 旋转 0.319716°**，wall 227–306 s |
| 验收序列 B | `fr1_desk2`，633 帧，624 关联对（R-028 口径），**ATE 61.737 mm / 0.005735 m / 0.591664°**，wall 42–49 s |
| 参考序列 C（动态） | `fr3_walking_xyz`，827 帧，826 关联对，**ATE 251.952 mm / RPE 平移 8.867 mm / 旋转 0.491443°**，wall 58 s。**这不是精度指标，是动态鲁棒性指标**，见 §24.2 |
| 单测 | `ctest --test-dir build/msvc` → 9 个目标全过，61–78 s。**必须与构建串行**，并行会出假失败 |
| 第一轮最重要结论 | 79 mm 里 **96.6 mm 是纯 VO 就在的**（后端合计只回收 17.6 mm = 18%）；其中最大一块是**深度通道整体大 3.8%**，一条常数把 fr2 压到 32.5 mm |
| **T1 之后的新结论** | 误差**极低频**（逐帧变化率 0.02 mm/s、lag1 自相关 0.999、逐帧增量误差仅 1.397 mm），且 y 竖直单项贡献 28.52 mm、与 pitch 误差窗口相关 0.49 —— 形状上像静态几何畸变，但第二轮证明它其实是**平缓的随机游走**（见下一行）。**要改的是姿态，不是点和特征。** 见 §16 |
| **第二轮（随机游走）** | 32 mm 是不可调随机游走（α=0.5189，R²=0.96）；共视网已够宽（47.8% 帧对跨 20+ 关键帧）但边太细（间距 64+ 每对 2.39 点）；融合半径 4→8 使连通性全项变好、**ATE 恶化到 41.687 mm**，故「加粗共视」整类做法证伪。见 §17 |
| **T1 残差分桶** | 全图 218412 条观测 RMS 5.793 px；`obs<4` 占观测 46.6% 却占残差能量 **96.1%**（RMS 8.3 px），`obs>=4` 的 116600 条 RMS 仅 **1.550 px** 且正好等于全局 BA 装配数 ⇒ **86722 点里 82.5% 从未被任何后端优化过**。全局 BA 每次只动 237 帧里约 1/8 的点（5 次迭代收敛）。见 §14.2 |
| **⚠ 第三次方向翻转（最重要）** | 上面所有毫米级数字都建立在**一个 2.96σ 离群值**上。`depthScaleCorrection` 13 点邻域 ATE = 38.90–52.73 mm（均值 45.30、σ 4.34），长期被当基线的 0.9625 = 32.46 mm 落在 −2.96σ；`nFeatures` 995/1000/1005 = 61.87/32.46/36.84 mm 同样复现。**同一二进制同一配置重跑逐位相同（确定性），但参数挪 0.05% 就换轨迹分支**。分叉点在 KF19（第 17 个关键帧 slot 的时间戳差 0.036 s）。⇒ 任何 <10 mm 的 A/B 都测不出来，**降低分支敏感度是通往毫米级的前置条件**。见 §21 |
| **已验证的稳定化手段** | 视差闸门加滞回 0.4° 把邻域 σ 从 6.08 压到 **3.76 mm**（−38%），ATE 均值 46.53→42.95。c2/c3 滞回是空操作（漏斗里 2317 次 `kTooSoon`、386 次 `kTooLittleParallax`，只有 c4 卡在阈值附近）。见 §21.11 |
| **线特征（已证伪）** | 四种残差公式全试过，`lineChannelEnabled: false`。根因：参考端点来自深度反投影，深度偏 3.8% ⇒ 2 m 处端点偏 7.6 cm ⇒ 回投 19.95 px，而端点匹配噪声只有 3.02 px（**6.6 倍**）。深度通道不改进，线特征就走不通。见 §24.3 |
| **自适应内参（已测，不需放开）** | `refineFocalLength` 估出 fx×**0.999170**、RMSE 5.7931→5.7881 px。偏 −0.083%，标定是对的。只报不写（内参太全局，会吃掉系统性残差）。见 §24.4 |

一句话：**瓶颈不在 BA，在「特征→匹配→PnP→三角化」前端链与「每帧解算的随机误差」——深度尺度已标定完（0.9625），剩下的 32 mm 是随机游走，只能靠更准的观测或更多真闭环打断。**

**但这句话现在要加一条限定**：32.46 mm 本身是 2.96σ 的幸运样本。真实水平是 **45.30 ± 4.34 mm**。
在这个 σ 下，任何「调参降 2–5 mm」都是自欺。**先降 σ，再谈毫米级**（§22 P0 / CODE-RULES R-040）。

---

## 1. 环境与命令

### 1.1 构建

```bash
# Debug（build/msvc，跑单测用）
cmd /c 'build\tmp_build.bat'          # 看输出里的 [cmake exit] 0
# Release（跑数据集用）——注意现在有两个 Release 目录
cmd /c 'build\tmp_build_probe.bat'    # build/msvc-probe，只构建 sfc_slam_run（日常用这个）
cmd /c 'build\tmp_build_release.bat'  # build/msvc-release，全量（可能被外部进程锁住）
```

两个 `.bat` **失败也返回 0**，必须看日志里的 `[cmake exit] N`。它们都在 `build/` 下（被 gitignore），新克隆的仓库没有，内容等价于：

```
call "<VS2022 BuildTools>\VC\Auxiliary\Build\vcvars64.bat"
cmake --preset msvc                              # 或 msvc-release
cmake --build --preset msvc                      # 或 msvc-release
# Release 首次需要：cmake --preset msvc-release -DVCPKG_MANIFEST_MODE=OFF \
#                   -DVCPKG_INSTALLED_DIR=E:/forwork/FishBot/SFC-SLAM_v2/vcpkg_installed
```

**为什么要有 `build/msvc-probe`**：`build/msvc-release/sfc_slam_run.exe` 曾被本机 `Endfield.exe`
（pid 26044）持有写句柄，`LNK1104` 反复失败，而 `tasklist` 看不到——要用 Restart Manager
（`rstrtmgr.dll` 的 `RmStartSession` / `RmRegisterResources` / `RmGetList`）才查得出来。
绕行方案是单独配一个只构建 `sfc_slam_run` 的目录。

**约定**：跑数据集用 `./build/msvc-probe/sfc_slam_run.exe`，评测用 `./build/msvc/sfc_evaluate.exe`。
`build/probe_fr2.sh` 与 `build/probe633.sh` 这两个**老脚本仍指向 `msvc-release`**，日常请用
`probe_conn.sh` / `probe_diag.sh` / `probe633_probe.sh` / `probe_fr3.sh` / `probe_focal.sh`。

`CMakeLists.txt` 是 **CRLF**。用 `sed`/`awk` 插行时必须带 `\r`，插完用 `cat -A` 确认每行仍以 `^M$` 结尾。
新增源文件必须**同时**改 `add_library(...)` 与 `sfc_add_test(...)` 两处，漏一处就是链接错误或静默不跑。

**`ctest` 必须与构建串行**。并行跑会出现 `test_mapping (Failed)` 假失败（磁盘/CPU 争用导致 gtest 超时），
重跑就过——别浪费时间排查。

### 1.2 数据集

```
fr1_desk2: E:/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2   # 633 帧
fr2_desk : E:/forwork/FishBot/rgbd_dataset_freiburg2_desk                                 # 2940 帧
fr3_walk : E:/forwork/FishBot/datasets/fr3/rgbd_dataset_freiburg3_walking_xyz             # 827 帧（动态）
```

`fr3_walking_xyz` 是 12-02 新下载的（550 MB，md5 `14f99e166d97e588d4bb8b274436c127`）。
下载用的是新脚本 `build/dl_fr3.sh`——**每段独立校验大小 + 断点续传**。
之前吃过两次亏：单线程只有 21 KB/s（要 6 小时）；8 段并行但 `curl -r` 少下了 35.7 MB
（491790143 ≠ 527550055），`tar` 报 `gzip decompression failed`，而错误信息
「Error exit delayed from previous errors」出现在解压结束后，很难定位。

### 1.3 探针（全量 + 评测 + 一行结论）

**日常用这四个**（都指向 `build/msvc-probe`，都自动仍 `sed` 后追加 `Diagnostics` 段）：

```bash
bash build/probe_conn.sh        <名字> ["sed 表达式"]   # fr2 全量，约 227 s（默认开连通性诊断）
bash build/probe_diag.sh        <名字> ["sed 表达式"]   # fr2 全量，约 281 s（默认开前端残差诊断）
bash build/probe633_probe.sh    <名字> ["sed 表达式"]   # fr1 全量，约 42 s
bash build/probe_fr3.sh         <名字> ["sed 表达式"]   # fr3_walking 全量，约 58 s
bash build/probe_focal.sh       <名字> ["sed 表达式"]   # fr2 + 焦距估计
```

**已废弃 / 慎用**：`probe_fr2.sh`、`probe633.sh`（指向 `msvc-release`，见 §1.1）。
`probe_bin.sh` 可以显式传任意二进制路径，跨目录对比时用。

`sed 表达式` 直接改临时 yaml，例如：

```bash
bash build/probe_conn.sh lb_off  "s/^  localBaEnabled: true/  localBaEnabled: false/"
bash build/probe_conn.sh vo_only "s/^  localBaEnabled: true/  localBaEnabled: false/;s/^  globalBaEnabled: true/  globalBaEnabled: false/"
bash build/probe_conn.sh line_on "s/^  lineChannelEnabled: false/  lineChannelEnabled: true/"
```

三个消融键（`localBaEnabled` / `globalBaEnabled` / `LoopClosure.enabled`）现在都**显式写在 yaml 里**，就是为了让上面这种一行 sed 可用；不要靠 `\n` 插键，容易插到错误的段落。

> ⚠ **sed 的注入顺序坑**：`probe_conn.sh` / `probe_diag.sh` / `probe_fr3.sh` 都是**先跑 EXTRA 的 sed、再 `cat >>` 追加 `Diagnostics:` 段**。
> 所以想改 `Diagnostics` 里的字段，写在 EXTRA 里会**静默失效**（键还不存在）。
> 改诊断字段请用 `probe_focal.sh` 那类专用脚本，或直接手写临时 yaml。注入后务必
> `grep -n <键名> build/probe_fr2_<名字>.yaml` 确认落盘——踩过一次
> `gravityFrameStride: 1` 没落盘、两次跑逐位相同才发现。

**探针必须串行。** 并行跑会因 CPU 争用改变调度，同一配置能差出毫米级差异（实测过）；
单跑是**逐位确定**的（`results/probe_fr2_repro_a.txt` / `_b.txt` / `conn_base.txt` 三份 `cmp` 全等）。

**跑一整个参数邻域**（R-040 要求）：

```bash
# 一次跑 5 点，center±2×delta，串行
bash build/probe_ensemble.sh ens "depthScaleCorrection" 0.9625 0.0005 2
# 汇总判据
node scripts/stability_probe.js report fr2 ens 32.463
```

### 1.4 分析脚本（Node，不是 Python）

**基础误差分析**（12-01 就有）：

```bash
node scripts/analyze_scale.js          <gt.txt> <est.txt> [窗口秒=10]
node scripts/analyze_keyframe_error.js <gt.txt> <est.txt> <run.log> [窗口秒=5]
node scripts/analyze_gap_error.js      <gt.txt> <est.txt> [最小间隔秒=1.0]
node build/check_assoc.js              <gt.txt> <est.txt> [tol=0.02]
node build/analyze_y.js                <gt.txt> <est.txt>
```

**12-02 新增的十二个**，按用途分组：

| 脚本 | 用法 | 回答什么问题 |
|---|---|---|
| `analyze_step_error.js` | `<gt> <est> [run.log]` | 单步误差的量级与分布 |
| `analyze_step_direction.js` | `<gt> <est> <run.log>` | **单步误差拆成方向 + 大小**（先做 6 自由度刚体对齐，否则会得到 87–95° 的假角度） |
| `analyze_step_unit.js` | `<gt> <est>` | 单位步长误差 |
| `analyze_pose_error_decomposition.js` | `<gt> <est>` | 6 自由度分解（平移 3 + 旋转 3） |
| `analyze_yaw_drift.js` | `<gt> <est>` | yaw 单项漂移 |
| `analyze_gravity.js` / `analyze_gravity_truth.js` | `<gt> <est> [log]` | roll/pitch 与重力方向的一致性 |
| `analyze_drift_scaling.js` | `<gt> <est>` | 漂移随时间的标度律（α） |
| `analyze_error_spectrum.js` | `<gt> <est>` | 误差频谱（看有没有周期性振荡） |
| `analyze_locality.js` | `<gt> <est>` | 误差的空间局部性 |
| `analyze_deformation.js` | `<gt> <est>` | 轨迹形变（**注意：它用的 4×4 迹近似方法会得到 2507 mm 假 RMS，见下**） |
| `analyze_revisit_opportunity.js` | `<gt> <run.log> [半径m=0.8] [最小间隔帧=15]` | **真值轨迹物理上有多少次闭环机会**（判断闭环召回的天花板） |

**邻域稳定性（R-040 的配套工具）**：

```bash
node scripts/stability_probe.js plan   <fr1|fr2> <KEY> <center> <delta> <steps> [prefix]
node scripts/stability_probe.js report <fr1|fr2> <探针名前缀> [基线ATE(mm)]
```

`report` 输出 `样本数 / ATE 范围 / 均值±σ / 最优值 z / 结论`，判据
**稳定 ⇔ |bestZ| ≤ 2 且关键帧数跨度 ≤ 2**。
> 早期判据「中位数/最优 ≤ 1.25」已废弃——13 点时该比值 1.13 会把混沌误判成稳定。

**两个必须知道的分析陷阱**：

1. **4×4 对称阵的迹近似 0 时，瞬迭代收敛到最大模的「负」特征值**，解出的旋转是任意的。
   `analyze_deformation.js` 因此量出 2507 mm 假 RMS。**正确做法是极分解**（Newton 迭代
   `R ← (R + R⁻ᵀ)/2`，从 `m/‖m‖` 出发），`tools/figures/plot_traj_data.js` 的
   `polarRotation` 是参考实现。
2. **`proto_sampleAt` 的 tol 是「秒」，不是插值参数边界**。写成
   `if (t < -tol || t > 1 + tol)` 是永不成立的死判断，会把真值空洞（fr2 有 24%）
   两侧硬插到中间，ATE 从 32.23 虚高到 117.12 mm。正确判断是
   `min(|ts−a.t|, |ts−b.t|) > tol → null`。

**Node 在 MSYS 下必须用 `E:/...` 形式**，`/e/...` 会被解析成 `E:\e\...`。本机没有 python3 / 没有 perl，只有 `sed`/`awk`/`node`。

---

## 2. 评测口径（R-028 / R-035）

- ATE 用 **不含尺度**的 SE(3) Umeyama；`--similarity` 只是诊断，输出行标「不进验收」。
- 关联窗口 `--max-diff 0.02`（20 ms），离群阈值 `--outlier 0.5` m。
- **真值有空洞**：fr2 的 `groundtruth.txt` 在 30–40 s 段几乎全空，2940 帧里 696 帧（23.7%）在 20 ms 内找不到真值，最大间隔 11.99 s。ATE 只在 76% 的帧上计算。已用 `analyze_gap_error.js` 验证被排除段没有藏更大的漂移（每米 0.0433 vs 全局 0.0434）。
- **平滑在评测前生效**：`src/system/system.cpp:203` 的 `smoothTrajectory`（`smoothPositionSigmaMeters: 0.02`）会改写写出的轨迹。**已实测（本轮 T2）**，见 §2.1。

### 2.1 平滑对指标的影响（T2 已完成）

| 序列 | 平滑 | ATE | RPE 平移 | RPE 旋转 |
| --- | --- | --- | --- | --- |
| fr2_desk | 开（默认） | **0.032463** | 2.154 mm | 0.319716° |
| fr2_desk | 关 | 0.032644 | **4.905 mm** | 0.319716° |
| fr1_desk2 | 开（默认） | **0.061737** | 5.735 mm | 0.591664° |
| fr1_desk2 | 关 | 0.062528 | **13.226 mm** | 0.591664° |

结论：
- **ATE 几乎不受影响**（fr2 −0.18 mm / −0.56%，fr1 −0.79 mm / −1.3%）⇒ ATE 作为验收指标是稳的。
- **RPE 平移被平滑压低 2.3 倍**（fr2 4.905 → 2.154，fr1 13.226 → 5.735），旋转完全不受影响（平滑器只滤位置）。
- 由此得到一个口径警报：老文档 §14.10.1 记的 fr1 `0.061737 / 0.005735` 是**平滑后**，而第四轮记的 `0.062528 / 0.013226` 是**未平滑**——两者不能直接对比（ATE 差 0.8 mm，RPE 差一倍）。RPE 只有在同一平滑设置下才可比。
- 处置：保留 `smoothTrajectory` 作为输出滤波（默认开），但**凡是拿 RPE 当判据的实验，必须注明"平滑后"**；验收只看 ATE。

---

## 3. 当前精度与账本（全部 fr2_desk，2241 对，Release）

### 3.1 分层消融（depthScale 5000，未标定）

| 配置 | ATE | RPE 平移 | RPE 旋转 | 耗时 | 说明 |
| --- | --- | --- | --- | --- | --- |
| `vo_only`（局部 BA + 全局 BA + 闭环全关） | 96.580 | 2.633 | 0.327° | 165 s | 纯前端 + 三角化 |
| `lb_only`（只开局部 BA） | 100.150 | 2.411 | 0.306° | 217 s | 单独开更差 |
| `no_loop`（局部 + 全局 BA） | 91.003 | 2.334 | 0.307° | 247 s | 全局 BA 回收 9.2 mm |
| `final2`（全开，基线） | **79.020** | 2.585 | 0.322° | 213 s | 闭环回收 12.0 mm |

### 3.2 标定后重跑（`depthScaleCorrection: 0.9625`）

| 配置 | ATE | RPE 平移 | RPE 旋转 |
| --- | --- | --- | --- |
| `vo` | 44.670 | — | — |
| `lb` | 49.277 | 2.066 | 0.304° |
| `noloop` | 37.481 | 2.056 | 0.305° |
| 全开（当前仓库配置） | **32.463** | 2.154 | 0.320° |

阶梯形状不变 ⇒ "瓶颈在前端链" 的结论不依赖尺度取值。

### 3.3 分阶段耗时（同批日志）

| 配置 | 合计 | track | extract | io | ba | loop |
| --- | --- | --- | --- | --- | --- | --- |
| vo_only | 165.0 s | 76.8（46.6%） | 47.2（28.6%） | 34.9（21.2%） | 0 | 0 |
| lb_only | 217.4 s | — | — | — | 58.9（27.1%） | 0 |
| no_loop | 247.0 s | — | — | — | 65.5 | 0 |
| final2 | 212.5 s | — | — | — | 41.1 | 49.1（23.1%） |

时间份额 ≠ 误差份额，但两者都指向前端。

### 3.4 深度通道扫描（决定性证据）

| depthScale | fr2 ATE | fr1 ATE |
| --- | --- | --- |
| 4800 | 151.150 | — |
| 4830 | — | 102.240 |
| 5000（规范值） | 79.020 | 61.737 |
| 5100 | 59.435 | 81.292 |
| 5150 | 51.199 | — |
| **5190** | **33.934** | — |
| 5200 | 41.476 | 83.810 |
| 5250 | 54.439 | — |

- fr2 极值 5190–5200 ⇒ 实测深度比真值**大 3.8%**，等价 `depthScaleCorrection = 0.9625`。
- fr1 方向**相反**（≥5100 全部变差，4830 最好）⇒ 系数是传感器实例属性，必须逐序列（R-034）。
- RPE 同步下降（2.585 → 2.175）是关键判据：几何质量问题改不了 RPE，只有整链尺度能同时压 ATE 与 RPE。

---

## 4. 已证伪清单（不要再试，除非换了判据）

按模块分组，全部在 fr2_desk 上实测、全部逐位可复现。

**优化器权重类**
- 深度 σ：0.002 → 88.392；0.02 → 103.617（只改善逐帧平滑，拉不回尺度）
- 深度 Huber：0.02 → 94.277；0.10 → 92.168（0.05 是尖峰最优点）
- 深度硬门 0.3 m：fr2 上是微负收益；fr1 上是 −6 mm 的纯负收益
- `maxIterations` 20 → 60：88.484（已收敛，再迭代顺着深度重尾下滑）

**重力先验类**
- σ 0.5 → 113.376；1.0（不精修）→ 87.876；σ 3.0 → 79.842
- 精修门 3.0° → 79.098（2.0° 更好）
- 只挂局部先验（钉最新帧）→ 92.112
- 「全局估方向 + 局部 25° 圆锥过滤」→ 84.385，且 238 个窗口只装上 10 次
- 借历史帧投票（`localBaGravityContextKeyFrames: 40`）→ 82.344
- 抽帧步长 1 → 79.572；共视窗口 20 → 83.969；窗口 6 → 78.488（省 23 s，精度几乎不变）

**闭环类**
- 放宽门槛（半径 1.5 m / 内点 55 / 比例 0.35）→ 82.614（放进的是邻帧误闭环）
- `selectBestCandidate` 单独开 → 与基线逐位相同（每次只有一个候选过 PnP，选优是空操作）
- 时间确认 3 次 → 81.857（把唯一的小回路过滤掉了）
- `minDriftMeters` 0.03 → 0.01 → 78.904（多 2 次闭环，只赚 1 mm）

**提取器类**
- 连通域优先切块（`segmentFirst: true`）→ 88.045（σ1.0）/ 84.728（σ2.0），**负收益**，默认关

**尺度量具类**
- 平面法估深度尺度：`extractDominantPlane` 在 fr2 上法向近似随机（内点率 0.45–0.55），聚不出跨度 ≥1 m 的族；fr1 上同法不同 stride 给 0.867 与 0.565（量具自身不可重复）⇒ 该路线不可用，工具留作脚手架
- 纯深度 ICP：点到面 0.966 / 点到点 1.085，互相矛盾 ±8%（桌面主平面让"沿平面滑动"零代价）⇒ 不作判据

---

## 5. 代码地图

```
src/camera/        针孔 RGB-D 相机与反投影
src/features/      orb_extractor（ORB + 金字塔 + 网格分桶）、feature_matcher（Hamming + 比值检验 + RANSAC）
src/io/            frame / frame_source / settings / trajectory_* / trajectory_evaluation
src/map/           Map / KeyFrame / MapPoint / CovisibilityGraph
src/mapping/       local_mapper / local_match / triangulation / local_fuse / local_culling
                   local_ba（+ local_ba_window）/ async_local_ba / global_ba
                   loop_detector / loop_closure
                   gravity_prior / plane_extractor / plane_cache / depth_scale
src/optimization/  g2o_optimizer（局部 BA + 全局 BA）、pose_graph、各类 edge
src/system/        system / system_frame / system_mapping / module_configs / stage_timings
tools/             evaluate_trajectory（sfc_evaluate）、tsdf_map、dense_map、probe_depth_scale、probe_depth_icp
```

### 关键函数签名（新会话常用的）

```cpp
// src/optimization/optimizer.h
void localBundleAdjustment(const camera::Camera& camera,
                           const std::vector<map::KeyFrame*>& frames,
                           const std::vector<map::MapPoint*>& points,
                           const std::vector<Observation>& observations,
                           const GravityPrior* gravity = nullptr);

// src/mapping/local_ba.h
void adjustLocalMap(map::Map& map, map::KeyFrame& keyFrame,
                    optimization::Optimizer& optimizer,
                    const LocalBaConfig& config = {},
                    PlaneCache* cache = nullptr);
void captureLocalBaSnapshot(map::Map& map, map::KeyFrame& keyFrame,
                            const LocalBaConfig& config = {},
                            PlaneCache* cache = nullptr);

// src/mapping/global_ba.h
std::variant<GlobalBaReport, optimization::OptimizationError>
refineGlobally(map::Map& map, const camera::Camera& camera,
               optimization::Optimizer& optimizer, const GlobalBaConfig& config);

// src/mapping/gravity_prior.h
std::optional<GravityPrior> buildGravityPrior(
    const std::vector<map::KeyFrame*>& frames,
    const std::vector<map::KeyFrame*>& context = {},
    const GravityPriorBuildConfig& config = {},
    PlaneCache* cache = nullptr);

// src/mapping/plane_extractor.h
std::optional<PlaneObservation> extractDominantPlane(
    const cv::Mat& depthMeters, const camera::Camera& camera,
    const PlaneExtractorConfig& config = {});

// src/mapping/depth_scale.h
std::vector<DepthScaleFit> estimateDepthScale(
    const std::vector<DepthScaleSample>& samples,
    const DepthScaleConfig& config = {});

// src/io/frame.h
cv::Mat convertDepthToMeters(const cv::Mat& rawDepth, double depthScale,
                             double depthMin, double depthMax,
                             double scaleCorrection = 1.0);
```

### 一帧的处理链（`src/system/system_frame.cpp` / `system_mapping.cpp`）

```
FrameSource.next()                    // io，原始 uint16 → 米（depthScale × scaleCorrection）
  → TrackingSession.track()           // 特征提取 + 匹配 + PnP（track / extract 两个计时点）
  → 关键帧判定（视差 / 跟踪比例 / 内点比例）
  → System::insertKeyFrame()          // 打点日志：id / 时间戳 / 地图规模
  → 三角化 → 局部建图（fuse / cull）
  → LOCAL BA（adjustLocalMap 或 async 快照）
  → 闭环检测（loopDetector.detect）→ refineLoopWindows → 全局 BA
  → 结束：TrajectorySmoother → 写轨迹
```

---

## 6. 当前配置全景（`config/tum_freiburg2_desk.yaml` 关键项）

| 键 | 值 | 说明 |
| --- | --- | --- |
| `Camera.depthScale` | 5000.0 | **数据集规范常数**（uint16 → 米），不要动 |
| `Camera.depthScaleCorrection` | 0.9625 | **通道标定**，fr2 实测；fr1 不写（=1.0） |
| `ORBExtractor.nFeatures` | 1000 | 每帧特征数 |
| `Tracking.matchRatioTest` | 0.90 | 0.75 会在 desk2 第 167 帧塌方，0.9 是跑满的边界 |
| `Tracking.keyFrameMinParallaxDeg` | 2.0 | 关键帧判决 |
| `Optimization.depthSigmaMeters` | 0.005 | 深度边 σ |
| `Optimization.depthHuberMeters` | 0.05 | 尖峰最优点 |
| `Optimization.depthOutlierMeters` | 0.0 | 硬门，默认关（fr1 上纯负） |
| `Optimization.gravityPriorEnabled` | true | 全局 BA 的重力先验 |
| `Optimization.gravitySigmaDegrees` | 2.0 | 修完提取器 bug 后重扫的最优点 |
| `Optimization.gravityRefineDegrees` | 2.0 | 簇内精修门 |
| `Optimization.localBaPinOldestKeyFrame` | true | 换 gauge，fr2 +8 mm 收益；**fr1 上是纯负** |
| `Optimization.localBaGravityPriorEnabled` | true | 局部 BA 常驻先验 |
| `Optimization.localBaEnabled` / `globalBaEnabled` | true | 消融开关（分层账本用） |
| `LoopClosure.enabled` | true | fr2 只触发 1–2 次 |
| `Output.smoothTrajectory` | true | σ 0.02 m —— 见任务 T2 |

---

## 7. 本轮定位到瓶颈的方法（可复用）

1. **给模块装开关**：`localBaEnabled` / `globalBaEnabled` / `enabled`（闭环）三件套，一次跑出阶梯。
2. **读阶梯，不读绝对值**：`vo → +lb` 变差 3.6 mm 是"局部 BA 在只有前端约束时把窗口推偏"的信号，不是 bug。
3. **分工时账本**：`stage_timings` 的 track/extract/io/ba/loop 五项，配合阶梯看谁在吃时间、谁在贡献误差。
4. **单参数扫描找"哪个量"**：`depthScale` 扫 8 个点，看极值 + RPE 是否同步下降。这是一个通用套路：**RPE 与 ATE 同向变化 ⇒ 全局常数（尺度/外参）；只有 ATE 变 ⇒ 局部几何。**
5. **排除评测口径**：先查关联覆盖率、真值空洞、平滑器，再谈算法。

---

## 8. 前沿方案落到本仓库（逐条给判断）

> 这些是你提的方向，我按"在本仓库上的预期收益 / 代价"排序，并说明该改哪里。

### 8.1 深度/RGB-D 对齐（ORB-SLAM3 的第三支柱）—— 已做，收益最大
本轮就是这件事：`depthScaleCorrection` 一条常数 −57%。**结论：这个项目此前缺的正是"传感器层"工作，而不是算法层。** 下一步同类工作：fr1 的系数标定（见 T6）。

### 8.2 学习型特征与匹配（SuperPoint + LightGlue / GCNv2）—— 值得先离线验证
- 现状：`src/features/orb_extractor.cpp` + `feature_matcher.cpp`，纯 ORB + Hamming 比值检验，单帧 extract 占 28.6% 时间。
- 收益预期：室内弱纹理（fr2 的白墙、桌面）上 ORB 匹配内点率是主要误差源之一；学习型匹配能显著提高内点率，但**单帧耗时会翻倍以上**，与当前 92 ms/帧的预算冲突。
- 落地路径：先做**离线 A/B**（不动主程序）——用已有的帧对，比较 ORB vs SuperPoint+LightGlue 的匹配内点率、RANSAC 迭代次数、耗时；判据：内点率 +30% 且耗时 ≤ 现有 2 倍。
- 接线注意：`features::FeatureExtractor` 抽象已存在（`src/features/feature_extractor.h`），但 `Features::descriptors` 约定是 `CV_8U` 二值描述子、匹配器走 Hamming + 比值检验。换成浮点描述子（SuperPoint 256 维）意味着 `feature_matcher` 与 `Features` 的结构约定都要改，属于**接口变更**，要同步更新所有调用方与单测（R-015/R-024）。这是这件事真正的成本，不是模型推理本身。

### 8.3 线特征（EDLines / LSD + 线重投影）—— 中优先，先量可用率
- 现状：仓库没有线模块。fr2/fr1 里门框、桌沿、显示器边缘是稳定的长结构，ORB 在边缘处不稳定（沿边缘滑动的孔径问题正好被线约束住）。
- 落地路径：先离线统计"在 ORB 匹配失败的帧/区域上，线特征是否可用"（用 OpenCV 的 LSD 即可）。若可用率高，再新增 `src/features/line_extractor.*` + `src/optimization/line_reprojection_edge.*` + 三角化里的线段参数化。工作量：3–5 天，是本仓库最大的一次结构性扩展。

### 8.4 动态物体剔除（YOLO / DynaSLAM）—— 本数据集收益≈0
- fr1/fr2 是静态办公桌序列，唯一的"动态"是相机自己。**结论：不要在这两条序列上做**。
- 但可以低成本拿一个副产品：`local_culling` 已经在统计孤儿点/低观测点，先把"哪类点被剔除得最多"打出来，这就是将来接动态剔除时的埋点。

### 8.5 直接法 / 稠密（DSO、DROID-SLAM）—— 架构冲突，只取局部
- 现有架构是 ORB + g2o 稀疏 BA，换整套直接法与"可读性优先、每模块配单测"的约束冲突太大。
- 可取的增量：在 `g2o_optimizer` 里给**低梯度区域**的重投影边降权（光度一致性的一种廉价近似），或给金字塔高层加光度残差。先在 fr2 上试一个权重表，判据：ATE 下降 ≥3 mm 且不引入新的调参旋钮（R-034 要求配置化 + 两序列数字，所以任何新权重都必须两序列验证）。

### 8.6 多地图 / 子图（ORB-SLAM3 的 Atlas）—— 低优先
- 现状：`map::Map` 是单地图，闭环失败即继续漂移。fr2 整段只触发 1–2 次闭环，多地图能救的是"回访失败"的场景，本数据集不典型。
- 若要碰，先做**闭环失败的可观测性**（记录每次候选的漂移/内点数），这比直接上 Atlas 便宜得多。

### 8.7 前端吞吐（92 ms/帧）
- 现状：extract 47.2 s / 2940 帧 ≈ 16 ms，track 76.8 s ≈ 26 ms，io 34.9 s ≈ 12 ms。离实时还有余量，但一旦上学习型特征是第一个爆掉的点。
- 廉价优化：`ORBExtractor.nFeatures` 1000 的网格分桶已做；可试"每帧只对高响应网格做描述子"，先量质量损失。

---

## 9. 任务队列（带验收判据）

> **本节写于 2026-12-01，条目状态已按 12-02 收盘更新。最新一轮的下一步在 §22。**

### ~~T2 · 复核轨迹平滑~~（已完成，见 §2.1）
结论：ATE 稳（差 ≤1.3%）、RPE 平移被平滑压低 2.3 倍、旋转不受影响。拿 RPE 当判据时必须注明"平滑后"。

### ~~T1 · 前端残差归因~~（已完成，见 §14）
结论：**96.1% 的重投影残差能量来自 `obs<4` 的点（占观测 46.6%），而这批点从未进过任何后端优化**——全图 86722 点里只有 15200 点（17.5%）进得了全局 BA。三个最大贡献桶：`obs=1`（能量 45.8%）、`obs=2`（29.8%）、`obs=3`（20.5%）；`obs>=4` 只占 3.8% 且 RMS 仅 1.550 px。

### ~~T6 · fr1 的深度系数~~（已扫，结论：不采用）
按原计划扫了 0.950–1.034 共 9 点，最优 1.010 → **59.273 mm**（基线 1.0 = 61.737 mm）。
但曲线**不平滑**：1.007→96.14、1.010→59.27、1.011→70.54、1.012→**142.87** mm。
±0.1% 的邻域能跳到 96 mm 或 143 mm，与 fr2 的混沌同构。
⇒ **2.5 mm 的改善在 σ 面前不算数（R-040）**，`config/tum_freiburg1_desk2.yaml` 保持不写该键（默认 1.0）。

### ~~T3 · 逐段重力常驻~~（未做，已被 §21 降级）
原本估计上限 4 mm。但 §21 证明 <10 mm 的效应在 σ=4.34 mm 下测不出来——
**在 P0 把 σ 压到 2 mm 之前，这条不该开工**（做了也验收不了）。

### ~~T4 · 闭环召回~~（已证伪并关闭，见 §22「不要做的事」）
基线**已经抓到 fr2 唯一的真实回访**（KF214→KF2，108 内点，漂移 0.085 m）。
把 `minCorrespondences` 60→23 会多出 6 次全是误匹配的环（`KF28→KF13` 内点只有 17），
ATE 32.46 → **53.25 mm**；再把 `minKeyFrameGap` 抬到 30 只留 2 次，ATE 36.01 mm，仍更差。
⇒ 闭环召回**不是瓶颈，是已经做对了的部分**。

### ~~T5 · 学习型特征离线 A/B~~（本机不具备条件，见 §24.1）
python 是 Windows Store stub、无 pip/conda；OpenCV 无 dnn（`opencv_modules.hpp` 只有
CALIB3D/CORE/FEATURES2D/FLANN/IMGCODECS/IMGPROC/ML/OBJDETECT/PHOTO/STITCHING/VIDEO/VIDEOIO）；
无 onnxruntime；`huggingface.co` 与 `raw.githubusercontent.com` 均返回 000 不可达。
`vcpkg.exe` 在 `/c/dev/vcpkg/vcpkg.exe` 可以给 OpenCV 加 dnn，但要重编（数小时）。
⇒ **要做得先解决环境，不是写代码。**

### 12-02 新增的四个方向（全部已有结论，见 §24）
| 编号 | 方向 | 结论 |
|---|---|---|
| T7 | 全局 BA 的 `minObservations` 4→3/2 | ATE 31.967 / 32.065 mm，**在 σ 内，不成立**；但地图自洽度大幅变好（RMS 5.793→3.945 px） |
| T8 | 单观测点补挂观测 | 机制正确、前提不成立（§19） |
| T9 | 线特征加入观测约束 | 四公式全试过，最好的持平、最差恶化 70%（§24.3） |
| T10 | 自适应内参 | 估出 fx×0.999170、RMSE 改善 0.09% ⇒ 标定是对的，**不需要放开**（§24.4） |

---

## 10. 规则约束（CODE-RULES.md，**v19**，2026-12-02）

必须遵守的硬约束（MUST）：

| 规则 | 内容 |
| --- | --- |
| R-001 / R-002 | 源码在 `src/<module>/`，测试在 `test/test_<module>[_<subtopic>].cpp`，共享助手进 `<module>_fixture.h` |
| R-006 / R-007 | 类型 PascalCase，函数 camelCase |
| R-012 | **单文件 ≤400 行**，超了按职责拆（`local_ba_window`、`test_trajectory_evaluation_similarity`、`frontend_residuals_log` 就是这么拆出来的） |
| R-013 | 单函数 ≤60 行、嵌套 ≤4 层 |
| R-015 | 公共接口写 Doxygen（用途/参数/返回值） |
| R-018 / R-019 | 只用 spdlog，不吞异常 |
| R-021 / R-022 | 共享状态用 mutex，锁顺序 Map → KeyFrame → MapPoint |
| R-024 | 每模块配 GoogleTest，提交前 `ctest` 全绿 |
| **R-034** | 序列相关的精度参数必须配置化、代码默认取关闭侧/中性值、注释里写两序列数字；禁止 constexpr 硬编码 |
| **R-035** | 验收指标对齐参数化必须锁定（ATE = 不含尺度 SE(3)）；放开自由度的变体只能作诊断、默认关、输出标"不进验收" |
| **R-036** | 精度诊断必须区分尺度偏差与逐帧抖动；尺度结论要在 ≥3 个时间跨度上收敛到常数 |
| **R-037** | 改上游实现前先 stash 回旧实现 A/B 基线；上游一改必须重扫下游参数 |
| **R-038** | 深度通道标定系数与数据集换算常数分开、逐序列、默认 1.0、注释写标定依据数字 |
| **R-039** | 轨迹平滑改写被评测的轨迹（fr2 −0.56%、fr1 −1.3%），RPE 平移被压低 2.3 倍；**验收只看 ATE**，拿 RPE 作判据必须注明"平滑后" |
| **R-040**（12-02 新增，最重要） | **精度 A/B 必须报「邻域分布」，单点效应量必须超过邻域 σ 才算数**。跟踪链路是离散分支系统：同配置重跑逐位相同，参数挪 0.05% 就换分支。要 (a) 同参数邻域 ≥3 点报均值/σ/最小/最大；(b) `\|bestZ\| = \|min−mean\|/σ ≤ 2` 且关键帧数跨度 ≤ 2 才认；(c) 分叉点定位到具体关键帧（`build/compare_kf_timeline.js`）；(d) **降分支敏感度（σ）本身是优化目标**，与降 ATE 并列。工具：`scripts/stability_probe.js` + `build/probe_ensemble.sh` |

改完代码如果新增/违反约定，用 `rules_update` 更新 CODE-RULES.md 并写明理由。

改完代码如果新增/违反约定，用 `rules_update` 更新 CODE-RULES.md 并写明理由。

---

## 11. 踩坑清单（都是实际踩过的）

**构建/环境**
- `tmp_build*.bat` 失败返回 0 → 一定看 `[cmake exit] N`。
- Release 链接报 `LNK1104: 无法打开文件 sfc_slam_run.exe` ⇒ 有探针进程在跑，先 `job_kill` 或等它结束。
- `CMakeLists.txt` 是 CRLF，`sed`/`awk` 插行要带 `\r`，插完 `cat -A` 验证。
- MSYS 下 `cmd //c` 无效，要 `cmd /c '...'`。
- Node 脚本路径用 `E:/...`，`/e/...` 会解析成 `E:\e\...`。

**探针**
- 探针**必须串行**，并行会因调度差异给出不同结果。
- `sed` 注入的键如果和 yaml 里的实际文本不匹配会**静默失效**（曾经 `gravityFrameStride: 1` 注入没落盘，两次跑逐位相同才发现）。注入后 `grep` 一下临时 yaml 确认。

**评测**
- 真值有 24% 的空洞，ATE 只在 76% 的帧上算。
- `sfc_evaluate` 需要 `--max-diff 0.02`，跨真值空档插值会算错 ATE。
- `--similarity` 只是诊断，不能进验收。

**代码**
- `Frame::timestamp` 是字段不是函数，写 `frame.timestamp()` 会 `error C2064`。
- `Eigen::LDLT` 需要 `#include <Eigen/Cholesky>`。
- `CameraIntrinsics` 没有 `depthScale` 字段（在 `CameraSettings` 上）。
- `io::Settings` 里的成员叫 `localMapping`，不是 `mapping`。
- `findError()` 返回指针，必须先 `ASSERT_NE(ptr, nullptr)` 再取 `->code`。
- 文件级 `using namespace` 加在 `namespace` 外会出 `error C2872` 之类的名字冲突。

---

## 12. 交接自查清单

> **本节写于 2026-12-01，已部分过时。最新版在 §24.8，以那里为准。**

新会话开始前确认：

- [ ] ~~`git log --oneline -1` 是 `7eaeb57`，`git status` clean~~ → 实际 HEAD `0fce6b2`、工作树 **76 项未提交**
- [ ] `ctest --test-dir build/msvc` 9/9（**与构建串行**，并行会出假失败）
- [ ] `bash build/probe_conn.sh chk` → 32.4 mm 量级；`bash build/probe633_probe.sh chk` → 61.7 mm 量级
      （**不要用 `probe_fr2.sh` / `probe633.sh`，它们指向 `build/msvc-release`，那个目录曾被外部进程锁住**）
- [ ] 记住：探针串行、`.bat` 撒谎、Node 用 `E:/`、真值有空洞
- [ ] 任何新参数都要两序列数字 + 默认关闭侧（R-034），任何新指标都要锁定对齐口径（R-035）
- [ ] **任何 A/B 都要报邻域分布，效应量必须超过邻域 σ（R-040）**——这条是 12-02 加的，前面所有单点结论都要打折

---

## 14. T1 前端残差归因：实测结果（2026-12-01 完成）

### 14.1 埋点与开关

新增诊断（默认全关，不进热路径，只在 `System::shutdown()` 的全局 BA 之后跑一次只读遍历）：

| 文件 | 作用 |
|---|---|
| `src/io/diagnostics_settings.h` | `DiagnosticsSettings{ frontendResiduals=false, inlierThresholdPixels=4.0, gridColumns=8, gridRows=6 }` |
| `src/system/frontend_residuals.h` | `collectFrontendResiduals(map, config)` / `logFrontendResiduals(report)`，`ResidualBucket` 聚合平方和与绝对值和 |
| `src/system/frontend_residuals.cpp` | 四维度分桶（观测数 / 建点来源 / 实测深度 / 图像网格），`stable_sort` 按能量降序 |
| `src/system/frontend_residuals_log.cpp` | 打印层（拆出来是为了守住 R-012 的 400 行） |

配套：`src/map/map_point.h` 加 `MapPointSource{ kUnknown, kInitialization, kMeasuredDepth, kTriangulation }`（默认 `kUnknown`，不破既有 `addMapPoint` 调用点），三处建点分别标注来源。配置段 `Diagnostics:` 整段可选，`reader.optionalSection` + 四个 `optional`，缺省全关。

探针：`bash build/probe_diag.sh <名字> ["sed 表达式"]`（自动追加 Diagnostics 段，用 `build/msvc-probe/sfc_slam_run.exe`）。

### 14.2 fr2_desk 全量分桶（`probe_diag.sh diag_base`）

**ATE 32.463 mm / 2241 对 / RPE 平移 2.154 mm / 旋转 0.319716°，与基线逐位相同** ⇒ 诊断纯只读，零行为影响。wall 281 s。

全局：**237 帧 / 218412 条观测，RMS 5.793 px，均值 3.895 px，超 4 px 占比 34.0%**。

**按观测数（能量占比 = 该桶残差平方和占全图平方和）：**

| 桶 | 样本 | 占观测 | RMS | 超 4 px | 能量占比 | 剔除后 RMS |
|---|---|---|---|---|---|---|
| `obs=1` | 48505 | 22.2% | 8.320 px | 71.6% | **45.8%** | 4.836 |
| `obs=2` | 31488 | 14.4% | 8.335 px | 72.5% | **29.8%** | 5.245 |
| `obs=3` | 21819 | 10.0% | 8.305 px | 72.0% | **20.5%** | 5.443 |
| `obs>=4` | 116600 | 53.4% | **1.550 px** | 0.7% | 3.8% | 8.321 |

**决定性事实**：`obs<4` 三个桶占观测 46.6%、占能量 **96.1%**；`obs>=4` 占观测 53.4%、RMS 只有 1.550 px。而 `obs>=4` 的 116600 条**正好等于全局 BA 装配的观测数**（日志「已精化 237 帧 / 15200 点 / 116600 条观测」）⇒ **全图 86722 点里只有 15200 点（17.5%）进得了全局 BA，其余 71522 点从未被任何后端优化过**，它们带着 8.3 px 残差直接进入每次 PnP 与局部 BA。

**按建点来源：**

| 来源 | 样本 | RMS | 能量占比 | 剔除后 RMS |
|---|---|---|---|---|
| `measuredDepth` | 214399（98.2%） | 5.842 px | 99.8% | 1.701 |
| `initialization` | 4013（1.8%） | **1.701 px** | 0.2% | 5.842 |
| `triangulation` | **0** | — | — | — |

`triangulation` 一条都没有 ⇒ 证实交接 §5「`useMeasuredDepth=true` 时三角化分支是死代码」。`initialization` 那 4013 条是全图最干净的一批（1.701 px），因为只有它们被局部 BA 反复精化过。

**按实测深度：**

| 桶 | 样本 | RMS | 超 4 px | 能量占比 |
|---|---|---|---|---|
| `depth<1m` | 3361（1.6%） | **13.293 px** | 56.1% | **8.1%** |
| `depth=1-2m` | 172208（80.8%） | 5.772 px | 35.8% | 78.3% |
| `depth=2-3m` | 28401 | 4.494 px | 22.3% | 7.8% |
| `depth=3-4m` | 1271 | 8.055 px | 60.3% | 1.1% |
| `depth=4-6m` | 987 | 6.279 px | 40.9% | 0.5% |
| `depth>=6m` | 2786 | 5.920 px | 43.5% | 1.3% |

`depth<1m` 单位样本最差（13.3 px，8.1% 能量只用 1.6% 样本）——近距深度读数噪声/遮挡边缘。

**按图像网格（8×6）：** 能量集中在中偏左上——`r1c2` 6.1%、`r2c2` 6.0%、`r1c3` 5.8%、`r1c1` 5.3%、`r2c3` 4.9%、`r2c1` 4.6%（前 6 格 32.7%）；最低是 `r1c5` 3.4%、`r2c5` 2.3%。**不是边缘劣化，是中心特征密集区**。边缘样本少但单桶 RMS 高（`r5c0` 14.5 px，仅 97 样本）。

### 14.3 尺度换算

f≈520 px、深度 1.5 m 时，8.3 px 横向偏差 ≈ **23.9 mm**。纯 VO 的 44.670 mm 与此同量级 ⇒ §0「瓶颈在前端链」得到直接印证：误差不是「某几个坏点」，而是**近一半观测系统性带着 ~24 mm 位置误差**。

### 14.4 由此推出的新任务（按杠杆排序）

- **T7 · 把 `obs<4` 的点纳入全局 BA**（半天到 1 天，最大杠杆）：已把 `kGlobalBaMinObservations = 4` 这个 constexpr 提成配置项 `Optimization.globalBaMinObservations`（默认 4 保持既有行为，R-034），代码下限保护 2（1 次观测的点没有重投影约束）。测 3 与 2 两档，两条序列都跑。
- **T8 · `depth<1m` 近距降权/门限**（半天）：3361 条观测 RMS 13.3 px、能量 8.1%。
- **T9 · 中心区域重投影降权**（1 天）：前 6 格占 32.7% 能量。

---

## 15. T1 期间新增的工程事实

- **Release 构建目录被外部进程锁住时的绕行**：`build/msvc-release/sfc_slam_run.exe` 曾被本机 `Endfield.exe`（pid 26044）持有写句柄，`LNK1104` 反复失败；`tasklist` 看不到，用 Restart Manager（`rstrtmgr.dll` 的 `RmStartSession`/`RmRegisterResources`/`RmGetList`）才查出来。绕行：`build/tmp_build_probe.bat` 单独配 `build/msvc-probe`，只构建 `sfc_slam_run` 目标。**跑数据集用 `./build/msvc-probe/sfc_slam_run.exe`，评测仍用 `./build/msvc/sfc_evaluate.exe`。**
- `cmd /c 'tasklist /FI "..."'` 在 MSYS 下引号会被吃掉，改用 `cmd /c 'tasklist' | grep` 或 `powershell -NoProfile -Command "Get-CimInstance Win32_Process ..."`。
- 新增 `src/system/*.cpp` 要同时改 `CMakeLists.txt` 的 `add_library(sfc_system ...)`（`:215` 附近）与 `sfc_add_test(system ...)`（`:317` 附近）；该文件是 CRLF，用 `node` 逐字节 latin1 读写最稳。

---

## 16. 误差结构的决定性测量（T1 收尾，改变后续方向）

这一节是 T1 跑完之后用既有脚本做的补充测量。结论**推翻了「继续修前端残差」这条路线**，必须优先读。

### 16.1 误差不是漂移，是静态几何畸变

```
node scripts/analyze_keyframe_error.js \
  E:/forwork/FishBot/rgbd_dataset_freiburg2_desk/groundtruth.txt \
  results/probe_fr2_diag_base.txt results/probe_fr2_diag_base.log 5
```

```
全部帧         n= 2244  RMS=32.23 mm  均值=29.23 mm  中位=24.45 mm  最大=70.57 mm
关键帧本身     n=  184  RMS=32.31 mm  均值=29.40 mm  中位=24.53 mm  最大=69.38 mm
关键帧后 0-25% n=  445  RMS=31.73 mm  均值=28.77 mm  中位=23.93 mm  最大=68.32 mm
关键帧后 25-50% n= 561  RMS=32.16 mm  均值=29.25 mm  中位=24.50 mm  最大=65.84 mm
关键帧后 50-75% n= 575  RMS=32.19 mm  均值=29.21 mm  中位=24.43 mm  最大=67.93 mm
关键帧后 75-100% n= 463  RMS=31.73 mm  均值=28.70 mm  中位=24.51 mm  最大=70.57 mm
首个关键帧之前  n=  16  RMS=55.20 mm  均值=55.15 mm  中位=55.51 mm  最大=58.49 mm
误差逐帧变化率 0.02 mm/s（0 表示完全平滑，只有整体偏置）
5 s 窗口 RMS 序列（mm）:
54.7 25.9 30.9 33.3 22.9 17.6 19.4 27.7 17.8 19.2 17.6 20.0 25.3 22.3 36.7 58.2 43.8 22.4 24.6
```

**两个决定性数字**：

1. **误差逐帧变化率只有 0.02 mm/s** —— 98 s 全程累计漂移仅 **2.0 mm**，而 ATE 是 32.23 mm。误差**几乎全部是静态偏置**，不是累积漂移。
2. **关键帧后四个等分段 RMS 全部 31.7–32.2 mm，完全平坦** —— 误差不随「离关键帧多久」变化，直接否掉了「BA 窗口内/外精度断层」「关键帧插入太密/太稀」这类假设。

窗口 RMS 序列的统计：19 个 5 s 窗口，均值 28.44 mm、标准差 11.77 mm、**变异系数 41.4%**，最小 17.6 mm、最大 58.2 mm。有显著的时间结构，但不是单调增长——是**缓变偏置**（y 误差 lag1 自相关 0.999）。

⇒ **任何针对「漂移」「累积误差」「窗口长度」的优化，在本树上都不会有收益。反过来说这也是好消息：误差是可复现、可补偿的系统性畸变，不是随机游走。**

### 16.2 尺度偏差能解释约一半，剩下的要另外找

`node scripts/analyze_scale.js` 给出（8 个时间跨度全部收敛，符合 R-036）：

| 跨度 | 1 帧 | 3 帧 | 5 帧 | 10 帧 | 30 帧 | 60 帧 | 150 帧 | 300 帧 |
|---|---|---|---|---|---|---|---|---|
| 估计/真值 | 0.9688 | 1.0051 | 1.0078 | 1.0065 | 1.0043 | 1.0044 | 1.0064 | 1.0049 |

即真实尺度比 **约 1.005–1.008**（不是「路径长比」那个 1.0109——后者含端点效应）。轨迹点相对质心的半径 RMS 是 **1.850 m**（质心 `-0.266, -0.820, 1.575`；中位半径 1.885 m、最大 2.264 m），所以：

- 尺度 0.6% ⇒ 逐点误差 **11.1 mm**（占 ATE 34%）
- 尺度 1.09% ⇒ **20.2 mm**（占 ATE 63%）

⇒ 尺度偏差贡献 **11–20 mm**，是最大单项，但**解释不了全部 32 mm**。剩下 12–21 mm 是别的几何项。

（fr1 对照：路径长比 **0.9803**，8 跨度收敛到 **0.9445–0.9686 约 0.96** —— fr1 是**压缩 4%**，方向与 fr2 的膨胀相反。这条差异本身说明两序列的深度通道偏差不同号，符合 R-038「逐序列标定」。）

### 16.3 剩下的误差在哪：竖直 y 与姿态倾斜

`node build/analyze_y.js` 给出：

```
y 竖直    RMS 28.52  中位 18.84  最大 77.88   ← 单项最大
z          RMS 15.05  中位 11.34  最大 37.72
合计       RMS 35.20

【竖直 y 的逐帧运动 mm/帧】
  真值增量 RMS 27.734  中位 |Δ| 3.300
  估计增量 RMS 27.782  中位 |Δ| 3.348
  增量误差 RMS 1.397  中位 0.546
  y 加速度 RMS 估计 36.500 vs 真值 36.223 → 比值 1.01

【y 误差结构】
  lag1 自相关 0.999（>0.9 低频漂移；<0.3 逐帧白噪声）
  RMS 28.52  极差 129.20
  112 帧窗口 y 误差均值(mm): 37 → 16 → 8 → -13 → -9 → 9 → 14 → 16 → 22 → 21 → 24 → 24 → 21 → -14 → -38 → -67 → -56 → -3 → 2 → -14
  水平里程 12.86 m，首尾窗口 y 漂移 -51.3 mm

【姿态误差（度）】
  roll  RMS 0.925  均值 -0.363  极差 4.235
  pitch RMS 1.099  均值 0.190  极差 4.297
  yaw   RMS 1.425  均值 -0.395  极差 5.974
  pitch 误差 与 y 误差的窗口相关系数 0.49

【单帧 y 增量误差 >10 mm 的帧数】6 / 2243（占比 0.3%）
```

**y 误差 RMS 28.52 mm 与总 ATE 32.23 mm 同量级，是主导分量。** 而 `y 增量误差 RMS 只有 1.397 mm`（真值增量 RMS 27.7 mm，估计 27.78 —— 比值 1.002）——**逐帧运动估得非常准，误差全部来自极低频的姿态偏置**。pitch/roll 的 1° 量级误差在 12.86 m 行程上投影就是几十毫米量级，且它与 y 误差的窗口相关性 **0.49** 已经直接指出了传导路径。

⇒ **这正好对应任务队列里的 T3（逐段重力常驻）**，而且比原估的上限（4 mm）大得多。T3 原判据「fr2 roll RMS ≤0.5°」在这个数据下是**对的方向**。

### 16.4 由此确定的优先级（取代 §14.4）

| 优先级 | 动作 | 依据 | 预期 |
|---|---|---|---|
| **P0** | **T3 · 逐段重力常驻**（`PoseGraph.gravityPriorEnabled`） | pitch/roll RMS 0.925–1.099°，与 y 误差相关 0.49；y 单项贡献 28.52 mm | 若 pitch/roll 压到 0.5°，y 误差可砍掉大半 |
| P1 | 尺度残差 0.5–0.8%（收敛但非零） | 8 跨度一致；贡献 11–20 mm | 补第二遍深度/尺度联合估计 |
| P2 | T7（obs 门槛）已测完，**不建议改默认** | 残差 RMS −32% 但 ATE 仅 −0.4 mm | 结论：地图自洽 ≠ 轨迹精度 |
| P3 | T8/T9（近距降权、中心降权） | 前端残差已被证明不是主因 | 降级，做不做都行 |
| — | 学习型特征（原 T5）、线特征 | 前端残差不是主因 | 优先级进一步下降 |

### 16.5 一句话

**32 mm 里的 28.5 mm 是竖直方向、极低频、与姿态倾斜强相关的偏置；逐帧增量误差只有 1.4 mm。要继续往下走，必须改的是姿态约束（重力/T3），不是点、不是特征、不是 BA 迭代次数。**

---

## 17. 误差是随机游走，且连通性不是瓶颈（2026-12-01 第二轮，改变后续方向）

§16 定死了「误差在姿态、在竖直方向」，但没说清**误差怎么累积**。本节用四个离线脚本
+ 一个新的在线诊断把这件事做完，结论直接否掉了「靠加粗共视约束换精度」这一整类做法。

### 17.1 尺度、形状、yaw 三条假设依次被排除

| 假设 | 检验 | 结果 |
|---|---|---|
| 尺度有系统性偏差 | `sfc_evaluate --similarity` | 最优尺度比 **0.996787**，放开后 ATE 仅 32.463→31.962 mm（−0.5 mm）。尺度已是好的 |
| 地图有非刚性形变 | 仿射 12 自由度 vs 刚体 6 自由度对齐 | 仿射只多吸收 **16.5%**，奇异值 1.03289/1.00582/0.99350（偏离 1 仅 3.3%/0.6%/0.65%）。不是剪切、不是各轴异尺度 |
| 位移误差是被 yaw 漂移「转」出来的 | yaw 误差序列 vs 位移误差 | yaw 误差 RMS 1.386°，但首尾差仅 **0.43°**、极差 5.14°（来回摆动非累积）；与位移误差相关性仅 **0.23** |

`scripts/analyze_deformation.js`、`scripts/analyze_yaw_drift.js` 是上面两条的载体。

### 17.2 决定性一击：α = 0.52 的随机游走

`scripts/analyze_drift_scaling.js` 用**前缀**（0–T 段各自独立刚体对齐）拟合 `RMS ∝ T^α`：

```
   T(s)  帧数  RMS(mm)  每√帧(mm)
    2.0    61    3.710     0.4750
    5.0   148    5.935     0.4879
   10.0   285   11.413     0.6761
   20.0   497   15.137     0.6790
   50.0   787   20.478     0.7300
   90.0  1979   33.042     0.7428
   98.8  2244   32.230     0.6804
α = 0.5189  R² = 0.96015
```

**α≈0.5 就是随机游走的指纹**（确定性漂移是 1，纯局部抖动是 0）。含义是：

- 误差 `σ√N`，**没有任何系统性偏置可调**——这解释了为什么调 BA 权重、收紧重力 σ、
  改迭代次数这些「找偏置」的手段在 §4 里全军覆没；
- 要压到 5 mm，需把每√帧误差从 0.6556 压到 **0.106 mm/√帧，即 6.2 倍**；
- 唯一有效的两类手段：**增加独立观测/闭合环**打断累积，或**压低单步随机误差**。

`scripts/analyze_locality.js` 给出同一结论的另一面：分段独立刚体对齐后 RMS 从 1 s 窗口的
**4.305 mm** 单调升到全局的 32.230 mm（5 s→10.2、10 s→13.8、20 s→20.6、40 s→23.7）。
姿态时域积分 `dp/dt = δθ × v_true` 的预测（49.795 mm RMS）比实测（32.230 mm）还大、
形状相关只有 0.39 ⇒ 姿态也不是主因，是被平移部分抵消了。

`scripts/analyze_step_unit.js` 试过把横轴换成关键帧：三种横轴拟合一样好
（R² 0.938/0.950/0.945，α 0.483/0.563/0.463），**数据分不出步长单位**，
但三条都落在 α≈0.5，随机游走判定稳。

### 17.3 连通性：图是网状的，但连得很细

新增 `Diagnostics.mapConnectivity`（`src/system/map_connectivity.{h,cpp}`）量
「一个地图点最多把相隔多少个关键帧连起来」。fr2 基线：

```
连通性: 237 关键帧 / 86722 地图点 / 218412 条观测（平均每点 2.52 次）
连通性: 单观测点 48505（55.9%），跨度 ≥ 20 的长程点 550（0.6%），带长程链路的关键帧 182（76.8%）
连通性: 有共享点的帧对 8050，其中间距 ≥ 20 的 3847（47.79%）
连通性:   跨度 0    48505 点 55.9%   跨度 1  15744 点 18.2%   跨度 2-3 11638 点 13.4%
连通性:   跨度 4-7   6830 点  7.9%   跨度 8-15  3090 点  3.6%
连通性:   间距 32-63  1865 对 23.2% 每对 6.28 点    间距 64-127 241 对 3.0% 每对 2.39 点
```

**原本的假设是「优化图是链状，所以漂移不可观测」。数据否掉了它**：47.8% 的帧对间距 ≥20，
76.8% 的关键帧带长程链路——图是**网状**的，BA 看得到长程约束。真正的问题是**连接太细**：
间距 64–127 的帧对平均只共享 **2.39 个点**，且 **55.9% 的点只有一条观测**（对帧间约束零贡献）。

### 17.4 决定性 A/B：加粗网络反而变差

把融合半径从 4 提到 8（首次提为配置项 `LocalMapping.fuseSearchRadiusPixels`，R-034）：

| | 半径 4（基线） | 半径 8 |
|---|---|---|
| **ATE** | **32.463 mm** | **41.687 mm（恶化 28%）** |
| 地图点 | 86722 | 68597 |
| 平均观测/点 | 2.52 | **3.33** |
| 单观测点占比 | 55.9% | **46.8%** |
| 长程点占比 | 0.6% | **1.4%** |
| 关键帧 | 237 | 244 |

**连通性每一项都变好了，精度却差了 28%。** 这是本轮最硬的一条证据：

> 约束密度不是瓶颈，观测**质量**才是。半径 8 多挂上的观测里混进了错挂——邻近但不是
> 同一个物理点的特征被吸进同一个地图点，重投影残差被迫在几个不同表面之间折中。

它同时排除了「靠加粗共视图换精度」的整类做法（放宽融合半径、加长共视窗口、降低 BA
观测门槛都属于这一类，后两者在 §4 里也已各自证伪）。

### 17.5 由此确立的下一步

| 优先级 | 动作 | 依据 |
|---|---|---|
| **P0** | 压低**单步**随机误差：提高每帧 PnP 的有效观测质量（而非数量） | α=0.52，每√帧 0.6556 mm 是唯一可乘的系数 |
| **P0** | 增加**独立**闭环（fr2 全程只成功闭环 1 次） | 随机游走只能靠绝对观测打断 |
| P1 | T3 逐段重力常驻 | 仍有效，但只覆盖 roll/pitch 两个自由度，上限受随机游走限制 |
| — | ~~加粗共视（融合半径/共视窗口/BA 门槛）~~ | **§17.4 证伪** |
| — | ~~尺度二次估计~~ | §17.1 证伪（0.996787） |

### 17.6 一句话

**这 32 mm 是不可调的随机游走（α=0.52、R²=0.96），不是任何一个能拧的参数造成的偏置；
共视网络已经够宽（47.8% 帧对跨 20+ 关键帧），只是每条边太细（2.39 个点），而人为加粗
会让错挂混进来、精度反而掉 28%。下一轮该做的是「让每个观测更准」和「多一次真闭环」，
不是「让图上多几条边」。**

---

## 18. 一句话交给下一轮

**这 32 mm 是不可调的随机游走（α=0.52、R²=0.96）：调 BA 权重、收紧重力 σ、改迭代次数这些「找偏置」的路子已在 §4 全军覆没，因为它们找的东西不存在。共视网络已经够宽（47.8% 的帧对跨 20+ 关键帧），只是每条边太细（间距 64+ 的帧对平均只共享 2.39 个点、55.9% 的点只有一条观测）；而人为加粗（融合半径 4→8）会让错挂混进来，连通性全项变好、ATE 反而恶化 28%（§17.4）。下一轮只有两条路能真正下压：让每个观测更准（每√帧 0.6556 mm 是唯一可乘的系数），或者多拿到几次真闭环（fr2 全程只成功 1 次）。**

> 更完整的误差结构测量见 §16。**

---

## 19. 单观测点补挂观测：机制正确、前提不成立（2026-12-02，第三个被证伪的方向）

§17.4 的结论是「每条边太细（55.9% 的点只有一条观测），但人为加粗会让错挂混进来」。
这一轮直接对着「单观测点」下手，而不是靠调融合半径间接加粗——按 §17.5 的 P0
工作表，这是唯一还没试过的加粗方式。

### 19.1 机制

`g2o_optimizer` / `global_ba` 的点观测门槛都是 **2 起**
（`LocalBaConfig::minObservationsPerPoint`、`global_ba` 的 `minObservations`），
所以 `obs == 1` 的点在整条流水线里**没有任何可优化的残差**——它的位置在建点
那一帧由实测深度和当时位姿冻结，之后再也不会被修正。T1 分桶（§14.2）说这类点
占 22.2% 的观测、**45.8% 的残差能量**（RMS 8.320 px），而 `obs >= 4` 那批的
RMS 只有 1.550 px。

于是新增 `attachDepthPointObservations`：深度直建的点建好后，到共视邻域里
找一条第二条观测挂上去，让它跨过 BA 门槛。实现见
`src/mapping/local_mapper.cpp` 的 `attachPartnerObservations`。

### 19.2 四次 A/B（fr2 全量，串行）

| 实验 | 配置 | 单观测点 | 平均观测/点 | ATE |
|---|---|---|---|---|
| 基线 | — | 55.9% | 2.52 | **32.463 mm** |
| `attach_obs` | 补挂、无深度校验、掩码是 const 快照 | 53.0% | 2.56 | 47.692 mm |
| `attach_obs2` | 补挂、无深度校验、掩码就地更新 | 53.7% | — | 51.331 mm |
| `attach_gate` | 补挂 + 深度门槛 0.05 m（= `LocalFuse` 口径） | **55.9%** | **2.52** | **32.463 mm（逐位等于基线）** |
| `attach_r6` | 再加严搜索半径 30→6 px | 55.9% | 2.52 | 32.463 mm |
| `attach_g20` | 深度门槛放宽到 0.20 m | 55.9% | 2.52 | 32.463 mm |

### 19.3 结论

**深度门槛一开，补挂率直接归零。** 30 px 搜索半径内找到的描述子匹配，其
伙伴帧实测深度反投影出的三维点与本条地图点的距离**几乎全部超过 5 cm**；
放宽到 20 cm 也还是一条都挂不上。也就是说限制不在门槛值上，而在这批点的
邻域里根本没有几何一致的匹配可用：

- desk 场景是**近距离（1.5–4 m）、弱纹理桌面**，30 px 对应 1.5 m 处约
  4.3 cm、4 m 处约 11.5 cm 的横向搜索窗——ORB 描述子在这个窗口里的
  多重命中大多落在同一面墙上相邻的不同纹理块，几何上差几十厘米。
- 无校验时能挂上约 2.9 个百分点的点（53.0% vs 55.9%），但那些匹配里
  混着错挂，把点位置拖偏的量超过了多一条约束赚回来的量（ATE +47% / +58%）。

**「机制正确但前提不成立」**：补挂这条路径本身没写错（连上之后 ATE 逐位回到
基线，说明代码在不该生效时确实没生效），但 desk 场景不提供足够多的「几何
一致的第二条观测」给它用。开关保留、默认关，理由与实测数字写在
`LocalMapperConfig::attachDepthPointObservations` 的 Doxygen 块里（R-034）。

**这条与 §17.4 是同一条结论的两个侧面**：加粗共视网络的所有路径（融合半径、
BA 门槛、显式补挂）都撞在「错挂」这面墙上。§17.5 的 P0 判断因此更硬了——
要让每个观测更准（前端质量），不是让图上多几条边。

### 19.4 附带产出：两个分析脚本 + 一次真正的工具 bug 修复

**`scripts/analyze_step_direction.js`**：把单步误差拆成「方向」与「大小」。
必须**先做 6 自由度刚体对齐**——不对齐直接比方向会得到 87–95° 的假角度
（同期 ATE 只有 32 mm，自相矛盾）。实测（fr2，181 个 ≥20 mm 的步长）：
方向折长度 RMS **6.36 mm（能量的 65.4%）**、大小 4.63 mm（34.6%）。
但方向误差是**缓慢偏移的导数**而非独立噪声：相邻关键帧误差差 7.87 mm 与
自相关 0.9974 换算出的独立增量 7.6 mm 吻合。

**`scripts/analyze_revisit_opportunity.js`**：数真值轨迹「回到之前来过的地方」
的次数，判闭环在物理上是否可能。fr2：184 个关键帧、97.75 s，**回访机会
70 次（38.0%）合并成 3 次事件**，最近的一次只隔 **74 mm**（`KF150-183`
回到 `KF0-23`）。⇒ 闭环有得抓，§17 说的「只成功 1 次」是实现的错，不是
场景没给机会。

**闭环漏斗（`loop_dbg` 实测，`logLevel: debug`）**：外观召回覆盖 96%
（236 次检索里 220 次给出 3 个候选），但 **`minCorrespondences: 60` 这道闸
一个都没放过去**——比值匹配对数 n=658，min 2 / p25 11 / p50 14 / p75 18 /
p90 23 / **max 53**。53 < 60，所以每次都在「匹配对不足」处退出，闭环求解器
根本没被调用过。这条给 T4 一个明确的起点：**先把这道闸降到实测的 p75~p90
（18~23），而不是继续放宽几何门槛**。

**`tools/figures/plot_traj_data.js` 与 `plot_compare_data.js` 的真 bug**（两个文件都有）：
1. Horn 四元数对齐的 4×4 矩阵迹在「只差几十毫米但世界系朝向差几十度」时
   接近 0，幂迭代收敛到**模最大的负特征值**，解出的 R 是任意旋转 ⇒ fr2 上
   量出 **3648.84 mm** 的假 ATE。改成极分解（Newton 迭代 `R ← (R + R⁻ᵀ)/2`）。
2. `sampleAt(gtRows, ts, tol)` 把 `tol`（秒）当成插值参数 `t` 的边界
   （`t < -tol || t > 1 + tol`），而 `t` 按构造恒在 `[0,1]` ⇒ **每个估计帧都被
   硬配上真值**。fr2 真值有 24% 空洞（2940 帧里 696 帧最近邻超过 20 ms、
   最大间隔 11.99 s），硬配的结果是把空洞两侧插到中间，ATE 从 32.230 虚高到
   117.12 mm。改成先算时间戳到两端采样点的最近距离，超过 `tol` 判为无真值。
3. `render_compare.ps1` 的帧数分母写死 633（fr1 的帧数），fr2 画出来是
   「associated 2244 / 633 frames」。改成读 `<prefix>_cmp.json` 的 `totalFrames`。

修好之后两条脚本与 `sfc_evaluate` 对得上：fr2 **32.22 mm**（评测器 32.230）、
fr1 **60.48 mm**（评测器 61.737，差 1.3% 来自对齐实现差异，同量级可比）。

### 19.5 复现命令

```bash
# 单观测点补挂（四次 A/B）
bash build/probe_conn.sh attach_gate 's#^  useMeasuredDepth: true#  useMeasuredDepth: true\n  attachDepthPointObservations: true\n  attachDepthMismatchMeters: 0.05#'

# 单步误差方向拆分 / 回访机会 / 闭环漏斗
node scripts/analyze_step_direction.js   <GT> results/probe_fr2_conn_base.txt
node scripts/analyze_revisit_opportunity.js <GT> results/probe_fr2_conn_base.txt
grep "N vs N 比值匹配" results/probe_fr2_loop_dbg.log | grep -oE "只有 [0-9]+ 对" | grep -oE "[0-9]+" | sort -n

# 图（两张轨迹图 + 两张点云图，两个数据集）
node tools/figures/plot_traj_data.js    "$GT" results/probe_fr2_plot_fr2.txt build/fig_fr2
node tools/figures/plot_compare_data.js "$GT" results/probe_fr2_plot_fr2.txt build/fig_fr2
powershell -NoProfile -File tools/figures/render_result.ps1  -Prefix build/fig_fr2 -Log results/probe_fr2_plot_fr2.log -Out results/fig_result_fr2.png
powershell -NoProfile -File tools/figures/render_compare.ps1 -Prefix build/fig_fr2 -Out results/fig_compare_fr2_new.png
./build/msvc-release/sfc_dense_map.exe config/tum_freiburg2_desk.yaml --trajectory results/probe_fr2_plot_fr2.txt --out results/dense_fr2_new.ply --preview results/dense_fr2_new --voxel 0.01 --pixel-stride 2 --min-observations 2 --min-neighbours 6 --max-points 400000
powershell -NoProfile -File tools/figures/render_pointcloud.ps1 -Csv results/dense_fr2_new.csv -Out results/fig_dense_fr2_new.png
node tools/figures/make_pointcloud_viewer.js results/dense_fr2_new.csv results/dense_fr2_viewer.html "SFC-SLAM_v2 稠密点云 · fr2_desk"
```

### 19.6 一句话

**补挂观测这条路是对的、也写对了，但 desk 场景不提供可用的第二条观测：
深度门槛 0.05 m 一开就一条都挂不上（放宽到 20 cm 也一样），无门槛时挂进来
的错挂把 ATE 从 32.5 推到 47.7~51.3 mm。§17.4「加粗会引入错挂」由此得到
第二次独立验证。真正剩下的杠杆是 §19.4 找到的那个——闭环的
`minCorrespondences: 60` 把实测最多 53 对的候选全挡在门外，闭环求解器
从未被调用过。**


---

## 20. 本轮产物清单（2026-12-02）

### 20.1 图（两个数据集各两张 + 交互点云）

| 文件 | 内容 |
|---|---|
| `results/fig_compare_fr2_new.png` | fr2 vs 真值：俯视/侧视叠加、逐帧 ATE、累积里程、误差分布（1600×1240） |
| `results/fig_result_fr2.png` | fr2 单图结果：按时间着色轨迹 + 逐帧误差 + 分段耗时 |
| `results/fig_dense_fr2_new.png` | fr2 稠密点云俯视 + 侧视（1 cm 体素、385486 点、包围盒 12.73×7.29×11.78 m） |
| `results/dense_fr2_viewer.html` | fr2 交互点云（7.36 MB、自包含、可拖动旋转/滚轮缩放/切着色） |
| `results/fig_compare_fr1_new.png` | fr1 vs 真值（同布局，624/633 关联、ATE 60.48 mm） |
| `results/fig_result_fr1_new.png` | fr1 单图结果 |
| `results/fig_dense_fr1_new.png` | fr1 稠密点云（368207 点、包围盒 5.79×4.24×3.16 m） |
| `results/dense_fr1_viewer.html` | fr1 交互点云（7.03 MB） |

点云 PLY：`results/dense_fr2_new.ply`（4625822 点）、`results/dense_fr1_new.ply`（1841035 点）。

### 20.2 代码改动（全部默认关 / 不改既有行为）

| 文件 | 改动 |
|---|---|
| `src/io/diagnostics_settings.h` | 新增（T1，b13 已记） |
| `src/system/frontend_residuals.{h,cpp}` + `frontend_residuals_log.cpp` | 新增（T1） |
| `src/map/map_point.h` | `MapPointSource{kUnknown,kInitialization,kMeasuredDepth,kTriangulation}` + `source()/setSource()` |
| `src/mapping/local_mapper.h` | `attachDepthPointObservations=false`、`attachDepthMismatchMeters=0.05`、`TriangulationSummary{depthPointsWithPartner,depthPartnerObservations}` |
| `src/mapping/local_mapper.cpp` | `attachPartnerObservations` + `tryDepthPoint` 掩码就地更新 + `commitDepthPoint` 补回 |
| `src/io/settings.{h,cpp}`、`src/system/module_configs.cpp` | 两个新键的 optional 读取与投影 |
| `src/system/system_mapping.cpp:129` | 建图 debug 日志加「补挂 N 条 / M 点」 |
| `tools/figures/plot_traj_data.js` | 极分解替换 Horn + `sampleAt` tol 修正 |
| `tools/figures/plot_compare_data.js` | 同上 + `totalFrames` 字段 |
| `tools/figures/render_compare.ps1` | 帧数分母改用 `totalFrames`、底注改「polar decomposition」 |

### 20.3 测试状态

`ctest --test-dir build/msvc` 全绿；本轮单独复核：`test_mapping` **153/153（22 套件，42.9 s）**、
`test_io` **139/139（10 套件）**、`test_system` **66/66（9 套件）**。

### 20.4 下一步（给下一轮）

| 优先级 | 动作 | 依据 | 已知数字 |
|---|---|---|---|
| **P0** | 把 `LoopClosure.minCorrespondences` 从 60 降到实测 p75~p90（18~23），先让闭环求解器真的跑起来 | §19.4 漏斗：候选覆盖 96%，卡在匹配对数（max 53 < 60） | 回访机会 70 次 / 3 次事件，最近 74 mm |
| P0 | 每次闭环成功后测 ATE 变化，确认它不是负收益 | 放宽几何门槛（§4）已是负收益，要区分「召回不足」与「求解质量」 | `loop_relax` 曾 65.106 mm |
| P1 | T6 fr1 深度系数（fr1 尚无 `depthScaleCorrection`） | fr1 ATE 61.737 mm 一直没动 | 扫描 4900/4950/4980/5000/5020 |
| P1 | T3 逐段重力常驻 | 只覆盖 roll/pitch，上限受随机游走限制 | §4 已证伪 σ 收紧，但「常驻」不等于「收紧」 |
| — | ~~单观测点补挂~~ | **§19 证伪**：深度门槛一开补挂率归零 | 0.05/0.20 m 都逐位等于基线 |
| — | ~~加粗共视（融合半径/共视窗口/BA 门槛）~~ | §17.4 证伪 | `fuse8` 41.687 mm |

---

## 21. 决定性发现：基线 32.5 mm 是 2.96σ 的离群值，本项目所有 A/B 结论都需重新解读（2026-12-02）

### 21.1 现象

`Camera.depthScaleCorrection` 从 0.9625 改到 0.9620 或 0.9630（±0.05%），
fr2_desk 的 ATE 从 **32.463 mm** 变成 **38.902 / 51.209 mm**。继续扫，得到
一个完整的分布（全部串行、单次运行、配置见 `build/probe_fr2_kn*.yaml`）：

| depthScaleCorrection | ATE (mm) | ATE 中位 | ATE 最大 | KF |
|---|---|---|---|---|
| 0.9600 | 42.96 | 29.79 | 129.1 | 237 |
| 0.9605 | 41.67 | 26.02 | 97.1 | 237 |
| 0.9615 | 48.39 | 32.68 | 133.7 | 236 |
| 0.9620 | 38.90 | 32.50 | 100.7 | 238 |
| 0.9622 | 41.72 | 29.55 | 93.3 | 237 |
| 0.9624 | 41.42 | 29.73 | 98.8 | 237 |
| **0.9625（基线）** | **32.46** | 24.37 | 67.8 | 236 |
| 0.9626 | 52.73 | 31.72 | 125.7 | 237 |
| 0.9628 | 50.62 | 34.17 | 113.4 | 237 |
| 0.9630 | 51.21 | 27.81 | 129.7 | 238 |
| 0.9635 | 47.26 | 30.31 | 136.2 | 237 |
| 0.9645 | 43.22 | 39.54 | 78.3 | 236 |
| 0.9655 | 44.80 | 29.74 | 136.7 | 237 |
| 0.9665 | 43.94 | 40.48 | 81.1 | 237 |

**13 个扰动点：均值 45.30 mm、标准差 4.34 mm、范围 38.90～52.73 mm。
基线 32.46 mm 落在 −2.96σ，没有第二个点接近它。**

同样的性质在另一个参数上复现：`ORBExtractor.nFeatures` 995 / 1000 / 1005
（扰动 0.5%）分别得 **61.87 / 32.46 / 36.84 mm**。

### 21.2 这**不是**随机性没控住

同一配置连跑两次逐字节相同：
```
cmp results/probe_fr2_repro_a.txt   results/probe_fr2_conn_base.txt   → 相同
cmp results/probe_fr2_repro_b.txt   results/probe_fr2_conn_base.txt   → 相同
cmp results/probe_fr2_repro_a.txt   results/probe_fr2_repro_b.txt     → 相同
```
两次 wall 分别是 251 s 和 290 s（CPU 负载抖动不影响结果），ATE 都是 0.032463。
所以这是**确定性混沌**：没有随机数，但离散分支把浮点扰动放大到了全局。

### 21.3 分叉点在 KF19

把两条轨迹按关键帧序列对齐：**第 17 个关键帧（id 19）** 在 `0.9624` 下
`1311868172.463` 秒被判定为关键帧、在基线（0.9625）下是 `1311868172.499` 秒，
**相差 0.036 秒（1 帧）**。此后 236 个关键帧的时序整体错开、再没合流，
轨迹在 253 帧后偏差超过 5 mm，最终相差 31.4 mm。

机制：深度缩放改变反投影点的位置 → 内点比例与视差刚好跨过
`keyFrameMinInlierRatio: 0.25` / `keyFrameMinParallaxDeg: 2.0` 的判定线 →
这一帧「是/不是」关键帧 → 地图生长的时间轴整体平移一帧 → 后续所有共视、
三角化、BA 的输入都不一样。

### 21.4 对既有结论的影响

**§3.4 的「深度通道扫描」需要重新解读。** 原文写「极值 5190–5200 ⇒ 实测深度
比真值大 3.8%」，但那次扫描是每档只跑一次。用本节的分布尺度（σ = 4.34 mm）
去衡量，原文里 `5150→51.199`、`5200→41.476`、`5250→54.439` 之间的差异
**大部分落在混沌散布范围内**，不能直接归因于深度系数。唯一还站得住的是
**量级**：4800（151 mm）与 5190（33.9 mm）差了 4.5 倍，远超 4 mm 的散布，
所以「深度通道整体偏大」这个定性结论仍然成立。

**§4 的「已证伪清单」同理。** 那些实验大多数是「改一个参数、跑一次、
看 ATE」，当效应量小于 5 mm 时，量到的主要是混沌采样。清单里真正可信的是
**量级超过 10 mm 的负收益**（重力 σ 0.5→113 mm、深度 σ 0.02→103 mm、
`segmentFirst: true`→88 mm、闭环放宽→65 mm 等），这些不可能是采样造成的。
而「基线 79.0 → 某某 82.3」这种 3 mm 级别的差异，按本节尺度只能说「无结论」。

**§17 的随机游走结论与本节不矛盾，且互补**：α=0.52 的随机游走描述的是
「误差随帧数怎么增长」，本节描述的是「同一条序列在不同浮点扰动下最终落在
哪条分支上」。前者决定了发散的速率，后者决定了每次发散的终点。两者都指向
同一个工程结论——**要让每个观测更准**（§17.5 的 P0），因为观测精度同时压低
发散速率和分支敏感度。

### 21.5 新增工具：`scripts/stability_probe.js`

用来把上述采样摊开，避免再把混沌当信号。

```bash
# 生成扰动计划（只打印命令，不执行、不改原配置）
node scripts/stability_probe.js plan fr2 depthScaleCorrection 0.9625 0.0005 4 kn

# 逐个跑（必须串行）
bash build/probe_conn.sh kn0.9620 's#^  depthScaleCorrection: 0.9625#  depthScaleCorrection: 0.9620#'

# 汇总 + 判据
node scripts/stability_probe.js report fr2 kn
```

判据（脚本内置）：邻域 ATE **中位数** ≤ 最小值 × 1.25、且关键帧数跨度 ≤ 2。
只看最小值会被混沌骗——本节 13 个点里正好只有一个跑到 32.46。

**注意**：`sfc_evaluate --out` 落盘的是报表文本（`== 轨迹评测：xxx ==` 开头、
逐行「键 : 值 单位」），**不是 JSON**，虽然扩展名是 `.json`。脚本按行解析。

### 21.6 下一步的硬性要求（给下一轮）

1. **任何精度 A/B 必须报告邻域分布**，不能只报单点。最小做法：
   在目标参数 ±1 档上各跑一次，报 3 个值里的中位数。
2. **效应量小于 5 mm 的结论一律不作数**，除非在 ≥5 个扰动点上重复。
3. **要看分支敏感度就从 KF19 附近看**：那是 fr2 第一个分叉点，
   全序列的关键帧判定都在那里分流。
4. 如果目标真的是毫米级，**降低分支敏感度本身就是一个优化目标**：
   让关键帧判定、匹配 argmin 这些离散决策带一点平滑（例如视差/内点比例
   接近阈值时保留两帧、或对匹配做 soft-argmin），能让整条轨迹对扰动不敏感，
   这比继续调 BA 权重更接近「毫米级」的定义。

### 21.7 分支敏感度的直接影响面：关键帧插入判定

§21.3 指出分叉点是「某帧到底算不算关键帧」。直接验证这个机制：

把 `minFramesBetweenKeyFrames` 与 `maxFramesBetweenKeyFrames` 都设成 15（**消灭
视差闸门的作用，让插帧变成纯时间节律**），再在 `depthScaleCorrection`
0.9620 / 0.9625 / 0.9630 上各跑一次：

| 配置 | depthScaleCorrection | ATE (mm) | KF |
|---|---|---|---|
| 基线（自适应插帧） | 0.9620 | 38.90 | 238 |
| 基线 | 0.9625 | **32.46** | 236 |
| 基线 | 0.9630 | 51.21 | 238 |
| **规律插帧 15** | 0.9620 | 59.42 | 196 |
| **规律插帧 15** | 0.9625 | 47.64 | 197 |
| **规律插帧 15** | 0.9630 | 46.56 | 197 |

两个结论，方向相反，都很重要：

1. **规律插帧确实降低了分支敏感度**。逐关键帧对比时间戳：自适应插帧在
   **slot 17（KF19）** 就分叉（§21.3），规律插帧到 **slot 125** 才出现第一处
   不同，前 125 个关键帧的时间戳逐位相同。也就是说混沌被推迟了 7 倍。
2. **但 ATE 没有变好**（47.6 vs 32.5）。规律插帧扔掉了视差闸门的自适应收益——
   真正有平移时才插帧，基线张得开、三角化更准。

⇒ **「降低 ATE」与「降低分支敏感度」是两个不同的目标，需要分别优化。**
规律插帧只完成了后者。要同时做到，得保留自适应收益而消除硬阈值：让视差闸门在
阈值附近**平滑过渡**（例如视差在 1.6°–2.4° 之间时用概率/滞回决定插入），
而不是 1.99° 否决、2.01° 放行。

### 21.8 一个被排除的假设：残余尺度偏差

怀疑「32 mm 误差里有多少是整体尺度没配准」，用 `--similarity` 做诊断
（R-035：只作诊断、不进验收）：

```
尺度诊断 : 最优尺度比 0.996787
          （放开尺度后 ATE RMSE 0.031962 m）
```

放开尺度只把 32.463 降到 31.962 mm（−1.5%），尺度比 0.9968 说明残余尺度偏差
**0.32%**，远小于当初量到的 3.8%。⇒ 尺度通道已经基本吃干净，剩下的 32 mm
不是尺度问题。这与 §17.4 的结论一致：误差的主体是低频随机游走，不是单尺度偏差。

补充佐证：把 2244 个关联帧按窗口分（每窗 150 帧 ≈ 5 s）算对齐后 RMS，
误差不是单调增长的——0–150 帧 54.5 mm → 750–900 帧降到 **17.8 mm** →
1650–1800 帧又回到 54.7 mm → 最后 60 帧 24.5 mm。这条曲线与「随机游走 + 闭环
把末段拉回来」的形状吻合，而不是「起点准、越跑越偏」的累积漂移。

### 21.9 随机游走标度律的检验

§17 结论是误差按 α=0.52 增长，接近随机游走（SQRT）。如果这个机制成立，
不同配置的 ATE 应该满足 `ATE ≈ c · sqrt(nKF) · RPE`（RPE 是单步增量）。

用 106 份历史评测结果检验（包含所有 `results/eval_fr2_*.json`）：

| 统计量 | 值 |
|---|---|
| 比值 `ATE / (sqrt(nKF)·RPE)` 的 p10 / p50 / p90 | 0.98 / 1.91 / 2.30 |
| 拟合系数 c（中位数） | 1.910 |

**比值分布跨 2.3 倍**，标度律只对到数量级，不能当预测公式用。原因有两层：

1. RPE 是**平滑后**的（§2.1 压低 2.3 倍），而 ATE 几乎不受平滑影响。
   用平滑后的 RPE 去预测未平滑的 ATE，本身就差着这个因子。未平滑的两个样本
   （`nosm` 32.6 mm / RPE 4.90、`iter60` 88.5 mm）里，`nosm` 的比值是 0.43，
   正好偏离得最远——这不是标度律错，是两边口径不一致。
2. 闭环、重力先验等全局约束会在末段把误差拉回，打破纯随机游走。

⇒ **标度律只能用来定性判断「改这个会不会同步改变 nKF 与 RPE」**，不能用来
推算改完的 ATE。R-036 要求的「区分尺度偏差与逐帧抖动」在这里落实为：
报 ATE 时必须同时报 nKF 与 RPE，否则读者无法判断 ATE 的变化是哪个通道引起的。

### 21.10 本轮唯一站得住的结论

在上述所有噪声之下，只有一件事的效应量远超混沌散布：

> **`depthScaleCorrection` 这个参数本身是有效的。** 未标定时 fr2 是
> 151.15 mm（depthScale 4800）到 33.9 mm（5190），跨度 **117 mm**，
> 是同参数邻域散布（σ = 4.34 mm）的 27 倍。标定把 ATE 从「100+ mm 量级」
> 拉进「30–50 mm 量级」，这是真实的、可复现的收益。

其余所有参数调整（重力 σ、BA 迭代数、深度核、闭环门槛、特征数、共视窗口……）
的效应量都在 0–15 mm，与 σ=4.34 mm 的混沌散布同量级或更小。**它们不是无效，
而是被混沌掩盖了——在没有降低分支敏感度的前提下，无法用单次 A/B 分辨出来。**

---

### 21.11 滞回：实测只压掉 30%，且原因不在 c2/c3

按 §22 P0-1/P0-2 给关键帧判定的三道硬比较加滞回，逐项验证：

| 配置 | 5 点邻域均值 | σ | 最小 | 最大 | 跨度 |
|---|---|---|---|---|---|
| 基线（无滞回） | 46.53 | **6.08** | 38.90 | 52.73 | 13.83 |
| 仅 c4 视差滞回 0.4° | 42.95 | **3.76** | 38.82 | 46.56 | 7.74 |
| c2 + c3 + c4 三处滞回 | 42.95 | 3.76 | 38.82 | 46.56 | 7.74 |

**第三行与第二行逐位相同**——c2/c3 的滞回在实际序列里是空操作。

原因从判定漏斗直接看出来（`results/probe_fr2_loop_dbg.log`，2703 次不插入）：

```
2317  不插入：跟踪已变弱，但距上一关键帧的帧数不足   （kTooSoon）
 386  不插入：相对参考帧的视差不足                    （kTooLittleParallax）
```

- c2（`trackedRatio < 0.9`）几乎每帧都成立——跟踪比例远低于 0.9，不在带内抖动。
- c3（`inlierRatio < 0.25`）几乎从不触发——内点比例远高于 0.25。
- **只有 c4 的视差卡在阈值附近**，386 次否决全部来自它。

所以真正决定插帧时机的是视差闸门，c2/c3 只是常态通行的门。c2/c3 的滞回
代码保留（默认关，有单测），但在 fr2_desk 上没有可优化空间。

**σ 从 6.08 降到 3.76（−38%），均值从 46.53 降到 42.95（−3.6 mm）**，
但最优值从 32.46（那是 −2.96σ 的运气）变成 38.82。也就是说滞回换来的是
「稳定在 43 mm 左右」，不是「更接近 32 mm」。

### 21.12 一个必须说清的事实：ATE 是随机游走的累加，但 RPE 与 ATE 的「吻合」是巧合

`RPE 平移 2.15 mm` × `sqrt(237 关键帧)` = **33.1 mm**，而 ATE 是 32.46 mm，
吻合到 2%。看起来像是随机游走的教科书结论，但**这个吻合不能当证据**：

| 配置 | ATE | RPE 平移 | sqrt(237)·RPE | 比值 |
|---|---|---|---|---|
| 平滑后 | 32.5 mm | 2.15 mm | 33.2 mm | **0.98** |
| 未平滑 | 32.6 mm | 4.90 mm | 75.5 mm | **0.43** |

同一条轨迹、ATE 几乎不变，只把平滑关掉，RPE 就涨了 2.3 倍，比值从 0.98 掉到
0.43。⇒ **0.98 是 2.3 × 0.43 ≈ 1 的巧合**，不是物理关系。平滑把高频抖动压掉
（RPE 掉 2.3 倍）却不改变低频漂移（ATE 不动），而 `sqrt(N)·RPE` 用的是被压过的
RPE。要谈标度律必须用**未平滑**的 RPE，那时比值 0.43——误差增长比纯随机游走
（0.98）慢，说明局部 BA 与闭环确实回收了一部分，只是回收得不多。

下面这条推论仍然成立，且不依赖上面的数字：**fr2 的误差没有系统性成分**
——放开尺度只降 1.5%（尺度比 0.9968）、`globalBaMinObservations` 从 4 降到 2
让地图重投影 RMS 从 5.79 px 降到 3.95 px 而 ATE 只动 0.4 mm、闭环只有 1 次
真实回访且已抓到。剩下的就是逐帧位姿误差的累积。

### 21.13 毫米级在这个数据集上意味着什么

要在 fr2_desk（路径 18.85 m、237 个关键帧）上达到 ATE 1 mm，
需要 RPE ≈ 1 / sqrt(237) ≈ **0.065 mm**，即单步相对误差 **0.08%**。
当前是 2.7%（平滑后）/ 6.1%（未平滑）。差 30–70 倍。

公开基准上 ORB-SLAM2 的 TUM-RGBD 结果是 fr2_desk ≈ 17 mm、fr1_desk ≈ 16 mm，
本项目的 32.46 mm / 61.74 mm 分别差 1.9 倍和 3.9 倍。**fr1 的差距才是主战场。**

所以现实的目标分两级：
- **可达**：fr2 到 20 mm 量级、fr1 到 25 mm 量级（靠降 RPE + 抓闭环）。
- **不可达**：1 mm。不是工程问题，是 TUM fr2_desk 的数据质量（深度 3.8% 系统
  偏差、真值 24% 空洞、单目级纹理）不支持这个精度。

---

## 22. 下一轮该做什么（按证据强度排序，2026-12-02）

> **状态更新（12-02 收盘）**：P0-1（视差滞回）与 P0-2（`maxTrackedRatio` 滞回）**已实现并实测**，
> 结论是「只有 c4 有用，σ 从 6.08 压到 3.76 mm，还不够」——详见 §21.11。
> P0-3（匹配 soft argmin）与 P1、P2 尚未开始。**下一轮从这里接着走。**

### P0 · 降低分支敏感度（这是通往毫米级的前置条件，不是可选项）

§21 证明：**只要离散分支还在，任何 <10 mm 的优化都测不出来。** 所以先修
「测不出来」这件事，再谈精度。

具体做法（按风险从低到高，前两条都不改验收口径）：

1. ~~**给视差闸门加滞回**~~ **（已完成，12-02）**。
   实现：`KeyFrameDecisionConfig::parallaxHysteresisDeg = 0.0`（默认关，R-034）；
   `KeyFrameDecisionInput` 回填 `parallaxGateOpen`，`KeyFrameDecision` 输出新状态；
   `System::Impl` 持有三个状态位跨帧传递。配置链：`Tracking.keyFrameParallaxHysteresisDeg`
   → `configs.keyFrameDecision` → `system_frame.cpp`。
   实测（0.4°）：邻域 σ **6.08 → 3.76 mm**（−38%），均值 46.53 → 42.95 mm。
   **但没到 2 mm 的判据**。单测 `test_keyframe_decision_hysteresis.cpp`（12 例）覆盖。

2. ~~**`maxTrackedRatio` 同样加滞回**~~ **（已完成，但是空操作）**。
   `trackedRatioHysteresis` / `inlierRatioHysteresis` 都已实现并有单测，
   **但在 fr2_desk 上逐位等于只开 c4 的结果**——判定漏斗里 2317 次 `kTooSoon`、
   386 次 `kTooLittleParallax`，c2 几乎每帧成立（不在带内抖）、c3 几乎不触发
   （内点比例远高于 0.25）。**只有 c4 真的卡在阈值附近。**
   代码保留（默认关、有单测），不要再指望它有收益。

3. **匹配的 argmin 换成 soft**（1–2 天，风险中等，**未做，这是下一轮的首选**）。
   `matching.cpp` 的 `assignProposals` 用 `stable_sort` 按 distance 排序后
   贪心分配；距离接近的两个候选谁先谁后，是纯粹的浮点顺序。改成「距离差小于
   `tieBreakMargin` 时优先选「上一帧也被选中的那个」」，把当前帧的选择与历史
   绑定，减少单帧浮点抖动的影响。

4. **规律插帧只能推迟分叉，不能降 ATE**（已试，12-02）。
   `minFramesBetweenKeyFrames = maxFramesBetweenKeyFrames = 15` 让分叉从 slot 17
   推迟到 slot 125（**前 125 个关键帧时间戳逐位相同**），但 ATE 从 32.46 变 47.64 mm。
   ⇒ **「降 ATE」与「降分支敏感度」是两个目标**，规律插帧只完成后者，不能单独用。
   但它证明了「分叉确实由插帧判定驱动」这条因果链。

判据：同一参数邻域（`depthScaleCorrection` ±2 档）的 ATE **σ 从 4.34 mm 降到
2 mm 以内**，且中位数不劣化。这是可以明确验证的。**当前最好成绩 3.76 mm。**

### P1 · 在稳定化的基础上重扫参数（1–2 天）

一旦 σ 降到 2 mm 以内，之前被混沌掩盖的那些参数才变得可测。优先重扫：

- `Optimization.depthSigmaMeters`（0.005 至今没在稳定基准上验过）
- `Optimization.gravitySigmaDegrees`（2.0 / 1.5 的差被 41.1 mm 的结果掩盖过）
- `Tracking.maxTrackedRatio`（0.9 是「跑满的边界」，加滞回后可以试 0.85/0.95）
- `LocalMapping.maxReprojectionError`（4.0，从未单独扫过）

### P2 · 观测精度本身（§17.5 的原始 P0，仍然有效）

即使分支稳定，α≈0.5 的随机游走也意味着「每个观测更准」是唯一的长期出路。
按 §17.5 的清单：亚像素匹配（`cv::cornerSubPix` 已经在 extract 里？需确认）、
金字塔层选择、PnP 的鲁棒核与阈值。

### 不要做的事（本轮新增的负面结论）

- **不要再在闭环召回上花时间**。基线已经抓到 fr2 唯一的真实回访
  （KF214→KF2，108 内点，漂移 0.085 m）；把 `minCorrespondences` 从 60 降到 23
  会多出 6 次全是误匹配的环（`KF28→KF13` 内点只有 17），ATE 从 32.46 恶化到
  53.25 mm。`minKeyFrameGap` 抬到 30 只留 2 次、ATE 36.01 mm，仍然更差。
  ⇒ **闭环召回不是瓶颈，是已经做对了的部分。**
- **不要再试「补挂观测」**（§19：深度门槛一开就挂不上，放宽到 20 cm 也一样）。
- **不要再单独调 `depthScaleCorrection`**。它的最优值不可复现（§21），
  应该固定在一个有物理依据的值（实测 3.8% 偏差 → 0.9625），
  把精力放在降低敏感度上。
- **不要再试线特征加入观测约束**（§24.3）。四种残差公式全试过：
  点到端点投影线（持平）、解释平面法向（持平）、点线距离权 1.0（**恶化 28%**）、
  权 0.25（**恶化 70%**）。根因不是公式，是深度通道：参考端点来自深度反投影，
  3.8% 偏差在 2 m 处是 7.6 cm，回投 19.95 px，端点的**匹配噪声只有 3.02 px**，
  差 6.6 倍。**深度通道不改进，线特征这条路走不通。**
- **不要指望学习型特征**，至少现在不行（§24.1）：本机 python 是 Store stub、
  OpenCV 无 dnn、无 onnxruntime、模型站不可达。要做先解决环境，不是写代码。
- **不要放开内参**（§24.4）。`refineFocalLength` 实测 fx×0.999170、
  RMSE 5.7931→5.7881 px——标定是对的。代码保留为诊断（`Diagnostics.focalRefinement`，
  默认关、只报不写）。

## 23. 单观测点进局部 BA：机制可行，但让系统更不稳定

按当时的 P1-1（现已从 §22 移除，§22 只剩 P0/P1/P2）实现 `LocalMapping.baAllowSingleObservationPoints`（默认关）。
打开时 `LocalBaConfig::minObservationsPerPoint` 强制为 1，`collectPoints` 放行
「观测 1 次但那一帧在该像素有实测深度」的点——纵向自由度由 `DepthXyzEdge` 钉住。

fr2_desk 邻域对照（4 点 vs 基线 5 点）：

| 组别 | n | 均值 | σ | 最小 | 最大 |
|---|---|---|---|---|---|
| 基线（仅 pts>=2） | 5 | 46.53 | **6.08** | 38.90 | 52.73 |
| 放行 pts>=1 | 4 | 48.45 | **12.55** | 30.04 | 57.85 |

**σ 翻了一倍（2.06×），均值还差 1.92 mm。** 单点 `ba1_0.9630 = 30.04 mm` 比基线
最好值 32.46 还好，但这是 4 个点里唯一一个，其余是 51.47 / 54.45 / 57.85。
按 §21.6 的判据（效应量必须超过邻域 σ），这条改动**不进验收**。

原因：单观测点在重投影上仍然只有一维约束（深度边），把它放进 BA 相当于给
求解器一个半自由的变量。55.9% 的点一起动，Hessian 的条件数变差，不同分支
之间的分叉被放大——σ 从 6.08 涨到 12.55 正是这个放大。

代码保留、默认关（`config/*.yaml` 里 `baAllowSingleObservationPoints: false`），
`test_local_ba` 的单测覆盖了「无深度的单观测点仍被拒」这条边界。

---

## 24. 新一轮（2026-12-02）：线特征 / 深度学习特征 / 动态场景 / 自适应内参

§23 之后用户提了五项需求，本节记录结论。**五项里有三项是负结论**，
不要让下一轮重复走。

### 24.1 深度学习特征：本机不具备条件，不是「不值得做」

结论是「跑不了」，不是「不该做」。逐项核实：

| 依赖 | 状态 |
|---|---|
| Python | `python3` / `python` 都是 Windows Store 的 stub，`pip`、`conda` 都没有 |
| OpenCV dnn | `opencv_modules.hpp` 只有 CALIB3D / CORE / FEATURES2D / FLANN / IMGCODECS / IMGPROC / ML / OBJDETECT / PHOTO / STITCHING / VIDEO / VIDEOIO，**没有 dnn** |
| onnxruntime | 未安装 |
| 下载 | `huggingface.co`、`raw.githubusercontent.com` 均返回 000（不可达） |
| vcpkg | `/c/dev/vcpkg/vcpkg.exe` 在，可加 `opencv[dnn]`，但要**重编 OpenCV**（当前 20–40 分钟量级） |

要做这条路，第一步是 `vcpkg install opencv4[dnn]` 重编，再想办法把模型权重弄进来。
在拿到这两样之前，任何 SuperPoint/LightGlue 的 A/B 都无从谈起。

### 24.2 动态场景：fr3_walking_xyz 已跑通，ATE 251.95 mm

数据集 `E:/forwork/FishBot/datasets/fr3/rgbd_dataset_freiburg3_walking_xyz`（862 rgb / 836 depth / 2887 GT，28.83 s，GT 轨迹长 6.62 m）。
配置 `config/tum_freiburg3_walking_xyz.yaml`：内参 `fx 535.4 / fy 539.2 / cx 320.1 / cy 247.6`（TUM fr3 标定），
`depthScaleCorrection: 1.0`（**跨序列复用被 R-038 禁止，先取中性值**）。
探针 `build/probe_fr3.sh <名字> ["sed 表达式"]`（注意 EXTRA 的 sed 跑在 Diagnostics 段追加**之前**，
想改 Diagnostics 字段会静默失效——见 §11）。

`walk_baseline`：wall 58 s、827 帧全跟踪成功、80 关键帧 / 24738 点。

| 指标 | 值 |
|---|---|
| ATE RMSE | **0.251952 m** |
| ATE 均值 / 中位 / 最大 / σ | 0.224914 / 0.180228 / 0.487321 / 0.113550 m |
| RPE 平移 / 旋转 | 0.008867 m / 0.491443° |
| 闭环 | 3 次全接受：KF24→KF3（内点 63、0.031 m）、KF32→KF13（51、0.042 m）、KF62→KF11（54、**0.340 m**，最大修正 0.360 m / 5.44°） |

分时段中位误差：0–5 s 242.5 mm、5–10 s 326.7、10–15 s 353.8、15–20 s **106.0**、20–25 s 285.4、25–30 s 247.3。

**读法（重要）**：fr3_walking 是「相机基本静止、两人在镜头前走动」的序列——
GT 包围盒只有 0.94×0.82×1.15 m，估计包围盒 0.98×0.74×0.82 m。
所以 251.95 mm **不是相机运动漂移**，而是动态物体产生的错误特征/点被当成静态结构。
当前系统没有任何动态剔除，这是唯一一个「误差来源与 fr1/fr2 完全不同」的数据集，
适合用来验证动态剔除，**不适合**用来衡量静态精度。

### 24.3 线特征：四种残差公式全部 A/B，全部不能进验收

代码已完整落地（见 24.5），但**四条路都走不通**，`lineChannelEnabled` 保持 `false`。
fr2_desk 全量，串行：

| 公式 | 采纳帧 | 点法内点变化 | ATE (m) | 判定 |
|---|---|---|---|---|
| 基线（无线） | — | — | 0.032463 | — |
| ① 点到「端点投影线」（权 1.0） | 1 / 2923 | −458 / 帧 | 0.032462 | 持平（等于没启用） |
| ② 解释平面法向（纯旋转） | 23 / 2923 | −331 / 帧 | 0.032462 | 持平 |
| ③ 点线距离（权 1.0） | 1003 / 2923 | −8.3 / 帧 | **0.041483** | 恶化 28% |
| ④ 点线距离（权 0.25） | 983 / 2923 | −8.7 / 帧 | **0.055274** | 恶化 70% |

漏斗恒定：`投影出图 1290，方向拒 1350，距离拒 36389`，配对 112002 条（均 38.3），
2923 帧全部达到 `lineRefinementMinLines: 4` 的门槛。线代价 39.79e3 → 17.24e3
（RMS 6.31 → 4.15 px）说明 **LM 正常下降、雅可比方向对，不是实现 bug**。

**根因（定量，这才是要记住的那条）**：参考端点来自深度反投影，
深度通道偏 3.8% ⇒ 2 m 处端点偏 7.6 cm ⇒ 投影回像素 **19.95 px**；
而线段端点匹配距离 p50 只有 1.15 cm ⇒ **3.02 px**。
**深度误差是匹配噪声的 6.6 倍**，所以线约束的可信度被深度通道精度卡死。
在深度通道没有改进之前，线特征这条路走不通——这与「线特征本身有没有用」无关。

### 24.4 自适应内参：估计器已实现，结论是「不需要放开」

新增 `src/mapping/intrinsics_refinement.{h,cpp}`（191 行）：

```cpp
struct FocalRefinementConfig { int iterations = 5; double huberDeltaPixels = 4.0;
                               std::size_t minObservations = 500; bool refineAspect = false; };
struct FocalRefinement { camera::CameraIntrinsics intrinsics; double focalScale = 1.0;
                         double aspectScale = 1.0; double initialRmsePixels = 0.0;
                         double finalRmsePixels = 0.0; std::size_t observations = 0;
                         std::size_t iterations = 0; };
std::optional<FocalRefinement> refineFocalLength(const camera::Camera&, const map::Map&,
                                                 const FocalRefinementConfig& = {});
```

观测模型 `u = s·fx·(X/Z) + cx`（只放焦距缩放、主点固定），标量正规方程
`Σ w J²·Δs = Σ w J·r`，单步限幅 ±2%，缩放范围 [0.5, 2.0]。

**为什么 RGB-D 能估而单目不能**：深度是米制绝对量，尺度被钉住，`f` 可观测；
纯单目 `f` 与深度同时缩放、残差完全不变。

**为什么只报不写**（这条要留给下一轮）：内参比点位置更全局，一旦放开，
任何系统性残差都能被它吃掉。先例就在本仓库——`globalBaMinObservations` 4→2
让地图 RMS 从 5.79 降到 3.95 px，ATE 只动 0.4 mm。所以 `focalRefinement`
只做诊断输出，不写回优化。

**fr2_desk 实测**：`焦距估计 218412 条观测，缩放 fx×0.999170 / fy×0.999170，
RMSE 5.7931 → 5.7881 px（迭代 5 次）`。偏 −0.083%、RMSE 只改善 0.09%
⇒ **标定是对的，自适应内参在本数据集上没有收益**。

接线：`src/io/diagnostics_settings.h` 的 `bool focalRefinement = false;` →
`io::Settings` → `System::runFocalRefinement()`，在 `shutdown()` 里
`runMapConnectivityDiagnostics()` 之后调用。

### 24.5 本轮新增/改动的代码清单

**新增源文件**（全部已注册进 `CMakeLists.txt`，行数均在 R-012 的 400 以内）：

| 文件 | 行 | 作用 |
|---|---|---|
| `src/features/line_extractor.{h,cpp}` | 138 / 178 | LSD 线段提取，`LineSegment` / `LineFeatures` / `LineExtractor` |
| `src/features/world_line.{h,cpp}` | 134 / 114 | `WorldLine`、`liftLinesToWorld`、`projectWorldLine` |
| `src/tracking/line_matching.{h,cpp}` | 118 / 164 | 先方向门后距离门的线段配对 |
| `src/tracking/line_pose_refinement.{h,cpp}` | 132 / 288 | 线方向残差 + IRLS-Huber + LM |
| `src/mapping/intrinsics_refinement.{h,cpp}` | 88 / 191 | 焦距缩放估计（只报不写） |
| `src/system/frontend_residuals.{h,cpp}` + `_log.cpp` | 165 / 377 / 65 | §14 的前端残差分桶 |
| `src/system/map_connectivity.{h,cpp}` | 112 / 209 | 优化图连通性统计 |
| `src/io/diagnostics_settings.h` | 63 | `Diagnostics` 段（含 `focalRefinement`） |
| `tools/probe_lines.cpp` | 376 | 线段可行性探针 `sfc_probe_lines.exe` |

**新增测试**：`test_line_extractor.cpp`、`test_world_line.cpp`、`test_line_matching.cpp`、
`test_line_pose_refinement.cpp`、`test_intrinsics_refinement.cpp`（+`test_intrinsics_fixture.h`）、
`test_keyframe_decision_hysteresis.cpp`、`test_system_frontend_residuals.cpp`、
`test_system_map_connectivity.cpp`。全部通过。

**线通道接线**（默认关，`config/*.yaml` 里 `lineChannelEnabled: false`）：
`TrackingSettings` 六个字段 → `TrackerConfig` 六个字段 → `Tracker::track` 在
`if (result.inlierCount < minInliers) return ...` 之后、算 `medianParallaxDeg` 之前
插入 `applyLineRefinement(...)`，采纳条件 `refinedInliers >= result.inlierCount`
（与 `refineTrackedPose` 同口径）。`System::Impl` 新增
`std::unique_ptr<features::LineExtractor> lineExtractor`、`features::LineFeatures currentLines`、
`struct LineChannelStats lineStats`；`StageTimings` 新增 `lineMillis`（数组从 8 项改 9 项，
单测 `TotalIncludesEveryStage` 改成 1..9 求和 = 45.0）。

### 24.6 雅可比踩过的四个坑（做任何 6 自由度残差都要先看这段）

`src/tracking/line_pose_refinement.cpp` 头注释保留了完整推导。四个错误按出现顺序：

1. **漏 `diag(fx, fy)`**：`projectionJacobian` 给的是归一化平面导数，`camera.project`
   返回像素。少了它雅可比小两个数量级，LM 步长≈0、代价逐位不动。
2. **写成 `[I | −hat(X_cam)]`（右乘）**：平移列符号反、旋转列负号，步长方向全反。
3. **写成 `hat(X_cam) * R`（漏 `hat(t)`）**：t 只有几厘米，但 `hat(t)·f ≈ 18 px/rad`，
   对拍报「第 3/4/5 列不对」，差 3–5%。
4. **解释平面版漏左乘 R**：`de/dφ = 0.5 f · R (s × n_c)`。漏 R 时前两列因接近单位阵
   仍能对上，**索引 5（绕 z）差一个量级**——这种错最难发现。

正确形式：`endpointJacobian` 的 `leftCols<3>() = -rotation.transpose()`、
`rightCols<3>() = rotation.transpose() * utils::hat(pointWorld)`；
点线距离雅可比 `de_k/dξ = −nᵀ diag(fx,fy) P_k J_point(ξ)`。

`utils::se3Exp` 语义：`xi.head<3>() = rho`、`xi.tail<3>() = phi`、
`translation = so3LeftJacobian(phi) * rho`（**左**雅可比，不是右）。
`hat` 在 `src/utils/so3.h`，`se3Exp` / `rotationOf` / `translationOf` 在 `src/utils/se3.h`，
**两个都要 include**。

### 24.7 线段可行性实测（`sfc_probe_lines.exe`，fr2_desk 40 帧采样）

```
sfc_probe_lines.exe config/tum_freiburg2_desk.yaml [采样帧数=40] [取帧间隔=8] [真值轨迹]
```

每帧 72–87 条线、端点缺深度 38%、抬进世界系 58%、跨帧匹配率 58–65%、
匹配距离 p50 1.15–1.50 cm、像素长度 p10/p50/p90 = 31.7 / 45.2 / 103.8 px、
世界长度 0.108 / 0.220 / 0.694 m、**LSD 28.93 ms/帧**（点法 extract 16 ms）。

`cv::createLineSegmentDetector` 的参数顺序是
`(refine, scale, sigma_scale, quant, ang_th, ...)`——**第 4 是 quant（像素）、第 5 才是 ang_th（度）**。
传反会让 `ang_th` 变成 2°、一条线都检不出来。这个坑已经踩过一次。

### 24.8 交接自查清单（本轮新增部分）

- [ ] `git status` 是 **76 项未提交改动**（36 个已跟踪文件 +2642/−174，40 个未跟踪）。本轮从未提交，用户也没要求。
- [ ] `ctest --test-dir build/msvc` → **9/9 PASSED，61.27 s**。各目标用例数：utils 21、camera 22、features 59、io 139、map 42、optimization 47、system 66、mapping 158、tracking 212。
- [ ] **`ctest` 必须与构建串行**——并行跑会出现 `test_mapping (Failed)` 假失败。
- [ ] 跑数据集用 `./build/msvc-probe/sfc_slam_run.exe`（`build/msvc-release` 曾被外部进程锁住，见 §15）；
      评测仍用 `./build/msvc/sfc_evaluate.exe`。`build/probe_fr2.sh` 与 `build/probe633.sh`
      **仍指向 `msvc-release`**，这两个是旧脚本，日常请用 `probe_conn.sh` / `probe_diag.sh` /
      `probe633_probe.sh` / `probe_fr3.sh`。
- [ ] 新增源文件必须**同时**改 `add_library(...)` 与 `sfc_add_test(...)` 两处（§15 已记）。

---

## 25. 下一轮开工清单（2026-12-02 收盘定稿）

新会话按这个顺序做，不要跳步：

1. **先读 §0 → §21 → §22 → §24**。§21 会推翻你对前面所有毫米级数字的信任；
   不读它，你会把某个 32 mm 的单点结果当成「又降了 3 mm」再写进结论。
2. **确认环境**：`cmd /c 'build\tmp_build.bat'` 看 `[cmake exit] 0`；
   `cmd /c 'build\tmp_build_probe.bat'`（Release → `build/msvc-probe`）；
   `ctest --test-dir build/msvc` 应 9/9（**与构建串行**）。
3. **确认基线没漂**：`bash build/probe_conn.sh chk` → 32.4 mm 量级。
   如果连这个数都变了，说明有未提交改动被覆盖，先查工作树。
4. **开工第一件事：P0-3 匹配 soft argmin**（§22 P0 第 3 条）。
   这是唯一还没试过的降 σ 手段。判据 `σ ≤ 2 mm`，当前最好 3.76 mm。
5. **任何 A/B 结论都要过 R-040**：≥3 点邻域 + `|bestZ| ≤ 2` + 关键帧数跨度 ≤ 2，
   否则不进验收、不改默认值。工具：`probe_ensemble.sh` + `stability_probe.js report`。

**最容易被忽略的一条**：`git status` 是 76 项未提交改动，用户从未要求提交。
不要自作主张 commit，也不要 `git checkout` 任何文件——那会抹掉这四轮的全部工作。

---

## 26. 2026-12-02 第二轮：P0-3 历史 tie-break 实测 —— 证伪

§25 第 4 条把「匹配 soft argmin / 历史 tie-break」列为唯一还没试过的降 σ 手段。
本轮把它实现了，并按 R-040 在 `depthScaleCorrection` 邻域上做了三臂对照。结论是
**这个方向不成立**：两个带宽都比关闭更差，默认值必须留在关闭侧（R-034）。

### 26.1 实现（默认关闭，`Tracking.matchTieBreakMargin`）

`assignProposals` 原本把候选按描述子距离 `stable_sort` 后贪心占位，距离相同的两个
候选谁先谁后是纯浮点顺序。改动：排好序之后，把**距离差 ≤ margin 的连续段**用
`stable_partition` 把「上一帧也配到的地图点」提到段首，只在有歧义时让位给历史，
距离差超过带宽时一切照旧。历史用**地图点全局编号**（`MapPoint::id()`）而不是特征
索引——特征每帧重排，编号才是跨帧稳定的身份；历史存在会话层（`SystemImpl`），
因为 `Tracker` 明确「无内部可变状态、可并发调用」。

- 关闭时逐位复现旧行为：`matchTieBreakMargin = 0` 时函数直接返回。
  实测 0.9620 / 0.9625 / 0.9630 三点 = 38.902 / 32.463 / 51.209 mm，
  与 §21.6 的表逐位相同。
- 新字段：`TrackerConfig::matchTieBreakMargin`、`TrackInput::previousMatchedPointIds`、
  `TrackResult::matchedPointIds`、`TrackedCorrespondence::pointId`。
- 单测 `TrackingAssignment.*` 15/15（4 个新用例覆盖「历史优先 / 关闭时按距离 /
  带宽不足时按距离 / 结果升序去重」）。

### 26.2 三臂邻域对照（fr2_desk 全量，各 3 点，串行单次）

配置见 `scripts/probe_tiebreak.sh`（`build/` 不入库，探针驱动统一放 `scripts/`），日志 `results/probe_fr2_tb_*.log`。

| 臂 | 0.9620 | 0.9625 | 0.9630 | 均值 | σ | 中位 | 最小 | 最大 | KF |
|---|---|---|---|---|---|---|---|---|---|
| **margin 0（关闭）** | **38.902** | **32.463** | **51.209** | **40.858** | **7.777** | **38.902** | 32.463 | 51.209 | 237/236/237 |
| margin 2 | 49.620 | **30.585** | 50.782 | 43.662 | 9.259 | 49.620 | 30.585 | 50.782 | 236/237/236 |
| margin 8 | 71.324 | 53.281 | 42.600 | 55.735 | 11.854 | 53.281 | 42.600 | 71.324 | 238/237/235 |

判据（σ 4.34→≤2 mm 且中位数不劣化）**三重失败**：σ 7.78 → 9.26 / 11.85（变宽），
均值 40.86 → 43.66 / 55.74（变差），中位数 38.90 → 49.62 / 53.28（变差）。

### 26.3 分叉点（R-040(c)）

`node build/compare_kf_timeline.js tb_m0_s9625 tb_m2_s9625 tb_m8_s9625`：

| 臂 | KF | 与基线不同的 slot 数 | 首个分歧 |
|---|---|---|---|
| margin 2 @ 0.9625 | 237 | 198 | **slot 0**（KF2 时间戳 1311868164.899 → .863，早插一帧） |
| margin 8 @ 0.9625 | 237 | 211 | slot 3 |
| margin 2 @ 0.9620 / 0.9630 | 236 / 236 | 233 / 224 | slot 0 |

分叉不在深度缩放，而在**首个自适应关键帧就翻转**——tie-break 改的不是「毫米级的点
位置」，而是「哪一帧成为关键帧」，后续共视窗口、BA 输入全部错位。所以 σ 变大是
必然结果，不是运气。

### 26.4 机制结论（为什么历史 tie-break 是负收益）

1. 「上一帧也配到过」是**没有任何校验的历史**：上一帧的分配本身可能是错的，
   tie-break 会把错配锁进下一帧，形成自我强化。RPE 同步恶化（0.9625：2.154 →
   2.613 mm）印证了「对应关系变差」，而不只是「轨迹换了条分支」。
2. 带宽越宽越差（2 → 8：均值 43.66 → 55.74），说明收益不存在、只有代价——
   如果 tie-break 真在「距离噪声内做题」，带宽加大应当先改善再饱和，实测单调恶化。
3. 与 §24 线特征的失败同源：本仓库的瓶颈不在「匹配歧义」这一层，而在深度通道
   给的几何质量（单像素取样、单观测点冻结）。要动匹配层，得先有可信的几何校验，
   否则任何「让位给历史」的规则都只是换个错法。

### 26.5 对下一轮的影响

- `Tracking.matchTieBreakMargin` 保留在代码里、默认 0（关闭），配置注释里写死
  上述三臂数字，避免后人重复实验。
- **σ 的最小值仍是滞回方案的 3.76 mm（§21.11）**，P0-3 没有突破。
- 下一步应当转 P2（观测精度）/ 深度通道本身，不要再在匹配裁决顺序上做文章。

---

## 27. 2026-12-02 第三轮：深度通道专项（M2–M5）

§26 证伪 P0-3 之后，本轮转向用户点名要求的**深度通道**。四个里程碑全部按「先重构到
可 A/B、再测、再把结论写死」的顺序做完，每完成一个都单独 commit。

| 提交 | 里程碑 | 结论 |
| --- | --- | --- |
| `5c30b63` | M2 深度取样收敛成一份实现 | 重构，逐位不变 |
| `ac63eab` | M3 建点取样可配（中位数 + 边缘剔除） | 无收益，默认关 |
| `14dd685` | M4 深度回灌（`foldTrackingDepth`） | 负收益、但 σ 0.72，默认关 |
| `6602ec8` | M5 深度残差 σ 随距离增长 | **正收益，fr2 已 opt-in** |

### 27.1 M2：取样只有一份实现

深度取样原来有 4 份独立实现：`mapping::detail::depthAtPixel`（最近格）、
`features::detail::depthAtPixel`、`tracking::detail::robustDepthAt`（邻域中位数）、
`tools/probe_lines.cpp` 里还有一份。建点只用单像素，而深度边的 σ 假设的是
「量测误差」，两者对同一个像素的解释不一致。

收敛到 `src/features/depth_sampling.{h,cpp}`：`sampleDepthMeters(depth, pixel,
DepthSampleOptions{radiusPixels, discontinuityMeters})`，上中位（`nth_element(begin()+n/2)`）、
`CV_32F` 强类型、跳变门限、无效输入返回 `nullopt`。三个调用点变成薄包装，探针改用它。

验证：`scripts/probe_tiebreak.sh 0 0.9625` → 32.463 mm，`0 0.9620` → 38.902 mm，
与收敛前逐位相同。

### 27.2 M3：把单点取样做准 —— 整类思路不成立

给建点取样加 `depthSampleRadiusPixels` / `depthSampleDiscontinuityMeters`（默认 0 = 关闭），
在 `depthScaleCorrection` 三点邻域上测：

| 取样 | 0.9620 | 0.9625 | 0.9630 | 均值 | σ | 中位 |
| --- | --- | --- | --- | --- | --- | --- |
| 单像素（基线） | 38.902 | 32.463 | 51.209 | 40.858 | 7.777 | 38.902 |
| 半径 1，不剔除 | 36.632 | 39.866 | 50.586 | 42.361 | 7.360 | 39.866 |
| 半径 1，剔 0.05 m | 43.256 | 35.671 | 41.659 | 40.195 | 3.940 | 41.659 |

（后者 RPE 最好：2.046 mm / 0.3077°。）两臂都没过「σ ≤ 2 且中位不劣化」，参数留在关闭侧。

**结论**：把「单点深度」做得更准不能改善轨迹。因为误差不在取样精度上，而在
「点的位置只用过一次深度、之后再也不更新」这个结构里。这一条把后续方向逼到了 M4。

### 27.3 M4：深度回灌（把后续帧的深度折进点位置）

`foldTrackingDepths`：跟踪成功后，对每个匹配点算「它在当前帧该有的位置」，
过三道门（位置差 ≤ 0.10 m、用点当前位置重投影复核 ≤ 4 px、观测数门）后按 1/n 折进点位置。
观测数门默认 1 = 只折单观测点——多观测点已被局部 BA 解过，再拿单帧深度拉它是
「用噪声大的一方修噪声小的一方」。

| 臂 | 0.9620 | 0.9625 | 0.9630 | 均值 | σ | 中位 |
| --- | --- | --- | --- | --- | --- | --- |
| 基线 | 38.902 | 32.463 | 51.209 | 40.858 | 7.777 | 38.902 |
| 整批点都折 | 40.542 | 41.037 | 43.856 | 41.812 | 1.710 | 41.037 |
| 只折单观测点 | 42.063 | 41.655 | 43.325 | 42.348 | **0.720** | 42.063 |

**结论**：σ 从 7.78 压到 0.72（判据是 ≤ 2），但中位劣化 3 mm ⇒ 负收益、默认关。
机制：折平均收敛到的是「深度噪声的均值」，其中含 3.8% 的**共模标定偏置**，
不随帧数消失。⇒ 深度通道不能靠「更相信深度」来修。
副产物：这是目前唯一能把分支混沌降到亚毫米级的手段，做小改动的 A/B 时可以先开它
取得确定性，再用关闭态验收。

### 27.4 M5：深度残差 σ 随距离增长（本轮的收益点）

诊断：深度边原来对所有观测都用 σ = 5 mm，而 fr2_desk 实测深度残差 RMS 0.154 m、
中位 0.011 m ⇒ 远处的深度边被高估权重一到两个数量级，LM 被深度噪声主导。

改动：`σ(z) = depthSigmaMeters + depthSigmaRelativeMeters·|z|`，逐条边算 1/σ²。
默认 0（与旧实现逐位相同），配置键 `Optimization.depthSigmaRelativeMeters`。

| rel | 0.9615 | 0.9620 | 0.9625 | 0.9630 | 均值 | 中位 | σ | KF |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0（基线） | 48.386 | 38.902 | 32.463 | 51.209 | 42.740 | 43.644 | 7.48 | 237 |
| 0.01 | — | 36.644 | 41.936 | 40.984 | 39.855 | 40.984 | 2.30 | 237–239 |
| **0.02** | 33.074 | 43.722 | 29.484 | 28.429 | **33.677** | **31.279** | 6.05 | 236–237 |
| 0.04 | — | 39.202 | 44.837 | 39.889 | 41.312 | 39.889 | 2.51 | — |

单位 mm。0.02：均值 −9.06 mm（−21%）、中位 −12.4 mm（−28%），4 点里 3 点更好、
KF 跨度 ≤2 ⇒ R-040 通过。0.01 与 0.04 都在 40 mm 上下 ⇒ 内点最优，不是「越弱越好」。

**已写入 `config/tum_freiburg2_desk.yaml`**（带上面这张表）。代码默认仍为 0：
fr1_desk2 / fr3 的深度噪声量级不同，必须各自 A/B 后再 opt-in。

### 27.5 新的基线数字（fr2_desk）

| 指标 | 旧 | 新 |
| --- | --- | --- |
| ATE | 32.463 mm | **29.484 mm** |
| RPE 平移 | 2.154 mm | **2.037 mm** |
| RPE 旋转 | 0.319716° | **0.308782°** |

其他序列不受影响，已复核：fr1_desk2 仍是 61.737 mm / 0.591664°（624 对）。

### 27.6 本轮证伪清单（下一轮别再做）

1. **把单点深度取样做准**（M3）：半径/中位数/边缘剔除都试过，σ 降但中位劣化 ⇒ 无效。
2. **把后续帧深度折进点位置**（M4）：精度不涨（共模偏置），只买到确定性。
3. **历史 tie-break**（§26）：把上一帧的选择带进本帧歧义裁决，σ 与均值双恶化。
4. **整批点都回灌 vs 只回灌单观测点**：后者更差 ⇒ 「只修最弱的点」在这条通道上不成立，
   因为最弱的点恰恰是「位置只来自一次有偏量测」的那些，再喂一次同源量测没有新信息。

### 27.7 下一轮最值得做的两件事

1. **`depthSigmaMeters` × `depthSigmaRelativeMeters` 二维扫**：本轮只扫了相对项（绝对项固定
   0.005）。0.02 档让 σ(1 m)=0.025，说明绝对项也可能过大；二维各 3 点共 9 个组合，
   约 45 分钟，是目前性价比最高的下一步。
2. **把 σ 交给数据**：fr2 的深度偏置是共模的（3.8% 缩放），R-038 要求逐序列默认 1.0、
   由 YAML 给值。若能从**多视一致性**（而不是深度本身）在线估出这个缩放，fr1/fr3
   就不必手工调 —— 这是深度通道唯一还没被证伪的大方向。注意 §24 的教训：任何
   用深度去估深度的方案都会被共模偏置吃掉。
