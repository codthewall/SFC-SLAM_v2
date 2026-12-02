# fr1_desk2 误差解剖（2026-12-02，第 1 步）

> 目的：fr1_desk2 一直停在 61.737 mm，是 fr2_desk（29.484 mm）的 2.1 倍。
> 交接文档只说「fr1 是主战场」，从未定因。本篇把它拆开，回答一句话：
> **这 61.7 mm 是尺度、是漂移、还是开局就错的形状误差。**

## 1. 做了什么

不新增代码，只跑现有分析脚本。一次全量 fr1 用时 52 s（633 帧），所以不需要截断。

```bash
# 1) 用独立的 yaml，避免覆盖 config 里固定的 trajectoryPath
sed -e 's#^  trajectoryPath: .*#  trajectoryPath: "results/probe_fr1_anat.txt"#' \
    -e 's#^  logPath: .*#  logPath: "results/probe_fr1_anat.log"#' \
    config/tum_freiburg1_desk2.yaml > build/probe_fr1_anat.yaml
./build/msvc-probe/sfc_slam_run.exe build/probe_fr1_anat.yaml > results/probe_fr1_anat.stdout 2>&1

# 2) 评测（复现基线）
GT=/e/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2/groundtruth.txt
./build/msvc/sfc_evaluate.exe $GT results/probe_fr1_anat.txt --max-diff 0.02 --outlier 0.5 --label fr1_anat

# 3) 五个解剖脚本
node scripts/analyze_keyframe_error.js $GT results/probe_fr1_anat.txt results/probe_fr1_anat.stdout 5
node scripts/analyze_y.js                  $GT results/probe_fr1_anat.txt
node scripts/analyze_scale.js            $GT results/probe_fr1_anat.txt 10
node scripts/analyze_deformation.js      $GT results/probe_fr1_anat.txt
node scripts/analyze_drift_scaling.js    $GT results/probe_fr1_anat.txt
node scripts/analyze_locality.js         $GT results/probe_fr1_anat.txt

# 4) 只取前 129 帧（4.7 s）单独评测 + 单独解剖
head -137 results/probe_fr1_anat.txt > results/tmp_fr1_head.txt
./build/msvc/sfc_evaluate.exe $GT results/tmp_fr1_head.txt --similarity --label fr1_head5s
node scripts/analyze_y.js $GT results/tmp_fr1_head.txt
```

产物（`results/` 全被 .gitignore，只作证据）：`fr1_anat_{keyframe,y,scale,deform,locality,head_y}.txt`。

## 2. 结论

**fr1 的 61.7 mm 不是漂移，是「前 5 秒内定型、之后不再增长」的形状误差；主项是竖直 y，与 pitch 误差同相。**

三条并行的证据：

| 判据 | fr2_desk | fr1_desk2 | 说明 |
| --- | --- | --- | --- |
| 按关键帧段切分的 RMS | 31.7–32.2（全平） | 60.5–61.9（全平） | 都不是「窗口边界」问题 |
| **只取前 5 s 的 ATE** | 3.7 mm（前缀拟合） | **63.39 mm** ≈ 全程 61.74 | fr1 误差**开局就有**，与累积无关 |
| 幂律 `RMS ∝ T^α` | **α=0.519**、R²=0.96（随机游走） | **α=0.318**、R²=0.59（饱和） | fr1 不是随机游走 |

fr1 的 5 s 窗口 RMS（deformation 脚本）：`65.1 36.5 40.3 36.4 45.6`，**第一个窗口占 44.7% 能量**，之后稳定在 36–45 mm。整段 61.7 有 44.7% 的能量压在前 5 秒。

### 2.1 前 5 秒里到底是什么错

只取前 129 帧（4.7 s、水平里程 1.67 m）：

```
x      RMS 23.75  中位 14.82  最大 64.31
y 竖直 RMS 64.21  中位 57.73  最大 112.74   ← 主导
z      RMS 14.49  中位 11.69  最大 26.81
合计   RMS 69.97

pitch RMS 3.209°  极差 11.510°  窗口趋势 3.41 → 4.71 → 2.03 → -0.54 → -2.55 → -3.83
pitch 误差与 y 误差的窗口相关系数 -0.98
y 窗口均值(mm): -79 → -83 → -22 → 34 → 68 → 68
```

`pitch` 在 4.7 s 内从 **+3.4° 摆到 −3.8°**（7.2° 行程），y 误差同步从 −79 mm 摆到 +68 mm。量级对得上：1.67 m × sin(7.2°) ≈ **210 mm**，实测 y 极差 **205 mm**。相关系数 −0.98 不是巧合。

**机制：姿态的 pitch 误差被竖直位移积分放大。** 与 §16.3 在 fr2 上发现的同一条路径，只是 fr1 的 pitch 误差是 fr2 的 3 倍（3.189° vs 1.099°）。

### 2.2 尺度只占 18%

| 口径 | 最优尺度比 | 放开后 ATE | 可回收 |
| --- | --- | --- | --- |
| 全程 624 对 | 1.0374 | 61.74 → **50.86 mm** | 10.9 mm（18%） |
| 前 129 帧 | 1.0904 | 63.39 → **40.20 mm** | 23.2 mm（36%） |

`analyze_scale.js` 的多跨度位移比也指向同一方向（0.9445–0.9686，即估计**偏短** 3–5%），与 fr2 的 1.005–1.008（偏长）**反号**。

但**这个方向不能用 `depthScaleCorrection` 取到**：fr1 的 depthScale 四点扫描是 U 型（§3.4 原始数据，4830 / 5000 / 5100 / 5200 → 102.24 / **61.74** / 81.29 / 83.81），最小值恰好落在规范值 5000，向两侧各抬 20–40 mm。几何上"应该再放大 3.7%"，工程上却是下坡——**说明剩余误差的形状项压倒了尺度项，而单改深度常数会同时改变建点初值与分支走向**。这一条留作未定因（见 §4）。

### 2.3 与 fr2 的结构差异（决定后续该做什么）

| | fr2_desk | fr1_desk2 |
| --- | --- | --- |
| ATE | 29.48 mm | 61.74 mm |
| α（标度律） | 0.519（随机游走） | 0.318（饱和） |
| 主导分量 | y 28.5 / 32.2 | x 36.1 / y 38.4 / z 31.5（三分） |
| 姿态误差 roll/pitch/yaw | 0.93 / 1.10 / 1.43° | **2.28 / 3.19** / 0.98° |
| 仿射比刚体多吸收 | 16.5% | **25.7%**（奇异值 0.998 / 0.965 / 0.918） |
| 关键帧密度 | 1 / 12.4 帧 | **1 / 6.1 帧**（104 KF / 633 帧） |

fr1 的姿态误差整体差 2–3 倍、仿射吸收更多、关键帧更密（低视差才会密集插帧）——三条都指向同一个怀疑：**fr1 的观测几何在 pitch 上更弱**（近平面、低视差）。但这只是推断，没有直接测量（见 §4）。

**对策略的影响：fr2 上「降单步噪声 + 加闭环」是对的（α=0.52）；fr1 上这两件事收益有限，因为误差不是累积出来的，而是前 5 秒就定型了。fr1 要修的是开局那一段。**

## 3. 踩坑

1. **`config/tum_freiburg1_desk2.yaml` 的 `trajectoryPath` 是固定文件名**（`results/freiburg1_desk2_trajectory.txt`）。直接跑会覆盖上一次结果，A/B 时容易拿错文件。必须先 sed 出临时 yaml。
2. **`logPath` 是目录，不是文件**。`新增关键帧` 那行打在 stdout 上，`analyze_keyframe_error` 要的是重定向出来的 stdout 文件，不是 `logPath` 指向的位置。
3. **`analyze_keyframe_error.js` 要三个位置参数**（gt、est、log），少给一个直接 `exit 2`，报错信息只讲用法不讲缺哪个。
4. **`analyze_y.js` 原先在 `build/` 里**（整个目录被 .gitignore），换台机器或清了构建目录就没了。它现在是 fr1/fr2 姿态分析的主力脚本，已搬进 `scripts/analyze_y.js`（本文档的提交一并带入）。
5. **`--similarity` 默认不出**，不加这个开关看不到尺度诊断，很容易误以为「尺度已经没问题」。
6. 全量 fr1 只要 **52 s**，截断没有意义；真正需要限帧的是 fr2（2000+ 帧、约 250 s）。但截断会改变分支走向，**只能用来做筛选，不能用来做验收**（R-040）。

## 4. 未定因（下一步）

1. **为什么 fr1 的 pitch 比 fr2 差 3 倍？** 候选：(a) 近平面低视差导致 pitch–y 近退化；(b) 首帧平面/重力初始化方向偏；(c) fr1 的深度噪声更大（近距、小孔）。可用三步区分：先看 `Diagnostics.frontendResiduals` 在 fr1 上的 y/深度分布，再看首关键帧的平面估计输出，最后用真值位姿注入（oracle）做下界。
2. **为什么几何上正确的 +3.7% 尺度取不到？** 候选：分支混沌（fr1 的 σ 从未测过）、深度门限与相对关系、初始化点集不同。
3. **fr1 的混沌 σ 未测**。fr2 是 4.34 mm，fr1 未知；在测出 σ 之前，fr1 上任何 <10 mm 的 A/B 都不可信。

## 5. 一句话

**fr1 的 61.7 mm 有 45% 的能量压在前 5 秒，那一段的 y 误差是 pitch 误差（3.2°，fr2 的 3 倍）的积分，相关系数 −0.98；尺度只解释 18%，而且方向与 fr2 相反。要继续往下走，fr1 上该动的是开局姿态，不是尺度、不是漂移。**
