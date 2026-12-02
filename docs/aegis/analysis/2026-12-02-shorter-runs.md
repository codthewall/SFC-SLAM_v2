# 限帧跑数：`sfc_slam_run --max-frames N`（2026-12-02，第 2 步）

> 目的：本项目的 A/B 一次全量要 200–320 s，参数邻域一次 3–4 个点就是 15–20 分钟。
> 这一步给运行器加一个帧数上限，把「筛选」和「验收」分开：筛选用前几百帧，
> 只在候选挑出来之后才跑全量。

## 1. 做了什么

`src/main.cpp` 原本只接受一个参数（`sfc_slam_run <settings.yaml>`），循环里
`while (slam.trackNext())` 一直跑到数据源结束。改动：

1. 新增 `struct Options { std::string settingsPath; std::size_t maxFrames = 0; }`
   与 `bool parseOptions(int, char**, Options&)`（`src/main.cpp` 匿名 namespace 内，
   带 Doxygen 注释，符合 R-015）。
2. 支持 `--max-frames N`，`N = 0` 或不给即不限制（默认行为逐位不变）。
3. 循环里数帧，达到上限打印 `已达到限帧 N，提前结束` 并 `break`；
   启动时先打一行 `限帧运行：最多处理 N 帧，结果只作筛选、不进验收`。
4. 参数不合法时 `spdlog::error` 记录原因并返回 1（不用 `printf`，R-018；异常不吞，R-019）。

用法：

```bash
./build/msvc-probe/sfc_slam_run.exe build/probe_fr2_lim400.yaml --max-frames 400
```

## 2. 作用（实测）

| 序列 / 限帧 | 处理帧数 | wall | 地图规模 | ATE | 说明 |
| --- | --- | --- | --- | --- | --- |
| fr2_desk 全量 2940 | 2940 | ~250 s | 237 KF | 29.484 mm | 验收口径 |
| **fr2_desk 前 400** | 400 | **25.7 s** | 33 KF | 17.198 mm | 筛选口径（13 s 序列） |
| fr1_desk2 全量 633 | 633 | 52 s | 105 KF | 61.737 mm | 验收口径 |
| **fr1_desk2 前 129** | 129 | **12.7 s** | 30 KF | 63.980 mm | 与「切轨迹到 129 帧」的 63.39 mm 相差 0.6 mm |

- 加速比约 **10×**（fr2），成本从 250 s 降到 26 s，一个 4 点邻域从 17 分钟降到 2 分钟。
- fr1 限帧结果与「跑全量再切前 129 帧」的结果（63.39 mm）差 0.6 mm：差异来自
  `shutdown()` 里的全局 BA 只看到 30 个关键帧。**这个量级说明限帧足以复现早期误差结构**，
  但不能当验收数字用。

## 3. 必须写清楚的限制

- **限帧会改变分支走向**。漂移是 α≈0.5 的随机游走、且分支对阈值极敏感（§21），
  截断后关键帧序列不同（33 vs 237 KF），后续所有阈值判定都换了上下文。
  所以：**限帧出的是「筛选」数字，任何被选中的方案必须用全量重跑一遍才能进验收**（R-040）。
- 限帧不改变「前 N 帧内」的结论——例如 fr1 的「前 5 秒误差已定型」这类判断，
  用 129 帧和用全量切头部是一回事（0.6 mm 差）。
- 不要在限帧下比较参数的最优点：最优点会随截断点漂移。

## 4. 踩坑

1. **MSYS 会把 `cmd /c build\tmp_build.bat` 的 `/c` 转成路径**，直接报
   `'buildtmp_build_probe.bat' is not recognized`，或者干脆打开一个交互式 cmd
   （只打印版本横幅）。正确写法是 `MSYS_NO_PATHCONV=1 cmd /c 'build\tmp_build_probe.bat'`
   （单引号 + 关闭路径转换）。
2. `sfc_slam_run` 有两个构建：`build/msvc`（Debug/RelWithDebInfo 预设，`tmp_build.bat`）
   与 `build/msvc-probe`（Release，`tmp_build_probe.bat`）。**跑数据集只用 `msvc-probe` 那份**，
   改了 `src/main.cpp` 两处都要编，否则会出现「跑的是旧二进制」的假结果。
3. 限帧运行时 `trajectoryPath` 会写出一个**短轨迹**并覆盖同名文件。A/B 时务必给每次运行
   独立的 `trajectoryPath`（用 `sed` 生成临时 yaml），否则评测会拿到上一次的轨迹。
4. `wc -l` 数输出轨迹会比 `max-frames` 少几行：初始化阶段的帧不写轨迹。
   本次 129 帧 → 129 行，400 帧 → 400 行，但评测按时间戳关联只匹配到 121 / 382 对。

## 5. 验证

- `cmd /c build\tmp_build_probe.bat` → `[cmake exit] 0`
- `MSYS_NO_PATHCONV=1 cmd /c 'build\tmp_build.bat'` → `[cmake exit] 0`
- `ctest --test-dir build/msvc` → **9/9 passed**（98.99 s，串行）
- 不加 `--max-frames` 时行为不变：`build/msvc-probe` 全量 fr1 仍是 61.737 mm（上一步刚测）

## 6. 下一步

筛选口径已经够快（26 s/次），可以支撑「先粗扫再精测」：
粗扫用 400 帧找方向，候选再用全量 4 点邻域确认。但**本步不改变验收口径**——
R-040 的邻域判据仍然要求全量、≥3 点、|bestZ|≤2。
