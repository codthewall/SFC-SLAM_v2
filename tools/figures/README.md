# 结果图与对比图

本机 python 是 Store 占位符（退出码 9009）、没有 matplotlib，所以出图走
「Node 备数据 → PowerShell + System.Drawing 画 PNG」两段式，不引入新依赖。

## 一条命令复现

```bash
GT=/e/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2/groundtruth.txt
TRAJ=results/probe633_final_b.txt          # 或 scripts/bench.sh 产出的 results/bench_<tag>_<序列>.txt

node tools/figures/plot_traj_data.js    "$GT" "$TRAJ" build/fig1   # 对齐后的 gt/est/err CSV
node tools/figures/plot_compare_data.js "$GT" "$TRAJ" build/fig1   # 累积里程/直方图/双视图 CSV

powershell -NoProfile -File tools/figures/render_result.ps1  -Prefix build/fig1 -Log results/probe633_final_b.log -Out results/fig_result.png
powershell -NoProfile -File tools/figures/render_compare.ps1 -Prefix build/fig1 -Out results/fig_compare.png
```

`build/` 是被忽略的中间目录，CSV 一律写到那里；PNG 写到 `results/`。

## 两张图各自回答什么

| 文件 | 内容 | 用途 |
| --- | --- | --- |
| `results/fig_result.png` | 单图结果：按时间着色的估计轨迹、逐帧误差、分段耗时占比 | 汇报「现在跑到什么程度」 |
| `results/fig_compare.png` | 与真值对比：俯视叠加、侧视叠加、逐帧 ATE、累积里程、误差分布 | 汇报「和官方真值差在哪」 |

## 数据口径

- 对齐：Horn 四元数法，只用时间戳关联成功（`|Δt| ≤ 0.02 s`）的采样点，**不估尺度**（TUM 约定）。
- 误差：逐帧绝对位置误差（ATE），与 `sfc_evaluate` 同一套关联语义；RMSE/中位/p95/最大取自同一组数。
- 累积里程：估计与真值各自累加相邻采样点距离，比值 >1 说明轨迹被高频抖动拉长。
- 分段耗时：`render_result.ps1 -Log <运行日志>` 直接解析日志里的 `System: <阶段> X s 占比 Y%` 块；不给 `-Log` 时退回 `probe633_final_b` 那一轮的数值，保证脚本离线可用。

## 稠密点云（第三张图）

`sfc_dense_map` 用算好的轨迹把 RGB-D 反投影成体素点云；本目录的脚本把它变成能看的图。

```bash
# 1) 反投影：轨迹 + 数据集 -> 彩色点云（PLY 给 MeshLab/CloudCompare，CSV 给预览）
./build/msvc-release/sfc_dense_map.exe config/tum_freiburg1_desk2.yaml \
    --trajectory results/final_fin_b.txt --voxel 0.01 --pixel-stride 2 \
    --min-observations 2 --min-neighbours 6 --max-points 400000

# 2) 静态图：俯视 + 侧视
powershell -NoProfile -File tools/figures/render_pointcloud.ps1 \
    -Csv results/dense_map.csv -Out results/fig_dense.png -MaxPoints 400000

# 3) 交互图：自带浏览器渲染器（拖动旋转、滚轮缩放，可切原始色/高度/景深着色）
node tools/figures/make_pointcloud_viewer.js \
    results/dense_map.csv results/dense_map_viewer.html "SFC-SLAM_v2 稠密点云 · fr1_desk2"
```

| 文件 | 内容 |
| --- | --- |
| `results/dense_map.ply` | 全量体素点云（1 cm 体素、二进制 PLY、含 RGB） |
| `results/dense_map.csv` | 抽样点（`--max-points` 控制），供两个渲染脚本共用 |
| `results/fig_dense.png` | 俯视 + 侧视静态图 |
| `results/dense_map_viewer.html` | 自包含交互视图（点数据内嵌，2 MB 左右，双击即开） |

点云质量由**位姿精度和位姿一致性**决定：本仓库当前 ATE 61.7 mm、逐帧抖动 5.8 mm，
1 cm 体素下墙面会糊成一片（同一面墙被不同帧放到相差几厘米的位置）。
想更锐利只有三条路：更好的位姿（闭环/重力先验）、更粗的体素掩盖误差、或加 TSDF/ICP 精配准。
