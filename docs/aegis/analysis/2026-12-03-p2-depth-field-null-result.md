# P2 结论：多视比方程对深度形变场是零增益的（A1「离线标定」证伪）

日期：2026-12-03
计划：`docs/aegis/plans/2026-12-03-depth-deformation-and-throughput.md` §4.2、P2
结论一句话：**按 §4.2 设计的 `λ = log d_i(u_i) − log z_i` 方程对「乘性深度形变场」在数学上恒等于零增益——方程两边同时携带同一个场，场在方程里精确抵消。因此 P2 不论跑出什么数字，都不能作为「深度误差在像平面上非常定」的证据。**

## 1. 代数上的原因（先看这一节）

计划 §4.2 的推导漏了一步。取帧 j 的像素 `u`，深度 `d_j(u)`，反投影

```
X_j = s_j(u) · d_j(u) · ray(u)
```

投到帧 i 得 `z_i = (T_ci_cj · X_j).z() = s_j(u) · z_raw`，其中 `z_raw` 与 s 无关。帧 i 在同一落点读到的深度是 `d_i(u_i) = s_i(u_i) · d_i^true(u_i)`。于是

```
λ = log d_i(u_i) − log z_i
  = log s_i(u_i) − log s_j(u) + [ log d_i^true(u_i) − log z_raw ]
```

而原计划把括号项当作「残差、应当为 0」，把 `λ` 当作 `log s_i − log s_j` 的观测——**但它自己就是 `log s_i − log s_j` 加上真值几何的残差**。代入方程 `log s_i − log s_j = λ` 后两边完全相同，s 在方程里的系数恒为 0。换句话：任何乘性深度场都让这套方程精确成立，所以它无法被这套方程约束。

这不是实现 bug，是**观测量选错了**：要让场可辨识，必须存在一个「不含场的参照」，例如
- 地图点位置作为**公共未知量**、由多条观测联合确定（BA 里的深度残差就是这个形状：`e = (R X_w + t).z − z_meas`，`X_w` 由别的帧的深度决定，与被检验帧的场无关）；
- 或者不同源的高度观测（本机没有）。

## 2. 实测：注入已知场，输出不变（零增益的两次数值证明）

探针加了 `--inject <field.yaml>`（把已知场按真实摄动口径乘回深度图，位姿与时间戳完全不动）。fr2_desk + 真值位姿，`--offsets -6,-3,-1,1,3,6`：

| 注入的场 | 注入场的 log 极差 | 测量输出 log 极差 |
| --- | --- | --- |
| 不注入（原始数据） | — | 0.03636（3.703%） |
| 注入探针自己量出的场 | 0.03636 | 0.03643（3.711%） |
| 注入该场的平方（log 加倍） | 0.07272 | 0.03649（3.717%） |

第三次是决定性的：把摄动幅度加倍，输出一动不动。**增益 ≈ 0**，与 §1 的代数完全一致。

同一批方程数只从 332517 变到 332757（+0.07%），说明注入只改变了「有效深度/跳变判据」这类边角，没有进入方程主体。

## 3. 附带证伪：「场」的基线依赖暴露了它其实是几何伪影

同一序列、真值位姿、只改帧间隔：

| offsets | 时间基线 | 输出 log 极差 |
| --- | --- | --- |
| ±1 | 33 ms | 0.01188（1.195%） |
| ±3 | 100 ms | 0.02834（2.875%） |
| ±6 | 200 ms | 0.03636（3.703%） |
| ±12 | 400 ms | 0.10072（10.597%） |

一个真实的静态深度场不会随基线线性增长；而「最近像素取样（`lround`）+ 投影落点偏移」引入的误差正好随基线增长（平面斜面上取样误差 ∝ 落点位移 ∝ 基线），这就是 §2 里那些数字的来源。

补充事实：`config/tum_freiburg*_desk.yaml` 的 `k1..k3` 全为 0，但这不是遗漏——数据集自带校准文件明写零畸变：

```
# /e/forwork/FishBot/rgbd_dataset_freiburg1_desk2/rgbd_dataset_freiburg1_desk2/intrinsics.txt
fx: 525.0  fy: 525.0  cx: 319.5  cy: 239.5  k1: 0  k2: 0  k3: 0  p1: 0  p2: 0
```

所以探针改用 `PinholeRgbdCamera::unproject` 之后结果逐位不变是**正确的**（相机模型退化为针孔），不是接线没生效。fr1 那个「中心 0.952、边缘 1.08」的碗形也不是镜头畸变，是同样的取样/落点伪影被径向放大。

## 4. 对计划的影响（已同步到计划文件）

1. **P2 判定：A1「离线标定」证伪**，写进证伪清单。判据（0.5%/0.2%）不再适用——这不是「场太小」，是「这套观测量看不见场」。
2. **A1 本身没死，但入口换了**：可辨识的形式只有一种——场作为优化器参数，与地图点位置联合估计。此时「地图点」是公共未知量，被检验帧的场才不再自我抵消。
3. **前置条件变成 D（多点一致性建点）**：单观测点（占 56.9% 的点、96.1% 的残差能量）用自己那条深度建点，其残差恒为 0，对场没有任何信息量。场能否被估出来，取决于「多观测点有多少」。所以顺序从 `A1 → D` 改成 **`D → A1(BA 内)`**。
4. **`probe_depth_field` 不删，改用途**：它现在是一个已经证明「对乘性场零增益」的**阴性对照**，保留作为 P3' 的回归测试底座（BA 内估计器必须能在这份数据上不动、在注入场上显著响应——正好是 §2 那三行的反向判据）。

## 5. 复现命令

```bash
# 零增益：三次注入，输出极差应基本不变
./build/msvc-release/sfc_probe_depth_field.exe config/tum_freiburg2_desk.yaml \
  --traj results/bench_w0-fr2_desk_fr2_desk.txt \
  --gt /e/forwork/FishBot/rgbd_dataset_freiburg2_desk/groundtruth.txt
./build/msvc-release/sfc_probe_depth_field.exe ... --inject results/depth_field_fr2_desk_gt.yaml
./build/msvc-release/sfc_probe_depth_field.exe ... --inject results/synth_field_sq.yaml

# 基线依赖：1.195 / 2.875 / 3.703 / 10.597 %
./build/msvc-release/sfc_probe_depth_field.exe ... --offsets -1,1
./build/msvc-release/sfc_probe_depth_field.exe ... --offsets -3,3
./build/msvc-release/sfc_probe_depth_field.exe ... --offsets -12,12
```

> 构建注意：`build/tmp_reconfigure.bat`（`VCPKG_ROOT` 必须用正斜杠，否则 cmake 生成的
> `vcpkg-dependencies/toolchain.cmake` 里 `include("C:\dev\vcpkg/...")` 是非法转义）。
> 调用：`MSYS_NO_PATHCONV=1 cmd.exe /c 'build\tmp_reconfigure.bat sfc_probe_depth_field'`。

## 6. 失败长相（留给以后看这份文档的人）

如果将来有人再做「多视一致性标定深度场」，出现下面任一条就是重蹈本次的覆辙：

- 方程右边同时出现「观测深度」和「由同一深度投出来的预测深度」——场必然抵消。
- 注入已知场后输出不变（做一次 `--inject` 就知道，成本 5 分钟）。
- 输出幅度随帧间隔线性增长（那是几何伪影，不是深度）。
- 单观测点占多数的数据集上「量出了」很干净的场（干净恰恰是可疑）。
