# SFC-SLAM_v2

从零实现、模块化可替换的视觉 SLAM（VSLAM）库，首个里程碑对标 ORB-SLAM3 的 RGB-D 单线程「前向跟踪 + 局部建图」能力。

- 首版只支持 RGB-D（深度图 + 彩色图）
- 优化用 LM（g2o），后期自研替换
- 单线程、无回环，C++ 核心代码，Windows/MSVC/vcpkg 工具链
- 模块化抽象接口，特征提取 / 相机 / 优化后端均可替换

## 文档

- [PLAN.md](PLAN.md) — 分步实现计划（每步验收标准 + 回退点 + git tag）
- [CODE-RULES.md](CODE-RULES.md) — 编码约束
- [GLOSSARY.md](GLOSSARY.md) — 领域术语
- [docs/adr/](docs/adr/) — 架构决策记录
- [docs/setup.md](docs/setup.md) — 开发环境搭建（toolchain 实际路径、网络代理、vcpkg 踩坑）

## 依赖

OpenCV · Eigen · g2o · yaml-cpp · GoogleTest · spdlog（统一由 vcpkg manifest 声明）

## 构建

Ninja 生成器不会自动加载 MSVC 环境，直接用 `cmake --preset` 会因 `cl.exe` 不在 PATH 而失败。用封装脚本：

```powershell
.\scripts\build.ps1              # 配置 + 构建 + 测试（Debug）
.\scripts\build.ps1 -Release     # Release
.\scripts\build.ps1 -Configure   # 只配置
.\scripts\build.ps1 -Test        # 只跑测试
.\scripts\build.ps1 -Clean       # 清空构建目录
```

等价的手工步骤（需先 `call vcvars64.bat`）：

```powershell
cmake --preset msvc
cmake --build --preset msvc
ctest --preset msvc
```

## 运行

```powershell
.\build\msvc\sfc_slam_run.exe config\tum_rgbd.yaml
```

## 评测

TUM RGB-D 数据集（`freiburg1_xyz` 等），轨迹输出后用 `evo` / TUM 官方脚本计算 ATE / RPE。

## 许可

待定
