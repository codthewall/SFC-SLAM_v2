---
Status: accepted
---

# Windows 原生工具链：MSVC + CMake + vcpkg

项目在 Windows 上原生开发：编译器用 MSVC（Visual Studio 2022 Build Tools），构建系统用 CMake + Ninja，第三方依赖统一由 vcpkg（manifest 模式，`vcpkg.json`）声明与管理。ORB-SLAM3 原版面向 Linux/ROS + Pangolin 生态，我们刻意不走 Linux 容器或双系统，而是直接支持 Windows 原生，因为目标是在本机 Windows 环境完成核心算法开发与 TUM 数据集离线评测；首版可视化以命令行 + 离线轨迹文件评测替代 Pangolin 依赖。

**Considered Options**: Linux(GCC)+ROS+Pangolin（原版生态，但需切换系统/装 ROS）、WSL2（开发体验割裂，GPU/文件系统额外开销）、Windows+MSVC+vcpkg（原生、可复现，依赖由 manifest 锁定）。

**Consequences**: 不依赖 ROS/Pangolin，环境安装脚本可复用 winget + vcpkg；代价是放弃 ORB-SLAM3 现成的 ROS 节点与 Pangolin 可视化，需自建数据集读取与轨迹评测。
