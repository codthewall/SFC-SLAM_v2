# 开发环境搭建（Windows）

记录本机已完成的工具链安装，便于换机复现与排查。

## 1. 编译器：MSVC（VS 2022 Build Tools）

```powershell
winget install --id Microsoft.VisualStudio.2022.BuildTools --silent `
  --accept-package-agreements --accept-source-agreements `
  --override "--add Microsoft.VisualStudio.Workload.VCTools --includeRecommended --quiet --norestart --wait"
```

安装位置：`C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools`

验证：

```powershell
$vcvars = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
cmd /c "call `"$vcvars`" && cl"
```

实测版本：MSVC 14.44.35207，Windows SDK 10.0.26100.0。

## 2. CMake 与 Ninja

CMake 由 winget 安装，**不在 PATH 中**，实际路径：

```
C:\Users\<user>\AppData\Local\Microsoft\WinGet\Packages\Kitware.CMake_Microsoft.Winget.Source_8wekyb3d8bbwe\cmake-4.4.4-windows-x86_64\bin
```

Ninja 手动下载解压（winget 下载受网络影响失败）：

```
C:\dev\tools\ninja\ninja.exe    # 1.13.2
```

两者均已写入用户级 `Path`。

## 3. vcpkg

```powershell
git clone --depth 1 https://github.com/microsoft/vcpkg.git C:\dev\vcpkg
C:\dev\vcpkg\bootstrap-vcpkg.bat -disableMetrics
```

- `VCPKG_ROOT=C:\dev\vcpkg`（用户级环境变量）
- baseline commit：`ba33ef1a2fb3c6519e819cd767bb8fd1677f1323`（已写入 `vcpkg.json`）

### 网络注意事项

本机访问 GitHub 的 `git clone` / `ls-remote` 需要代理：

```powershell
$env:HTTP_PROXY="http://127.0.0.1:7890"
$env:HTTPS_PROXY="http://127.0.0.1:7890"
```

vcpkg 下载依赖时会自动读取这两个环境变量（bootstrap 与 install 都验证通过）。
若未设代理，表现为 `Recv failure: Connection was reset` 或 `Failed to connect to github.com:443`。

## 4. 依赖安装

```powershell
cd <repo>
$env:HTTP_PROXY="http://127.0.0.1:7890"
$env:HTTPS_PROXY="http://127.0.0.1:7890"
C:\dev\vcpkg\vcpkg.exe install --triplet x64-windows --x-manifest-root=.
```

依赖清单见 `vcpkg.json`。**注意**：opencv4 的 `core` 不是 feature，必须用 `default-features: false` 关闭默认特性再显式列所需特性，否则 vcpkg 报
`the feature "core" cannot be in a dependency's feature list`。

## 5. 构建与测试

```powershell
cmake --preset msvc
cmake --build --preset msvc
ctest --preset msvc
```

> CMake 加载 vcpkg toolchain 依赖 `VCPKG_ROOT` 环境变量，新开终端才会生效。
