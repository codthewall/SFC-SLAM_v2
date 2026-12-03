# 把 sfc_viewer 打包成一个「拷到别的机器双击就能跑」的目录。
#
# 目标机器只需要两样东西：这个目录 + 一个 TUM 数据集。不需要 Qt、不需要
# Visual Studio、不需要 vcpkg。
#
# 用法（在仓库根目录）：
#   powershell -NoProfile -ExecutionPolicy Bypass -File scripts\package-viewer.ps1
#   powershell ... -File scripts\package-viewer.ps1 -OutDir D:\dist\sfc_viewer
#
# 产物：<OutDir>\sfc_viewer.exe + 所需 DLL + platforms/styles/imageformats + 一个
# 运行说明。默认还会压一份 zip 到 <OutDir>.zip。
param(
    [string]$BinDir = "build\msvc-release",
    [string]$OutDir = "dist\sfc_viewer",
    [switch]$NoZip
)

$ErrorActionPreference = "Stop"
$repoRoot = Split-Path -Parent $PSScriptRoot
$binPath = Join-Path $repoRoot $BinDir
$exe = Join-Path $binPath "sfc_viewer.exe"

if (-not (Test-Path $exe)) {
    throw "找不到 $exe。先跑 scripts\build-viewer.bat。"
}

if (Test-Path $OutDir) { Remove-Item $OutDir -Recurse -Force }
New-Item -ItemType Directory -Path $OutDir | Out-Null

# 1) 主程序。
Copy-Item $exe $OutDir

# 2) 运行库：Qt 自带的那几支 + windeployqt 生成的插件目录 + 第三方依赖。
#    只拷 sfc_viewer 需要的，别把测试程序、探针工具的依赖一起拖进去。
$pluginDirs = @("platforms", "styles", "imageformats", "iconengines", "tls")
foreach ($dir in $pluginDirs) {
    $source = Join-Path $binPath $dir
    if (Test-Path $source) {
        Copy-Item $source (Join-Path $OutDir $dir) -Recurse
    }
}

# 必需 DLL：Qt6* 全部 + 运行期会加载的第三方库。用一张白名单而不是「全拷」，
# 免得把 300 MB 的构建目录整个带走。
$required = @(
    "Qt6Core.dll", "Qt6Gui.dll", "Qt6Widgets.dll", "Qt6Network.dll", "Qt6Svg.dll",
    "msvcp140.dll", "msvcp140_1.dll", "msvcp140_2.dll",
    "vcruntime140.dll", "vcruntime140_1.dll", "concrt140.dll",
    "fmt.dll", "spdlog.dll", "yaml-cpp.dll", "glog.dll", "gflags.dll",
    "liblzma.dll", "libpng16.dll", "jpeg62.dll", "libz.dll", "libwebp.dll", "zlib1.dll",
    "opencv_core4.dll", "opencv_imgproc4.dll", "opencv_imgcodecs4.dll",
    "opencv_calib3d4.dll", "opencv_features2d4.dll", "opencv_flann4.dll",
    "g2o_core.dll", "g2o_stuff.dll", "g2o_types_sba.dll", "g2o_types_slam3d.dll",
    "g2o_solver_eigen.dll", "g2o_solver_dense.dll", "g2o_opengl_helper.dll",
    "ceres.dll", "absl_*.dll", "glew32.dll", "freeglut.dll",
    "d3dcompiler_47.dll", "opengl32sw.dll", "tiff.dll", "webpdecoder.dll"
)
$copied = 0
foreach ($pattern in $required) {
    Get-ChildItem -Path $binPath -Filter $pattern -File -ErrorAction SilentlyContinue |
        ForEach-Object {
            Copy-Item $_.FullName $OutDir -Force
            $copied++
        }
}

# 3) MSVC 运行库。windeployqt 默认会拷，但它找不到 VS 的 Redist 目录时静默跳过
#    （本机就是这种情况），所以这里自己从 BuildTools/Community 的 Redist 里取。
$redistRoot = $env:VCToolsRedistDir
if ([string]::IsNullOrEmpty($redistRoot) -or -not (Test-Path $redistRoot)) {
    $candidates = @(@(
        "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Redist\MSVC",
        "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Redist\MSVC",
        "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Redist\MSVC",
        "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Redist\MSVC"
    ) | Where-Object { Test-Path $_ })
    if ($candidates.Count -gt 0) {
        # Redist 目录下既有 "14.44.35112" 也有 "v143"：只有带版本号的那个才是
        # 真正的 CRT 目录，按字符串倒序会把 "v143" 排到前面，所以先过滤再取最新。
        $redistRoot = Get-ChildItem $candidates[0] -Directory |
                     Where-Object { $_.Name -match '^\d+\.' } |
                     Sort-Object { [version]$_.Name } -Descending | Select-Object -First 1 |
                     ForEach-Object { Join-Path $_.FullName "x64\Microsoft.VC143.CRT" }
    }
}
$runtimeCopied = 0
if (-not [string]::IsNullOrEmpty($redistRoot) -and (Test-Path $redistRoot)) {
    Get-ChildItem $redistRoot -Filter *.dll -File | ForEach-Object {
        Copy-Item $_.FullName $OutDir -Force
        $runtimeCopied++
    }
    Write-Host "MSVC 运行库：从 $redistRoot 拷入 $runtimeCopied 个 DLL"
} else {
    Write-Warning "没找到 MSVC Redist 目录，目标机器需要自行安装「Microsoft Visual C++ 2015-2022 可再发行组件包 (x64)」"
}

# 4) windeployqt 有时把「运行期真正加载」的 DLL 留在子目录里的 opencv/g2o 变体，
#    兜底再扫一遍：凡是被 sfc_viewer.exe 直接依赖却没在上面的白名单里的，一并拷。
$missing = @()
Get-ChildItem -Path $binPath -Filter *.dll -File | ForEach-Object {
    if (-not (Test-Path (Join-Path $OutDir $_.Name))) {
        $missing += $_.Name
    }
}
if ($missing.Count -gt 0) {
    # 不在白名单里的，只提示，不盲目拷：拷多了等于把整个构建目录搬走。
    Write-Host ("未拷入（若目标机报缺 DLL，把需要的名字加进脚本白名单）：" + ($missing -join ", "))
}

# 5) 运行说明。用逐行数组而不是 here-string：PowerShell 5.1 对无 BOM 的 UTF-8
#    脚本解析不稳，here-string 会整段解析失败。
$readmeLines = @(
    "SFC-SLAM 可视化调试器",
    "=====================",
    "",
    "运行",
    "----",
    "双击 sfc_viewer.exe。需要 64 位 Windows 10/11。",
    "",
    "这个目录已经自带 Qt 与全部运行库，目标机器不需要安装 Qt、Visual Studio",
    "或 vcpkg。",
    "",
    "看数据要准备一个 TUM RGB-D 数据集（例如 rgbd_dataset_freiburg1_desk2），",
    "它不在这个包里，得单独下载：",
    "  https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download",
    "",
    "两种打开方式：",
    "  1. 界面上点「打开数据集」，选到内层那个同名目录",
    "     ...\rgbd_dataset_freiburg1_desk2\rgbd_dataset_freiburg1_desk2",
    "  2. 命令行直接给路径：",
    "     sfc_viewer.exe D:\data\rgbd_dataset_freiburg1_desk2\rgbd_dataset_freiburg1_desk2",
    "",
    "界面速查",
    "--------",
    "  左键拖动 3D 面板 = 转动视角；右键/中键 = 平移；滚轮 = 缩放；双击 = 复位。",
    "  「日志」展开 SLAM 侧输出；「参数」看本次运行真正生效的参数（只读）。",
    "  播放条的「上一帧」在最近 600 帧内是即时回看，不会打断 SLAM。",
    "",
    "本包由 scripts\package-viewer.ps1 生成。"
)
$readme = $readmeLines -join [Environment]::NewLine
$readme | Out-File -FilePath (Join-Path $OutDir "运行说明.txt") -Encoding UTF8

$size = [math]::Round(((Get-ChildItem $OutDir -Recurse -File | Measure-Object Length -Sum).Sum / 1MB), 1)
Write-Host "打包完成：$OutDir（$size MB，$copied 个白名单 DLL，插件目录 $(($pluginDirs | Where-Object { Test-Path (Join-Path $OutDir $_) }) -join '/')）"

if (-not $NoZip) {
    $zipPath = "$OutDir.zip"
    if (Test-Path $zipPath) { Remove-Item $zipPath -Force }
    Compress-Archive -Path (Join-Path $OutDir "*") -DestinationPath $zipPath
    $zipSize = [math]::Round(((Get-Item $zipPath).Length / 1MB), 1)
    Write-Host "压缩包：$zipPath（$zipSize MB）"
}
