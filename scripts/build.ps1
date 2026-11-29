# SFC-SLAM_v2 build entry (Windows / MSVC / Ninja)
#
# Why this script exists: the Ninja generator does NOT auto-load the MSVC
# environment, so a bare `cmake` call fails because cl.exe is not on PATH.
# We must import vcvars64.bat first.
#
# Usage:
#   .\scripts\build.ps1              # configure + build + test (Debug)
#   .\scripts\build.ps1 -Release     # Release
#   .\scripts\build.ps1 -Configure   # configure only
#   .\scripts\build.ps1 -Build       # build only
#   .\scripts\build.ps1 -Test        # test only
#   .\scripts\build.ps1 -Clean       # remove build directory

[CmdletBinding()]
param(
  [switch]$Release,
  [switch]$Configure,
  [switch]$Build,
  [switch]$Test,
  [switch]$Clean
)

$ErrorActionPreference = 'Stop'
$repoRoot = Split-Path -Parent $PSScriptRoot

# ---------------------------------------------------------------------------
# Locate toolchain
# ---------------------------------------------------------------------------
$vcvars = 'C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat'
if (-not (Test-Path $vcvars)) {
  throw "vcvars64.bat not found: $vcvars. Install VS 2022 Build Tools first (see docs/setup.md)."
}

$cmakeBin = 'C:\Users\1\AppData\Local\Microsoft\WinGet\Packages\Kitware.CMake_Microsoft.Winget.Source_8wekyb3d8bbwe\cmake-4.4.4-windows-x86_64\bin'
$ninjaBin = 'C:\dev\tools\ninja'
$env:PATH = "$ninjaBin;$cmakeBin;$env:PATH"

if (-not $env:VCPKG_ROOT) {
  $env:VCPKG_ROOT = 'C:\dev\vcpkg'
}

$preset = 'msvc'
$buildSub = 'build/msvc'
if ($Release) {
  $preset = 'msvc-release'
  $buildSub = 'build/msvc-release'
}
$buildDir = Join-Path $repoRoot $buildSub

# ---------------------------------------------------------------------------
# Default action: configure + build + test
# ---------------------------------------------------------------------------
if (-not ($Configure -or $Build -or $Test -or $Clean)) {
  $Configure = $true
  $Build = $true
  $Test = $true
}

if ($Clean) {
  if (Test-Path $buildDir) {
    Remove-Item -Recurse -Force $buildDir
    Write-Host "Removed $buildDir"
  }
  return
}

# ---------------------------------------------------------------------------
# Run cmake inside the vcvars environment
# ---------------------------------------------------------------------------
function Invoke-InMsvcEnv {
  param([string]$Command)

  # 顺序不能反：vcvars64.bat 会用注册表里的 PATH 重新拼一遍环境变量，
  # 先加进去的 ninja/cmake 会被它挤掉，configure 于是报「找不到 Ninja」。
  $batch = "@echo off`r`ncall `"$vcvars`" >nul 2>&1`r`nif errorlevel 1 exit /b 1`r`nset `"PATH=$ninjaBin;$cmakeBin;%PATH%`"`r`n$Command`r`n"
  $tmp = [System.IO.Path]::GetTempFileName() + '.bat'
  Set-Content -Path $tmp -Value $batch -Encoding ASCII
  try {
    cmd /c "`"$tmp`""
    if ($LASTEXITCODE -ne 0) {
      throw "Command failed (exit $LASTEXITCODE): $Command"
    }
  } finally {
    Remove-Item -Force $tmp -ErrorAction SilentlyContinue
  }
}

Push-Location $repoRoot
try {
  if ($Configure) {
    Write-Host "=== Configure (preset=$preset) ===" -ForegroundColor Cyan
    # manifest 模式每次 configure 都要去 GitHub 拉 vcpkg registry 的 baseline，
    # 断网或网络抖动时直接 configure 失败。仓库里已经有一份装好的
    # vcpkg_installed/，存在时就走它，把依赖解析变成本地操作。
    $localDeps = Join-Path $repoRoot 'vcpkg_installed'
    $configureArgs = "cmake --preset $preset"
    if (Test-Path $localDeps) {
      $configureArgs += " -DVCPKG_MANIFEST_MODE=OFF -DVCPKG_INSTALLED_DIR=$localDeps"
    }
    Invoke-InMsvcEnv $configureArgs
  }
  if ($Build) {
    Write-Host "=== Build (preset=$preset) ===" -ForegroundColor Cyan
    Invoke-InMsvcEnv "cmake --build --preset $preset"
  }
  if ($Test) {
    Write-Host "=== Test (preset=$preset) ===" -ForegroundColor Cyan
    Invoke-InMsvcEnv "ctest --preset $preset"
  }
} finally {
  Pop-Location
}

Write-Host "=== Done ===" -ForegroundColor Green
