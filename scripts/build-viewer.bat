@echo off
REM Build the viewer (Release). Double-click or run from any cmd.
REM ASCII only on purpose: cmd.exe reads .bat as GBK, UTF-8 Chinese would break parsing.
setlocal
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
if errorlevel 1 (
  echo [ERROR] vcvars64.bat not found. Check Visual Studio Build Tools.
  exit /b 1
)
set PATH=C:\dev\tools\ninja;C:\Qt\6.12.1\msvc2022_64\bin;%PATH%
cd /d "%~dp0.."

cmake --preset msvc-viewer
if errorlevel 1 (
  echo [ERROR] CMake configure failed.
  exit /b 1
)

cmake --build --preset msvc-viewer
set BUILD_EXIT=%ERRORLEVEL%
if not "%BUILD_EXIT%"=="0" (
  echo [ERROR] Build failed, exit %BUILD_EXIT%.
  exit /b %BUILD_EXIT%
)

REM Postcondition: cmake --build has been seen returning 0 while LINK reported
REM LNK1104 (target .exe locked by a running viewer), so prove the binary exists
REM and print its timestamp - a stale exe is then obvious instead of silent.
if not exist "build\msvc-release\sfc_viewer.exe" (
  echo [ERROR] sfc_viewer.exe missing after a reported-successful build.
  exit /b 1
)
for %%f in ("build\msvc-release\sfc_viewer.exe") do echo Binary: %%~tf  %%~zf bytes

echo.
echo Done: build\msvc-release\sfc_viewer.exe
endlocal
