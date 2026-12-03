@echo off
REM Launch Qt Creator with a Visual Studio environment already loaded.
REM
REM Why: Qt Creator on this machine does not register any MSVC toolchain
REM (toolchains.xml only lists MinGW), so its MSVC kit cannot fill in the
REM vcvars environment on its own and every configure dies at the compiler
REM identification step. Starting the IDE from a shell that has already run
REM vcvars64 gives the whole process tree INCLUDE/LIB/PATH, so CMake + Ninja
REM can drive cl.exe even though the kit itself is incomplete.
REM ASCII only: cmd reads .bat as GBK.
setlocal
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
if errorlevel 1 (
  echo [ERROR] vcvars64.bat not found.
  exit /b 1
)
set PATH=C:\dev\tools\ninja;C:\Qt\6.12.1\msvc2022_64\bin;%PATH%

start "" "C:\Qt\Tools\QtCreator\bin\qtcreator.exe" "E:\forwork\FishBot\SFC-SLAM_v2\CMakeLists.txt"
endlocal
