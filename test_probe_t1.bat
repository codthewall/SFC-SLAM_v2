@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
set "PATH=C:\dev\tools\ninja;C:\Users\1\AppData\Local\Microsoft\WinGet\Packages\Kitware.CMake_Microsoft.Winget.Source_8wekyb3d8bbwe\cmake-4.4.4-windows-x86_64\bin;%PATH%"
cd /d E:\forwork\FishBot\SFC-SLAM_v2
ctest --preset msvc --output-on-failure
echo CTEST_EXIT=%ERRORLEVEL%
