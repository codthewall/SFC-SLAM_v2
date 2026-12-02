@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul 2>&1
cd /d E:\forwork\FishBot\SFC-SLAM_v2
build\msvc\sfc_slam_run.exe config\tum_freiburg1_desk2.yaml > results\t1_regression.log 2>&1
echo RUN_EXIT=%ERRORLEVEL%
