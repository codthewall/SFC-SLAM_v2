@echo off
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
set "PATH=C:\dev\tools\ninja;C:\Users\1\AppData\Local\Microsoft\WinGet\Packages\Kitware.CMake_Microsoft.Winget.Source_8wekyb3d8bbwe\cmake-4.4.4-windows-x86_64\bin;C:\Qt\6.12.1\msvc2022_64\bin;%PATH%"
cd /d "%~dp0"
cmake --build build\msvc-release --target %1
