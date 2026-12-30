@echo off
rem Build the Manta PC development runner with MSVC (x64).
rem Usage: pc\build.bat [msvc|gcc]
setlocal enabledelayedexpansion
cd /d "%~dp0\.."

set MODE=%~1
if "%MODE%"=="" set MODE=msvc

set SRC=pc\main.cpp pc\window.cpp src\ee\step.cpp src\ee\mmi.cpp src\ee\cop2.cpp src\ee\translate.cpp src\bus.cpp src\system.cpp src\vu.cpp src\hw\dmac.cpp src\hw\vif.cpp src\hw\gif.cpp src\hw\ipu.cpp src\hw\gs.cpp src\loader\elf.cpp src\loader\iso.cpp

if not exist build_pc mkdir build_pc

if /i "%MODE%"=="msvc" goto msvc

rem GCC/MinGW/MSYS2 build (non-Windows target or a native MinGW g++ in PATH).
g++ -std=c++17 -O2 -I src %SRC% -o build_pc\manta.exe
exit /b %ERRORLEVEL%

:msvc
set VSWHERE="%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set VSDIR=
for /f "usebackq delims=" %%i in (`%VSWHERE% -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath 2^>nul`) do set VSDIR=%%i
if "%VSDIR%"=="" (
    echo Manta: Visual Studio with C++ tools was not found.
    exit /b 1
)
call "%VSDIR%\Common7\Tools\VsDevCmd.bat" -arch=amd64 -no_logo >nul
if errorlevel 1 exit /b 1
cl /nologo /MP /std:c++17 /O2 /EHsc /utf-8 /W3 /D_CRT_SECURE_NO_WARNINGS /I src /Fe:build_pc\manta.exe /Fo:build_pc\ %SRC% user32.lib gdi32.lib
exit /b %ERRORLEVEL%
