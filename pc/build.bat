@echo off
rem Build the Manta PC runner and the headless autotest tool with MSVC (x64).
rem Usage: pc\build.bat [msvc|gcc]
setlocal enabledelayedexpansion
cd /d "%~dp0\.."

set MODE=%~1
if "%MODE%"=="" set MODE=msvc

set CORE=src\ee\step.cpp src\ee\mmi.cpp src\ee\cop2.cpp src\ee\translate.cpp src\ee\translate_x64.cpp src\bus.cpp src\system.cpp src\audio.cpp src\vu.cpp src\hw\dmac.cpp src\hw\vif.cpp src\hw\gif.cpp src\hw\ipu.cpp src\hw\gs.cpp src\loader\elf.cpp src\loader\iso.cpp
set SRC=pc\main.cpp pc\window.cpp pc\gl_renderer.cpp pc\launcher.cpp pc\gamepad.cpp pc\audio_out.cpp %CORE%
set GUISRC=pc\winmain.cpp pc\main.cpp pc\window.cpp pc\gl_renderer.cpp pc\launcher.cpp pc\gamepad.cpp pc\audio_out.cpp %CORE%
set AUTOSRC=pc\autotest.cpp %CORE%

if not exist build_pc mkdir build_pc

if /i "%MODE%"=="msvc" goto msvc

rem GCC/MinGW/MSYS2 build (non-Windows target or a native MinGW g++ in PATH).
g++ -std=c++17 -O2 -I src -I src/ee -I src/hw -I src/loader %SRC% -o build_pc\manta.exe -lopengl32 -lgdi32 -luser32 -ldinput8 -ldxguid -lwinmm
if errorlevel 1 exit /b %ERRORLEVEL%
g++ -std=c++17 -O2 -I src -I src/ee -I src/hw -I src/loader %AUTOSRC% -o build_pc\manta_autotest.exe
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
for %%D in (obj_main obj_gui obj_auto) do if not exist build_pc\%%D mkdir build_pc\%%D

rem Console development runner (automation / CLI).
cl /nologo /MP /std:c++17 /O2 /EHsc /utf-8 /W3 /D_CRT_SECURE_NO_WARNINGS /I src /Fe:build_pc\manta.exe /Fo:build_pc\obj_main\ %SRC% user32.lib gdi32.lib opengl32.lib shell32.lib comdlg32.lib ole32.lib dinput8.lib dxguid.lib winmm.lib
if errorlevel 1 exit /b %ERRORLEVEL%

rem GUI build for double-click / drag-and-drop testing: Manta.exe next to README.
cl /nologo /MP /std:c++17 /O2 /EHsc /utf-8 /W3 /D_CRT_SECURE_NO_WARNINGS /D MANTA_GUI_SUBSYSTEM /I src /Fe:Manta.exe /Fo:build_pc\obj_gui\ %GUISRC% user32.lib gdi32.lib opengl32.lib shell32.lib comdlg32.lib ole32.lib dinput8.lib dxguid.lib winmm.lib /link /SUBSYSTEM:WINDOWS
if errorlevel 1 exit /b %ERRORLEVEL%

rem Headless autotest tool.
cl /nologo /MP /std:c++17 /O2 /EHsc /utf-8 /W3 /D_CRT_SECURE_NO_WARNINGS /I src /Fe:build_pc\manta_autotest.exe /Fo:build_pc\obj_auto\ %AUTOSRC%
exit /b %ERRORLEVEL%
