@echo off
rem Builds the game plugin and its tests:  build.cmd [dll|tests|all]   (default dll)
rem Needs Visual Studio or its Build Tools with "Desktop development with C++".
setlocal
rem If Visual Studio is not found by itself:  set VSDIR=C:\path\to\it   first.
if not defined VSDIR call :find "%ProgramFiles(x86)%"
if not defined VSDIR call :find "%SystemDrive%\Program Files (x86)"
if not exist "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" (echo Visual Studio C++ tools not found, set VSDIR to their folder & exit /b 1)
call "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" >nul || exit /b 1
cd /d "%~dp0"
set "WHAT=%~1"
if "%WHAT%"=="" set "WHAT=dll"
set "CXX=cl /nologo /O2 /MT /EHsc /std:c++17 /W3 /D_CRT_SECURE_NO_WARNINGS"
if /i "%WHAT%"=="tests" goto :tests
rc /nologo /fo matrix_standalone.res matrix_standalone.rc || exit /b 1
%CXX% /LD matrix_standalone.cpp matrix_standalone.res /Fe:matrix_standalone.dll /link /DLL /Brepro || exit /b 1
if /i "%WHAT%"=="dll" exit /b 0
:tests
for %%t in (test_core test_vis test_effect standalone_harness) do %CXX% %%t.cpp /Fe:%%t.exe || exit /b 1
exit /b 0

:find
set "VSW=%~1\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSW%" exit /b 0
"%VSW%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath > "%TEMP%\matrix_vsdir.txt"
set /p VSDIR=<"%TEMP%\matrix_vsdir.txt"
del "%TEMP%\matrix_vsdir.txt"
exit /b 0
