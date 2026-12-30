@echo off
setlocal
cd /d "%~dp0"
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
set "PATH=%PATH%;%ProgramFiles%\Git\cmd;%ProgramFiles%\CMake\bin"

where git >nul 2>nul || call :install Git.Git
call :findvc
if not defined VCOK call :install Microsoft.VisualStudio.2022.BuildTools --override "--passive --wait --norestart --add Microsoft.VisualStudio.Workload.VCTools --includeRecommended"
call :findvc
if not defined VCOK goto :novc

call :findcmake
if not defined CMAKE call :install Kitware.CMake
if not defined CMAKE call :findcmake

where git >nul 2>nul || (echo Git is missing. Restart the PC and run this again. & goto :fail)
if not defined CMAKE (echo CMake is missing. Restart the PC and run this again. & goto :fail)

if not exist models mkdir models
for %%F in (2026_ferrari_sf-26.glb 2026_mercedes_w17.glb 2026_audi_r26.glb 2026_redbull_rb22.glb suzuka_circuit_2001_layout.glb circuit_de_la_sarthe_le_mans_1989_layout.glb) do call :model %%F
call :model wind_tunnel.glb
if defined MISSING goto :fail
if not exist models\sky.hdr curl -L --fail -o models\sky.hdr https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/2k/kloofendal_48d_partly_cloudy_puresky_2k.hdr
if not exist models\sky.hdr echo HDRI download failed. The game will use its own sky.

set "CMAKE_GENERATOR="
if exist build rmdir /s /q build
"%CMAKE%" -S . -B build -G "%GEN%" -A x64 -DCMAKE_POLICY_VERSION_MINIMUM=3.5 || goto :fail
"%CMAKE%" --build build --config Release --parallel || goto :fail
copy /y "build\Release\f1game.exe" "f1game.exe" >nul || goto :fail
echo Done. Created "%~dp0f1game.exe"
pause
exit /b 0

:install
where winget >nul 2>nul || (echo winget not found. Install "App Installer" from the Microsoft Store. & exit /b 1)
echo Installing %1 ...
winget install -e --id %* --accept-package-agreements --accept-source-agreements
exit /b

:findvc
set "VCOK="
set "GEN=Visual Studio 17 2022"
if exist "%VSWHERE%" for /f "usebackq delims=" %%i in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (set "VCOK=1" & set "VSDIR=%%i")
if exist "%VSWHERE%" for /f "usebackq tokens=1 delims=." %%v in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationVersion`) do if "%%v"=="18" set "GEN=Visual Studio 18 2026"
exit /b

:findcmake
set "CMAKE=%VSDIR%\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
if exist "%CMAKE%" exit /b
set "CMAKE=%ProgramFiles%\CMake\bin\cmake.exe"
if exist "%CMAKE%" exit /b
set "CMAKE="
exit /b

:novc
echo C++ tools are missing. Open "Visual Studio Installer", add "Desktop development with C++", then run this again.
goto :fail

:model
if exist "models\%1" exit /b
if exist "%1" (copy "%1" models >nul & exit /b)
if exist "%USERPROFILE%\Downloads\%1" (copy "%USERPROFILE%\Downloads\%1" models >nul & exit /b)
echo Missing model: put %1 in the models folder.
set "MISSING=1"
exit /b

:fail
echo.
echo Stopped. Copy the messages above if you need help.
pause
exit /b 1
