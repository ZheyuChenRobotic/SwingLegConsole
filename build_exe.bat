@echo off
setlocal
cd /d "%~dp0"

set "BUILD_ROOT=%~dp0.build"
set "DIST_DIR=%~dp0dist_v0.9.0"
if not exist "%BUILD_ROOT%" mkdir "%BUILD_ROOT%"

set "APP_PYTHON=python"
if exist "D:\SwingLegConsoleEnv\Scripts\python.exe" set "APP_PYTHON=D:\SwingLegConsoleEnv\Scripts\python.exe"

"%APP_PYTHON%" -m PyInstaller --noconfirm --noconsole --name SwingLegConsole_CD1_OneClick --icon "%CD%\resources\app.ico" --add-data "%CD%\resources;resources" --add-data "%CD%\payload\cd1_joint_motion_test.txt;payload" --add-data "%CD%\payload\cd1_direct_controller.cpp;payload" --add-data "%CD%\payload\cd1_cycle_controller.cpp;payload" --add-data "%CD%\payload\cd1_factory_joint_isolator.cpp;payload" --paths "%CD%" --workpath "%BUILD_ROOT%\work_oneclick" --specpath "%BUILD_ROOT%\spec_oneclick" --distpath "%DIST_DIR%" "%CD%\app.py"

if errorlevel 1 (
    echo Build failed.
    exit /b 1
)
echo Build completed: %DIST_DIR%\SwingLegConsole_CD1_OneClick\SwingLegConsole_CD1_OneClick.exe
