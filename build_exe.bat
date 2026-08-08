@echo off
setlocal
cd /d "%~dp0"

set "BUILD_ROOT=%~dp0.build\release_exe"
set "DIST_DIR=%~dp0.."
set "APP_NAME=CD1_SwingLegConsole_20260807_v1.5"
rem The whole payload directory is embedded, including cd1_process_memory_temperature.py.
if not exist "%BUILD_ROOT%" mkdir "%BUILD_ROOT%"

if not exist "%CD%\..\7\swing_leg_run" (
    echo Missing embedded Runtime7 binary: %CD%\..\7\swing_leg_run
    exit /b 1
)
if not exist "%CD%\..\7\swing_leg_run.ini" (
    echo Missing embedded Runtime7 INI: %CD%\..\7\swing_leg_run.ini
    exit /b 1
)
if not exist "%CD%\..\ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb" (
    echo Missing embedded ECAN package: %CD%\..\ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb
    exit /b 1
)

set "APP_PYTHON=python"
if exist "D:\SwingLegConsoleEnv\Scripts\python.exe" set "APP_PYTHON=D:\SwingLegConsoleEnv\Scripts\python.exe"
if exist "C:\Python314\python.exe" set "APP_PYTHON=C:\Python314\python.exe"

"%APP_PYTHON%" -m PyInstaller --noconfirm --clean --onefile --noconsole --name "%APP_NAME%" --icon "%CD%\resources\app.ico" --add-data "%CD%\resources;resources" --add-data "%CD%\payload;payload" --add-data "%CD%\..\7;7" --add-data "%CD%\..\ecan-master.v2.3.7+4d8e15.arm64.2607241515.deb;resources" --paths "%CD%" --workpath "%BUILD_ROOT%\work" --specpath "%BUILD_ROOT%\spec" --distpath "%DIST_DIR%" "%CD%\app.py"

if errorlevel 1 (
    echo Build failed.
    exit /b 1
)
echo Build completed: %DIST_DIR%\%APP_NAME%.exe
