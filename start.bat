@echo off
setlocal
cd /d "%~dp0"

set "APP_PYTHON=python"
if exist "D:\SwingLegConsoleEnv\Scripts\python.exe" set "APP_PYTHON=D:\SwingLegConsoleEnv\Scripts\python.exe"

"%APP_PYTHON%" -c "import PyQt5, paramiko, xlsxwriter" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Missing PyQt5, Paramiko, or XlsxWriter.
    echo Run install_environment_to_D.bat first.
    pause
    exit /b 1
)

"%APP_PYTHON%" "%~dp0app.py" %*
set "APP_EXIT=%errorlevel%"
if not "%APP_EXIT%"=="0" (
    echo [ERROR] Swing Leg Console exited with code %APP_EXIT%.
    pause
)
exit /b %APP_EXIT%
