@echo off
setlocal
cd /d "%~dp0"

set "ENV_DIR=D:\SwingLegConsoleEnv"
echo Creating Python environment at %ENV_DIR%
python -m venv "%ENV_DIR%"
if errorlevel 1 goto :failed

"%ENV_DIR%\Scripts\python.exe" -m pip install --upgrade pip
if errorlevel 1 goto :failed
"%ENV_DIR%\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 goto :failed

echo Environment is ready: %ENV_DIR%
pause
exit /b 0

:failed
echo Environment setup failed. Check network and Python installation.
pause
exit /b 1
