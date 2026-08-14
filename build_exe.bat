@echo off
setlocal
cd /d "%~dp0"

rem CD1 v1.6/v2.0/v2.1/v2.2/v2.4/v2.5/v2.6 is released only through this wrapper. Do not restore the old
rem bare PyInstaller command or copy an unsigned test EXE to the workspace.
rem
rem Why: Windows Smart App Control decides whether a downloaded EXE has a
rem trusted publisher before our Python code starts. An asInvoker manifest,
rem administrator permission, filename changes, ZIP packaging, or local
rem success cannot create publisher trust. Only a valid, trusted Authenticode
rem signature (or Store-managed signing) addresses that gate safely.
rem
rem This wrapper therefore separates unsigned local testing from release.
rem A release must pass certificate discovery, SHA-256 signing, timestamping,
rem signature verification, version-resource checks, and offline startup.
rem The whole payload directory is embedded, including
rem cd1_process_memory_temperature.py and the operator-owned Runtime7 files.
rem
rem Normal usage (requires a trusted code-signing certificate):
rem   set CD1_SIGN_CERT_THUMBPRINT=<certificate thumbprint>
rem   build_exe.bat
rem
rem Local-only package test (never copied over the distributable EXE):
rem   build_exe.bat unsigned-test [1.6, 2.0, 2.1, 2.2, 2.4, 2.5 or 2.6] [Runtime7 directory]
rem Signing environment check (does not build or read private-key material):
rem   build_exe.bat check-signing

if /i "%~1"=="check-signing" (
    powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\check_release_signing.ps1"
) else if /i "%~1"=="unsigned-test" (
    if "%~2"=="" (
        powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_release.ps1" -Mode UnsignedTest
    ) else if "%~3"=="" (
        powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_release.ps1" -Mode UnsignedTest -AppVersion "%~2"
    ) else (
        powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_release.ps1" -Mode UnsignedTest -AppVersion "%~2" -RuntimeDirectory "%~3" -PublishUnsigned
    )
) else (
    powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0build_release.ps1" -Mode Release
)

exit /b %errorlevel%
