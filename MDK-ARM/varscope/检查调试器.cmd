@echo off
rem ============================================================
rem  Probe health check - tells you exactly what is wrong and
rem  what to do next. No admin needed.
rem
rem  It checks:
rem    1. is the device present / any PnP problem
rem    2. WinUSB interface GUID (needed by libusb)
rem    3. does OpenOCD actually reach the target
rem
rem  ASCII only on purpose (cmd.exe mis-parses UTF-8 Chinese).
rem ============================================================
setlocal
title Debug probe health check
cd /d "%~dp0"

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0probe-health.ps1" -OpenOcdCfg "%~dp0stm32f407-daplink.cfg"
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo [OK] Probe is healthy.
) else (
    echo [ATTENTION] See the advice above.
)
echo.
echo Press any key to close...
pause >nul
endlocal
