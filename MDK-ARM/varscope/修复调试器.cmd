@echo off
rem ============================================================
rem  Fix the CMSIS-DAP probe's lost WinUSB interface GUID.
rem
rem  Symptom it repairs:
rem    Warn : could not claim interface: Operation not supported
rem    Error: error reading data: Entity not found
rem    Error: CMSIS-DAP command CMD_INFO failed.
rem
rem  Cause: the device got re-enumerated as a NEW registry
rem  instance whose "DeviceInterfaceGUIDs" value is missing,
rem  so WinUSB no longer exposes the CMSIS-DAP v2 interface
rem  and libusb's WinUsb_Initialize fails.
rem
rem  This only ADDS that one missing value, then restarts the
rem  device. Nothing else is modified.
rem
rem  Needs admin - a UAC prompt will appear, click Yes.
rem  ASCII only on purpose (cmd.exe mis-parses UTF-8 Chinese).
rem ============================================================
setlocal
title Fix debug probe (WinUSB GUID)
cd /d "%~dp0"

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0fix-probe-win32.ps1" -OpenOcdCfg "%~dp0stm32f407-daplink.cfg"
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo [OK] Fixed. Go back to VarScope and press "Connect".
) else if "%RC%"=="3" (
    echo [INFO] GUID was already present - not the cause.
) else (
    echo [FAILED] exit code %RC% - see messages above.
)
echo.
echo Press any key to close...
pause >nul
endlocal
