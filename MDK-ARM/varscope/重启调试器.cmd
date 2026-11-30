@echo off
rem ============================================================
rem  Re-enumerate the debug probe without unplugging it.
rem  Fixes: "error reading data: Entity not found" and the
rem  recurring "CMSIS-DAP command CMD_INFO failed" caused by a
rem  wedged WinUSB handle.
rem  Needs admin - UAC will pop up.
rem  ASCII only on purpose (cmd.exe mis-parses UTF-8 Chinese).
rem ============================================================
setlocal
title Restart debug probe
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0restart-probe.ps1"
echo.
echo Press any key to close...
pause >nul
endlocal