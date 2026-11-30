@echo off
rem ============================================================
rem  Create a VarScope companion folder for any Keil5 project.
rem
rem  What it does:
rem    <project>\MDK-ARM\varscope\
rem        sync-elf.ps1                  axf -> elf
rem        keil-autosync.ps1             toggle build hook
rem        <chip>-stlink/daplink/jlink.cfg
rem        .gitignore  README.md
rem        <project>.elf                 generated now
rem
rem  Usage:
rem    double-click and type the project path, OR
rem    drag the project folder onto this .cmd
rem
rem  ASCII only on purpose (cmd.exe mis-parses UTF-8 Chinese).
rem ============================================================
setlocal
title Setup VarScope companion folder
cd /d "%~dp0"

set "ROOT=%~1"
if not "%ROOT%"=="" goto :havepath

echo ------------------------------------------------------------
echo  Enter the Keil project ROOT folder, for example:
echo    C:\Users\you\Documents\Github\DJ-Mailun_Infantry
echo  (the folder that contains MDK-ARM\)
echo ------------------------------------------------------------
echo.
set "ROOT="
set /p ROOT=Project path: 

:havepath
if "%ROOT%"=="" (
    echo [ERROR] No path given.
    goto :end
)

set "ROOT=%ROOT:"=%"
set "ROOT=%ROOT:'=%"

echo.
echo Project: %ROOT%
echo.

echo Enable auto-sync after every Keil build? [y/N]
set "AUTO="
set /p AUTO=Your choice: 
echo.

set "EXTRA="
if /I "%AUTO%"=="y" set "EXTRA=-EnableAutoSync"
if /I "%AUTO%"=="yes" set "EXTRA=-EnableAutoSync"

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup-varscope.ps1" -ProjectRoot "%ROOT%" %EXTRA%
set "RC=%ERRORLEVEL%"

echo.
if "%RC%"=="0" (
    echo [OK] Done.
) else if "%RC%"=="2" (
    echo [INFO] Folder already exists. Re-run with -Force to overwrite scripts.
) else (
    echo [FAILED] exit code %RC% - see messages above.
)

:end
echo.
echo Press any key to close...
pause >nul
endlocal
