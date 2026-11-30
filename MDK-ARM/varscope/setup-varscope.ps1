# setup-varscope.ps1
# 给任意一个 Keil5 工程，一键生成 VarScope 配套目录。
#
# 生成内容（放在 <工程>\MDK-ARM\varscope\ 下）：
#   sync-elf.ps1              自动发现 .axf 并同步成 .elf
#   keil-autosync.ps1         编译后自动同步的开关
#   同步 ELF.cmd              双击手动同步
#   编译后自动同步-开关.cmd     双击开关全自动同步
#   <芯片>-stlink/daplink/jlink.cfg   OpenOCD 配置
#   .gitignore                忽略生成的 *.elf
#   README.md                 说明
#   以及由当前 .axf 生成的 .elf
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File .\setup-varscope.ps1 -ProjectRoot "D:\path\to\Project"
#   可选 -EnableAutoSync  顺便开启 Keil 编译后自动同步
param(
    [string]$ProjectRoot,
    [string]$Chip,
    [switch]$EnableAutoSync,
    [switch]$Force
)

$ErrorActionPreference = 'Stop'
$templateDir = $PSScriptRoot

function Fail($msg) {
    Write-Host $msg -ForegroundColor Red
    exit 1
}

# ---------------------------------------------------------------- 1. 工程根
if (-not $ProjectRoot) {
    Fail '请用 -ProjectRoot 指定 Keil 工程根目录。'
}
if (-not (Test-Path $ProjectRoot)) {
    Fail "目录不存在：$ProjectRoot"
}
$ProjectRoot = (Resolve-Path $ProjectRoot).Path
Write-Host "工程根目录: $ProjectRoot" -ForegroundColor Cyan

# ---------------------------------------------------------------- 2. 找 uvprojx
$projects = @(Get-ChildItem -Path $ProjectRoot -Recurse -File -Filter '*.uvprojx' -ErrorAction SilentlyContinue |
    Where-Object { $_.FullName -notlike '*\varscope\*' })

if ($projects.Count -eq 0) {
    Fail @'
没找到 .uvprojx。
请确认这是个 Keil5 工程（工程文件通常在 <工程>\MDK-ARM\xxx.uvprojx）。
'@
}

Write-Host ''
Write-Host ("找到 {0} 个 Keil 工程:" -f $projects.Count) -ForegroundColor Cyan
$projects | ForEach-Object { Write-Host ('  ' + $_.FullName.Replace($ProjectRoot, '.')) }

# 取所有工程的共同父目录，varscope 就建在那里（一般是 MDK-ARM）
$dirs = @($projects | ForEach-Object { $_.DirectoryName })   # 注意 @()：单个结果时 PowerShell 会退化成字符串
$common = $dirs[0]
foreach ($d in $dirs) {
    while (-not $d.StartsWith($common, [System.StringComparison]::OrdinalIgnoreCase)) {
        $common = Split-Path $common -Parent
        if (-not $common) { break }
    }
}
if (-not $common) { $common = Split-Path $projects[0].DirectoryName -Parent }

$varScopeDir = Join-Path $common 'varscope'
Write-Host ''
Write-Host "配套目录: $varScopeDir" -ForegroundColor Cyan

if ((Test-Path $varScopeDir) -and -not $Force) {
    $existing = @(Get-ChildItem $varScopeDir -Force -ErrorAction SilentlyContinue)
    if ($existing.Count -gt 0) {
        Write-Host '该目录已存在且非空。加 -Force 可覆盖其中的脚本文件（不会删别的）。' -ForegroundColor Yellow
        exit 2
    }
}

# ---------------------------------------------------------------- 3. 芯片型号
$device = ''
foreach ($p in $projects) {
    $m = [regex]::Match((Get-Content $p.FullName -Raw), '<Device>([^<]+)</Device>')
    if ($m.Success) { $device = $m.Groups[1].Value; break }
}

$chipName = 'stm32f4'
$family = 'stm32f4x'
if ($Chip) {
    $family = $Chip
} elseif ($device) {
    $cm = [regex]::Match($device, '(STM32[A-Z]\d{3})')
    if ($cm.Success) { $chipName = $cm.Groups[1].Value.ToLower() }

    $map = @{
        'STM32F0' = 'stm32f0x'; 'STM32F1' = 'stm32f1x'; 'STM32F2' = 'stm32f2x'
        'STM32F3' = 'stm32f3x'; 'STM32F4' = 'stm32f4x'; 'STM32F7' = 'stm32f7x'
        'STM32H7' = 'stm32h7x'; 'STM32G0' = 'stm32g0x'; 'STM32G4' = 'stm32g4x'
        'STM32L0' = 'stm32l0x'; 'STM32L1' = 'stm32l1x'; 'STM32L4' = 'stm32l4x'
        'STM32L5' = 'stm32l5x'; 'STM32U5' = 'stm32u5x'; 'STM32WB' = 'stm32wbx'
    }
    $prefix = $chipName.Substring(0, 7).ToUpper()
    if ($map.ContainsKey($prefix)) {
        $family = $map[$prefix]
    } else {
        Write-Host ("芯片 $device 没有内置映射，OpenOCD target 默认用 stm32f4x，必要时请改 cfg。" ) -ForegroundColor Yellow
    }
}
Write-Host ''
Write-Host ("芯片: {0}    OpenOCD target: {1}" -f $(if ($device) { $device } else { '(未知)' }), $family) -ForegroundColor Cyan

# ---------------------------------------------------------------- 4. 建目录
if (-not (Test-Path $varScopeDir)) {
    New-Item -ItemType Directory -Path $varScopeDir -Force | Out-Null
    Write-Host "已创建: $varScopeDir" -ForegroundColor Green
}

$utf8Bom = New-Object System.Text.UTF8Encoding($true)
$ascii = New-Object System.Text.ASCIIEncoding

function WriteFile($name, $content) {
    $path = Join-Path $varScopeDir $name
    $ext = [System.IO.Path]::GetExtension($name).ToLower()
    if ($ext -eq '.cmd') {
        [System.IO.File]::WriteAllText($path, ($content -replace "`r?`n", "`r`n"), $ascii)
    } else {
        [System.IO.File]::WriteAllText($path, ($content -replace "`r?`n", "`r`n"), $utf8Bom)
    }
    Write-Host ('  + ' + $name) -ForegroundColor DarkGray
}

# ---------------------------------------------------------------- 5. 复制脚本
Write-Host ''
Write-Host '写入文件...' -ForegroundColor Cyan

foreach ($script in 'sync-elf.ps1', 'keil-autosync.ps1') {
    $src = Join-Path $templateDir $script
    if (-not (Test-Path $src)) { Fail "模板缺失：$src" }
    Copy-Item $src (Join-Path $varScopeDir $script) -Force
    Write-Host ('  + ' + $script) -ForegroundColor DarkGray
}

# ---------------------------------------------------------------- 6. cfg
$probes = @(
    @{ Suffix = 'stlink';  Name = 'ST-Link V2 / V2-1 / V3';  Body = "source [find interface/stlink.cfg]`r`ntransport select hla_swd" }
    @{ Suffix = 'daplink'; Name = 'DAPLink / CMSIS-DAP';     Body = "source [find interface/cmsis-dap.cfg]`r`ntransport select swd" }
    @{ Suffix = 'jlink';   Name = 'SEGGER J-Link';           Body = "source [find interface/jlink.cfg]`r`ntransport select swd" }
)
foreach ($probe in $probes) {
    $cfg = @"
# VarScope / OpenOCD config
# Target : $device
# Probe  : $($probe.Name)  (SWD)
#
# Usage  : VarScope -> "cfg" field -> select this file
# Note   : ASCII only on purpose, so OpenOCD/Tcl never trips on encoding.

$($probe.Body)

source [find target/$family.cfg]

# 4 MHz is a safe SWD clock; raise to 8000/12000 only if your wiring is short.
adapter speed 4000

reset_config srst_only srst_nogate
"@
    WriteFile ("{0}-{1}.cfg" -f $chipName, $probe.Suffix) $cfg
}

# ---------------------------------------------------------------- 7. 启动器
$manualCmd = @'
@echo off
rem Sync ELF  --  Keil .axf  ->  VarScope .elf
rem ASCII only on purpose: cmd.exe mis-parses UTF-8 Chinese,
rem so every Chinese message is printed by sync-elf.ps1 instead.
setlocal
title Sync ELF for VarScope
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0sync-elf.ps1"
set "RC=%ERRORLEVEL%"
echo.
if "%RC%"=="0" (
    echo [OK] Done. In VarScope just press "Connect" again.
) else (
    echo [FAILED] See the red lines above.
)
echo.
echo Press any key to close...
pause >nul
endlocal
'@
WriteFile '同步 ELF.cmd' $manualCmd

$toggleCmd = @'
@echo off
rem Toggle auto-sync ELF after every Keil build.
rem ASCII only on purpose (cmd.exe mis-parses UTF-8 Chinese);
rem Chinese text is printed by keil-autosync.ps1 instead.
setlocal
title Auto-sync ELF after Keil build - toggle
cd /d "%~dp0"
echo ------------------------------------------------------------
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0keil-autosync.ps1" -Status
echo ------------------------------------------------------------
echo.
echo   [1] Enable  auto-sync after build
echo   [2] Disable auto-sync after build
echo   [3] Exit without changes
echo.
set /p CHOICE=Choose 1 / 2 / 3 then press Enter: 
if "%CHOICE%"=="1" goto :enable
if "%CHOICE%"=="2" goto :disable
echo.
echo No changes made.
goto :end
:enable
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0keil-autosync.ps1" -Enable
goto :show
:disable
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0keil-autosync.ps1" -Disable
goto :show
:show
echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0keil-autosync.ps1" -Status
echo.
echo If it did not take effect, restart Keil so it re-reads the project.
:end
echo.
echo Press any key to close...
pause >nul
endlocal
'@
WriteFile '编译后自动同步-开关.cmd' $toggleCmd

# ---------------------------------------------------------------- 8. .gitignore / README
WriteFile '.gitignore' @'
# 生成的 elf 是编译产物副本，不入库
*.elf
'@

WriteFile 'README.md' @"
# VarScope 配套目录

本目录由 `setup-varscope.ps1` 自动生成，对应工程：

- 工程根：``$ProjectRoot``
- 芯片：``$device``（OpenOCD target ``$family``）

## 里面有什么

| 文件 | 作用 |
|---|---|
| ``同步 ELF.cmd`` | 双击：把最新 ``.axf`` 同步成 ``.elf`` |
| ``编译后自动同步-开关.cmd`` | 双击：开启/关闭「Keil 编译后自动同步」 |
| ``sync-elf.ps1`` | 同步脚本本体，自动发现工程下所有 ``.axf`` |
| ``keil-autosync.ps1`` | 编译后钩子的开关实现 |
| ``$chipName-stlink.cfg`` | ST-Link 探针的 OpenOCD 配置 |
| ``$chipName-daplink.cfg`` | DAPLink / CMSIS-DAP 探针 |
| ``$chipName-jlink.cfg`` | J-Link 探针 |
| ``*.elf`` | 由 ``.axf`` 复制而来，VarScope 用它读变量 |

## 用法

1. Keil 里编译。
2. 双击 ``同步 ELF.cmd``（或先开启「编译后自动同步」，以后就不用点了）。
3. VarScope 里：
   - ``elf`` -> ``$(Split-Path $varScopeDir -Leaf)\<工程名>.elf``
   - ``cfg`` -> 按你用的探针选一个
4. 点「连接」。

改了代码重新编译后，记得让 elf 跟上，否则 VarScope 读到的是旧变量地址。
"@

# ---------------------------------------------------------------- 9. 首次同步
Write-Host ''
Write-Host '首次同步 elf...' -ForegroundColor Cyan
$syncScript = Join-Path $varScopeDir 'sync-elf.ps1'
$syncOut = & powershell -NoProfile -ExecutionPolicy Bypass -File $syncScript 2>&1
$syncOut | ForEach-Object { Write-Host ('  ' + $_) }
$syncRc = $LASTEXITCODE

# ---------------------------------------------------------------- 10. 可选开启钩子
if ($EnableAutoSync) {
    Write-Host ''
    Write-Host '开启 Keil 编译后自动同步...' -ForegroundColor Cyan
    $autoOut = & powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $varScopeDir 'keil-autosync.ps1') -Enable 2>&1
    $autoOut | ForEach-Object { Write-Host ('  ' + $_) }
}

# ---------------------------------------------------------------- 11. 汇总
Write-Host ''
Write-Host '================ 完成 ================' -ForegroundColor Green
$elfs = @(Get-ChildItem $varScopeDir -Filter '*.elf' -ErrorAction SilentlyContinue)
if ($elfs.Count -gt 0) {
    Write-Host '生成的 elf:' -ForegroundColor Green
    $elfs | ForEach-Object { Write-Host ('  {0}  ({1:N0} KB)' -f $_.Name, ($_.Length / 1KB)) }
    Write-Host ''
    Write-Host 'VarScope 里这样填:' -ForegroundColor Cyan
    Write-Host ('  elf: ' + $elfs[0].FullName)
    Write-Host ('  cfg: ' + (Join-Path $varScopeDir ($chipName + '-daplink.cfg')))
} else {
    Write-Host '还没生成 elf —— 先在 Keil 里编译一次，再双击「同步 ELF.cmd」。' -ForegroundColor Yellow
}

if ($syncRc -ne 0) { exit $syncRc }
exit 0
