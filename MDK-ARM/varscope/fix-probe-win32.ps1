# fix-probe-win32.ps1
# 修复 CMSIS-DAP v2 探针的 WinUSB 设备接口 GUID 丢失问题。
#
# 症状：
#   OpenOCD:  Warn : could not claim interface: Operation not supported or unimplemented
#             Error: error reading data: Entity not found
#             Error: CMSIS-DAP command CMD_INFO failed.
#   pyOCD  :  usb.util.claim_interface(...) -> NotImplementedError: Operation not supported
#
# 原因：
#   设备被重新枚举到了新的注册表实例，该实例的
#   "Device Parameters\DeviceInterfaceGUIDs" 缺失。
#   WinUSB 因此不暴露 CMSIS-DAP v2 的设备接口，
#   libusb 的 WinUsb_Initialize 失败，claim_interface 返回 NOT_SUPPORTED。
#
# 做法：把缺失的 GUID 补回去，然后重启设备让其重新加载。
#       本脚本只增补这一个值，不动其它任何设置。
#
# 需要管理员权限（会自动弹 UAC）。
param(
    [string]$VidPid = 'VID_FAED&PID_4870',
    [string]$InterfaceGuid = '{CDB3B5AD-293B-4663-AA36-1AAE46463776}',
    [string]$OpenOcdCfg = ''
)

$ErrorActionPreference = 'Stop'

# ---------- 自提权 ----------
$isAdmin = ([Security.Principal.WindowsPrincipal] `
    [Security.Principal.WindowsIdentity]::GetCurrent()
).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

if (-not $isAdmin) {
    Write-Host '需要管理员权限，正在请求提权（请在弹出的 UAC 对话框点「是」）...' -ForegroundColor Yellow
    $childArgs = @(
        '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $PSCommandPath,
        '-VidPid', $VidPid, '-InterfaceGuid', $InterfaceGuid
    )
    if ($OpenOcdCfg) { $childArgs += @('-OpenOcdCfg', $OpenOcdCfg) }
    try {
        Start-Process -FilePath 'powershell.exe' -ArgumentList $childArgs -Verb RunAs -Wait
    } catch {
        Write-Host '提权被取消或被拒绝，未做任何修改。' -ForegroundColor Red
        exit 2
    }
    exit 0
}

Write-Host '以管理员身份运行。' -ForegroundColor Green
Write-Host ''

# ---------- 关掉可能占用探针的程序 ----------
$busy = @()
foreach ($name in 'VarScope', 'openocd', 'UV4') {
    $procs = Get-Process -Name $name -ErrorAction SilentlyContinue
    if ($procs) {
        $busy += $name
        $procs | Stop-Process -Force -ErrorAction SilentlyContinue
    }
}
if ($busy.Count -gt 0) {
    Write-Host ("已结束占用程序: " + ($busy -join ', ')) -ForegroundColor Yellow
    Start-Sleep -Milliseconds 800
}

# ---------- 定位当前在用的 MI_00 ----------
$present = @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid&MI_00\*" })

if ($present.Count -eq 0) {
    Write-Host "没找到在用的 WinUSB 接口 (USB\$VidPid&MI_00\*)。" -ForegroundColor Red
    Write-Host '请确认探针已插好，然后重试。' -ForegroundColor Red
    exit 1
}

Write-Host ("找到 {0} 个在用实例:" -f $present.Count) -ForegroundColor Cyan
$present | ForEach-Object { Write-Host ("  " + $_.InstanceId) }

$fixed = 0
$already = 0

foreach ($dev in $present) {
    $regPath = "HKLM:\SYSTEM\CurrentControlSet\Enum\$($dev.InstanceId)\Device Parameters"
    Write-Host ''
    Write-Host ("处理: " + $dev.InstanceId)

    if (-not (Test-Path $regPath)) {
        Write-Host "  跳过：注册表路径不存在 -> $regPath" -ForegroundColor DarkYellow
        continue
    }

    $current = (Get-ItemProperty -Path $regPath -Name 'DeviceInterfaceGUIDs' -ErrorAction SilentlyContinue)
    if ($current -and $current.DeviceInterfaceGUIDs) {
        Write-Host ("  已有 DeviceInterfaceGUIDs = " + ($current.DeviceInterfaceGUIDs -join '; ')) -ForegroundColor DarkGray
        $already++
        continue
    }

    try {
        New-ItemProperty -Path $regPath -Name 'DeviceInterfaceGUIDs' `
            -PropertyType MultiString -Value @($InterfaceGuid) -Force | Out-Null
    } catch {
        Write-Host ("  写入失败: " + $_.Exception.Message) -ForegroundColor Red
        exit 1
    }

    $verify = (Get-ItemProperty -Path $regPath -Name 'DeviceInterfaceGUIDs' -ErrorAction SilentlyContinue)
    if ($verify -and ($verify.DeviceInterfaceGUIDs -contains $InterfaceGuid)) {
        Write-Host ("  已补上 DeviceInterfaceGUIDs = " + $InterfaceGuid) -ForegroundColor Green
        $fixed++
    } else {
        Write-Host '  写入后校验失败！' -ForegroundColor Red
        exit 1
    }
}

if ($fixed -eq 0 -and $already -gt 0) {
    Write-Host ''
    Write-Host 'GUID 本来就是齐全的，说明问题不在这里。' -ForegroundColor Yellow
    Write-Host '建议直接拔插探针，或换一个 USB 口再试。' -ForegroundColor Yellow
    exit 3
}

# ---------- 重启设备让设置生效 ----------
Write-Host ''
Write-Host '重启设备使设置生效...' -ForegroundColor Cyan
$parents = @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid\*" -and $_.InstanceId -notlike '*&MI_*' })
foreach ($p in $parents) {
    Write-Host ("  " + $p.InstanceId)
    & pnputil /restart-device $p.InstanceId 2>&1 | ForEach-Object { Write-Host ("    " + $_) }
}
Start-Sleep -Seconds 3

# ---------- 复查 ----------
Write-Host ''
$after = @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid*" })
$bad = @($after | Where-Object { $_.Status -ne 'OK' })
Write-Host ("重新枚举后设备数: {0}，状态异常: {1}" -f $after.Count, $bad.Count)

# ---------- 可选：直接验证能否连接 ----------
if ($OpenOcdCfg -and (Test-Path $OpenOcdCfg)) {
    $ocd = Get-Command openocd -ErrorAction SilentlyContinue
    if ($ocd) {
        Write-Host ''
        Write-Host '用 OpenOCD 验证连接...' -ForegroundColor Cyan
        $out = & $ocd.Source -c 'gdb_port 61501' -c 'telnet_port disabled' -c 'tcl_port 61502' `
            -f $OpenOcdCfg -c 'init' -c 'shutdown' 2>&1
        $out | ForEach-Object { Write-Host ("  " + $_) }
        if ($out -match 'Cortex-M4|cpu') {
            Write-Host '连接成功 ✅' -ForegroundColor Green
            exit 0
        }
        Write-Host '仍然失败，请拔插探针或换个 USB 口。' -ForegroundColor Yellow
        exit 4
    }
}

Write-Host ''
Write-Host '修复完成。回 VarScope 重新点「连接」试试。' -ForegroundColor Green
exit 0
