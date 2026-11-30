# restart-probe.ps1
# 让 Windows 重新枚举调试器（等价于拔插一次，但不用动线）。
#
# 用途：探针枚举正常，但 OpenOCD 报
#       "error reading data: Entity not found"
#       或反复 "CMSIS-DAP command CMD_INFO failed"，
#       说明 WinUSB 句柄已失效，需要重新枚举。
#
# 用法（需要管理员；直接跑会弹 UAC）：
#   powershell -ExecutionPolicy Bypass -File .\restart-probe.ps1
param(
    [string]$VidPid = 'VID_FAED&PID_4870'
)

$ErrorActionPreference = 'Stop'

$isAdmin = ([Security.Principal.WindowsPrincipal] `
    [Security.Principal.WindowsIdentity]::GetCurrent()
).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)

if (-not $isAdmin) {
    Write-Host '需要管理员权限，正在请求提权...' -ForegroundColor Yellow
    $childArgs = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $PSCommandPath, '-VidPid', $VidPid)
    try {
        Start-Process -FilePath 'powershell.exe' -ArgumentList $childArgs -Verb RunAs -Wait
    } catch {
        Write-Host '提权被取消或被拒绝。' -ForegroundColor Red
        exit 2
    }
    exit 0
}

# 提示用户先关掉占用探针的程序
$busy = @()
foreach ($name in 'VarScope', 'openocd', 'UV4') {
    $p = Get-Process -Name $name -ErrorAction SilentlyContinue
    if ($p) { $busy += $name }
}
if ($busy.Count -gt 0) {
    Write-Host ("检测到这些程序正在运行：" + ($busy -join ', ')) -ForegroundColor Yellow
    Write-Host '如果它们占着调试器，重启设备会失败。建议先关闭。' -ForegroundColor Yellow
    Write-Host ''
}

# 找目标是"USB 复合设备"的父节点（重启父节点会连带重枚举所有子接口）
$parents = Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid\*" -and $_.InstanceId -notlike '*&MI_*' }

if (-not $parents) {
    Write-Host "没找到设备：USB\$VidPid\*" -ForegroundColor Red
    Write-Host '探针可能没插好，或 PID/VID 变了。' -ForegroundColor Red
    exit 1
}

$ok = 0
$failed = 0
foreach ($dev in $parents) {
    Write-Host ("重启设备: " + $dev.InstanceId) -ForegroundColor Cyan
    $out = & pnputil /restart-device $dev.InstanceId 2>&1
    $out | ForEach-Object { Write-Host ("  " + $_) }
    if ($LASTEXITCODE -eq 0) { $ok++ } else { $failed++ }
}

Write-Host ''
Start-Sleep -Seconds 2

# 复查
$after = Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid*" }
$bad = @($after | Where-Object { $_.Status -ne 'OK' })
Write-Host ("重新枚举后设备数: {0}，状态异常: {1}" -f $after.Count, $bad.Count)

if ($failed -gt 0) {
    Write-Host '部分设备重启失败。最保险的办法还是把探针拔下来重插一次。' -ForegroundColor Yellow
    exit 1
}
Write-Host '完成。回 VarScope 重新点「连接」试试。' -ForegroundColor Green
exit 0
