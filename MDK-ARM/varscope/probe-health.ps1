# probe-health.ps1
# 一键体检：判断调试器处于什么状态，并给出下一步该做什么。不需要管理员权限。
param(
    [string]$VidPid = 'VID_FAED&PID_4870',
    [string]$OpenOcdCfg = '',
    [string]$InterfaceGuid = '{CDB3B5AD-293B-4663-AA36-1AAE46463776}'
)

$ErrorActionPreference = 'Stop'
if (-not $OpenOcdCfg) { $OpenOcdCfg = Join-Path $PSScriptRoot 'stm32f407-daplink.cfg' }

$issue = @()
function Section($t) { Write-Host ""; Write-Host $t -ForegroundColor Cyan }
function RunNative($exe, [string[]]$argv) {
    # 原生程序往 stderr 写日志时，Stop 模式会当异常抛出，这里临时放宽
    $prev = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try { return (& $exe @argv 2>&1) } finally { $ErrorActionPreference = $prev }
}

Section '1. 设备是否在位'
$all = @(Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
    Where-Object { $_.InstanceId -like "USB\$VidPid*" })
if ($all.Count -eq 0) {
    Write-Host '  X 找不到探针' -ForegroundColor Red
    Write-Host '    => 探针没插好。请插好 USB 后重跑本脚本。' -ForegroundColor Yellow
    exit 1
}
$miList = @($all | Where-Object { $_.InstanceId -like '*&MI_*' })
Write-Host ("  OK 设备节点 {0} 个，其中子接口 {1} 个" -f $all.Count, $miList.Count) -ForegroundColor Green
foreach ($d in $miList) { Write-Host ("     " + $d.FriendlyName + "  [" + $d.Status + "]") -ForegroundColor DarkGray }
$bad = @($all | Where-Object { $_.Status -ne 'OK' })
if ($bad.Count -gt 0) {
    Write-Host ("  X 有 {0} 个节点状态异常" -f $bad.Count) -ForegroundColor Red
    $bad | ForEach-Object { Write-Host ("    " + $_.InstanceId + " -> " + $_.Status) }
    $issue += 'device-status'
}

Section '2. WinUSB 接口 GUID（决定 libusb 能否接管）'
$mi00 = @($all | Where-Object { $_.InstanceId -like '*&MI_00*' })
if ($mi00.Count -eq 0) {
    Write-Host '  ? 没找到 MI_00 接口' -ForegroundColor DarkYellow
    $issue += 'device-status'
} else {
    foreach ($d in $mi00) {
        $rp = "HKLM:\SYSTEM\CurrentControlSet\Enum\$($d.InstanceId)\Device Parameters"
        $v = Get-ItemProperty -Path $rp -Name 'DeviceInterfaceGUIDs' -ErrorAction SilentlyContinue
        if ($v -and ($v.DeviceInterfaceGUIDs -contains $InterfaceGuid)) {
            Write-Host ("  OK 已存在: " + ($v.DeviceInterfaceGUIDs -join '; ')) -ForegroundColor Green
        } else {
            Write-Host '  X DeviceInterfaceGUIDs 缺失' -ForegroundColor Red
            Write-Host '    => 跑一次「修复调试器.cmd」（需要管理员）' -ForegroundColor Yellow
            $issue += 'guid'
        }
    }
}

Section '3. 用 OpenOCD 实际连一次'
$ocd = Get-Command openocd -ErrorAction SilentlyContinue
if (-not $ocd) {
    Write-Host '  ? 找不到 openocd（不在 PATH），跳过' -ForegroundColor DarkYellow
} elseif (-not (Test-Path $OpenOcdCfg)) {
    Write-Host ('  ? cfg 不存在: ' + $OpenOcdCfg) -ForegroundColor DarkYellow
} else {
    $out = RunNative $ocd.Source @('-c','gdb_port 61901','-c','telnet_port disabled','-c','tcl_port 61902','-f',$OpenOcdCfg,'-c','init','-c','targets','-c','shutdown')
    $text = ($out | ForEach-Object { $_.ToString() }) -join "`n"
    if ($text -match 'Cortex-M\d') {
        Write-Host '  OK 连接成功，目标芯片已识别' -ForegroundColor Green
        $out | Where-Object { $_ -match 'Cortex-M|DPIDR' } | ForEach-Object { Write-Host ('     ' + $_) }
        Section '结论'
        Write-Host '  一切正常，可以直接用 VarScope。' -ForegroundColor Green
        exit 0
    }
    Write-Host '  X 连接失败，关键日志:' -ForegroundColor Red
    $out | Where-Object { $_ -match 'Error|Warn|Using CMSIS' } | Select-Object -Last 8 |
        ForEach-Object { Write-Host ('     ' + $_) }
    if ($text -match 'could not claim interface') { $issue += 'claim' }
    elseif ($text -match 'Entity not found')     { $issue += 'wedged' }
    elseif ($text -match 'CMD_INFO failed')      { $issue += 'no-response' }
    else                                          { $issue += 'unknown' }
}

Section '结论与下一步'
if ($issue -contains 'device-status') {
    Write-Host '  设备管理器里有节点异常。' -ForegroundColor Yellow
    Write-Host '  => 把探针 USB 拔下来重插；仍不行换个 USB 口。' -ForegroundColor Yellow
}
if ($issue -contains 'guid') {
    Write-Host '  WinUSB 接口 GUID 缺失（libusb 无法接管）。' -ForegroundColor Yellow
    Write-Host '  => 双击「修复调试器.cmd」，点 UAC 的「是」。' -ForegroundColor Yellow
}
if ($issue -contains 'claim') {
    Write-Host '  libusb 接管接口被拒（同 GUID 问题）。' -ForegroundColor Yellow
    Write-Host '  => 双击「修复调试器.cmd」。' -ForegroundColor Yellow
}
if (($issue -contains 'no-response') -or ($issue -contains 'wedged') -or ($issue -contains 'unknown')) {
    Write-Host '  探针不响应命令（管道通了但设备不应答）。' -ForegroundColor Yellow
    Write-Host ''
    Write-Host '  => 把探针的 USB 头从电脑上拔下来，等 2 秒再插回。' -ForegroundColor Yellow
    Write-Host '     注意：拔 SWD 那一侧没用，必须断开给探针供电的 USB。' -ForegroundColor Yellow
    Write-Host '     「修复调试器.cmd」只让 Windows 重新枚举，不会给探针断电。' -ForegroundColor Yellow
    Write-Host ''
    Write-Host '  另外确认目标板已上电（SWD 的 vtref 要有电压）。' -ForegroundColor Yellow
}
if ($issue.Count -eq 0) {
    Write-Host '  未能定位，请把上面日志发出来。' -ForegroundColor DarkYellow
    exit 2
}
exit 1