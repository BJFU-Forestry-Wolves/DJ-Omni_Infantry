# sync-elf.ps1  —— 通用版
# 自动发现本工程下所有 *.axf（Keil 编译产物，本身就是 ELF），
# 同步成本目录里同名的 .elf，供 VarScope 使用。
#
# 注意：本目录必须放在 MDK-ARM 下（本脚本的上一级会被当成搜索根）。
# 换工程也能直接用，不需要改工程名。
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File .\sync-elf.ps1
#   ... -WhatIf   只看会做什么
#   ... -Quiet    只输出必要信息（给 Keil 编译后钩子用）
[CmdletBinding(SupportsShouldProcess = $true)]
param(
    [switch]$Quiet
)

$ErrorActionPreference = 'Stop'

$varScopeDir = $PSScriptRoot
$searchRoot = Split-Path -Parent $varScopeDir

if (-not $Quiet) {
    Write-Host '================================================'
    Write-Host '  Keil 编译产出 .axf  -->  VarScope 使用的 .elf'
    Write-Host '================================================'
    Write-Host ''
}

if (@(Get-Process -Name VarScope -ErrorAction SilentlyContinue).Count -gt 0) {
    Write-Host '提示：VarScope 正在运行。若它已加载该 elf，复制可能失败——建议先关掉 VarScope。' -ForegroundColor Yellow
}

# 1) 找出所有 .axf（排除本目录）
$axfFiles = @(Get-ChildItem -Path $searchRoot -Recurse -File -Filter '*.axf' -ErrorAction SilentlyContinue |
    Where-Object { -not $_.FullName.StartsWith($varScopeDir, [System.StringComparison]::OrdinalIgnoreCase) })

if ($axfFiles.Count -eq 0) {
    Write-Host "没找到 .axf（搜索目录：$searchRoot）" -ForegroundColor DarkYellow
    Write-Host '先在 Keil 里编译一次，再运行本脚本。' -ForegroundColor DarkYellow
    exit 1
}

# 2) 同名的话只取最新的一个
$latest = @{}
foreach ($f in $axfFiles) {
    $key = $f.BaseName
    if (-not $latest.ContainsKey($key) -or $f.LastWriteTime -gt $latest[$key].LastWriteTime) {
        $latest[$key] = $f
    }
}

$updated = 0
$skipped = 0
$failed = 0

foreach ($name in ($latest.Keys | Sort-Object)) {
    $axf = $latest[$name]
    $dest = Join-Path $varScopeDir ($name + '.elf')

    # 确认确实是 ELF：0x7F 'E' 'L' 'F'
    $fs = [System.IO.File]::OpenRead($axf.FullName)
    try {
        $magic = New-Object byte[] 4
        [void]$fs.Read($magic, 0, 4)
    } finally { $fs.Dispose() }

    if (-not ($magic[0] -eq 0x7F -and $magic[1] -eq 0x45 -and $magic[2] -eq 0x4C -and $magic[3] -eq 0x46)) {
        Write-Host ("[{0}] 跳过：不是 ELF 文件" -f $name) -ForegroundColor DarkYellow
        $skipped++
        continue
    }

    # 只在 axf 比 elf 新时才复制
    if ((Test-Path $dest) -and (Get-Item $dest).LastWriteTime -ge $axf.LastWriteTime) {
        if (-not $Quiet) {
            Write-Host ("[{0}] 已是最新（{1}）" -f $name, (Get-Item $dest).LastWriteTime.ToString('MM-dd HH:mm:ss')) -ForegroundColor DarkGray
        }
        $skipped++
        continue
    }

    if (-not $PSCmdlet.ShouldProcess($dest, "从 $($axf.Name) 同步")) { continue }

    try {
        Copy-Item $axf.FullName $dest -Force -ErrorAction Stop
    } catch {
        Write-Host ("[{0}] 失败：{1}" -f $name, $_.Exception.Message) -ForegroundColor Red
        Write-Host '        如果 VarScope 正开着并加载了这个 elf，先关掉它再试。' -ForegroundColor Red
        $failed++
        continue
    }

    $sizeKb = [math]::Round((Get-Item $dest).Length / 1KB)
    Write-Host ("[{0}] 已同步 → {0}.elf  ({1} KB, {2})" -f $name, $sizeKb, (Get-Item $dest).LastWriteTime.ToString('MM-dd HH:mm:ss')) -ForegroundColor Green
    $updated++
}

if (-not $Quiet) {
    Write-Host ''
    Write-Host ("完成：更新 {0}，跳过 {1}，失败 {2}" -f $updated, $skipped, $failed)
}

if ($failed -gt 0) { exit 1 }
exit 0