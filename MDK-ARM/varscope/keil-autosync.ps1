# keil-autosync.ps1  —— 通用版
# 把 sync-elf.ps1 挂到工程里每个 .uvprojx 的 After-Build（编译后自动执行），或取消。
# 自动发现本目录上一级（通常是 MDK-ARM）下的所有 Keil 工程，不需要写死工程名。
#
# 用法：
#   powershell -ExecutionPolicy Bypass -File .\keil-autosync.ps1 -Status
#   powershell -ExecutionPolicy Bypass -File .\keil-autosync.ps1 -Enable
#   powershell -ExecutionPolicy Bypass -File .\keil-autosync.ps1 -Disable
#
# 做法：直接对 .uvprojx 的 <AfterMake> 段做文本替换（不经过 XmlDocument），
#       以最大程度保留原文件的排版与编码。
param(
    [switch]$Enable,
    [switch]$Disable,
    [switch]$Status,
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

$varScopeDir = $PSScriptRoot
$searchRoot = Split-Path -Parent $varScopeDir
$syncScript = Join-Path $varScopeDir 'sync-elf.ps1'

# Keil 开着时改工程文件会被覆盖，先拦住（只读的 -Status 不受影响）
if (-not $Status -and -not $Force -and @(Get-Process -Name UV4 -ErrorAction SilentlyContinue).Count -gt 0) {
    Write-Host '检测到 Keil (UV4) 正在运行，请先关闭 Keil 再操作。' -ForegroundColor Red
    exit 2
}

$projects = @(Get-ChildItem -Path $searchRoot -Recurse -File -Filter '*.uvprojx' -ErrorAction SilentlyContinue |
    Where-Object { -not $_.FullName.StartsWith($varScopeDir, [System.StringComparison]::OrdinalIgnoreCase) })

if ($projects.Count -eq 0) {
    Write-Host "没找到 .uvprojx（搜索目录：$searchRoot）" -ForegroundColor DarkYellow
    exit 1
}

$runCommand = 'powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "{0}" -Quiet' -f $syncScript

function Get-AfterMakeBlock([string]$text) {
    $startTag = '<AfterMake>'
    $endTag = '</AfterMake>'
    $i = $text.IndexOf($startTag, [System.StringComparison]::Ordinal)
    if ($i -lt 0) { return $null }
    $j = $text.IndexOf($endTag, $i, [System.StringComparison]::Ordinal)
    if ($j -lt 0) { return $null }
    return @{ Start = $i; End = $j + $endTag.Length; Text = $text.Substring($i, $j + $endTag.Length - $i) }
}

function Get-BlockState([string]$block) {
    $m = [regex]::Match($block, '<RunUserProg1>\s*(\d+)\s*</RunUserProg1>')
    $enabled = ($m.Success -and $m.Groups[1].Value -eq '1')
    $n = [regex]::Match($block, '<UserProg1Name>(.*?)</UserProg1Name>', [System.Text.RegularExpressions.RegexOptions]::Singleline)
    $name = if ($n.Success) { $n.Groups[1].Value } else { '' }
    return @{ Enabled = $enabled; Name = $name }
}

$changed = 0
$failed = 0
$anyEnabled = $false

foreach ($projFile in $projects) {
    $proj = $projFile.FullName
    $leaf = $projFile.Name

    $bytes = [System.IO.File]::ReadAllBytes($proj)
    $enc = New-Object System.Text.UTF8Encoding($false)
    $text = $enc.GetString($bytes)

    $block = Get-AfterMakeBlock $text
    if ($null -eq $block) {
        Write-Host ("[{0}] 失败：找不到 <AfterMake> 段" -f $leaf) -ForegroundColor Red
        $failed++
        continue
    }

    $state = Get-BlockState $block.Text

    if ($Status) {
        $mark = if ($state.Enabled) { '已开启' } else { '未开启' }
        Write-Host ("[{0}] {1}" -f $leaf, $mark)
        if ($state.Enabled) {
            Write-Host ('        命令: ' + $state.Name) -ForegroundColor DarkGray
            if ($state.Name -like '*sync-elf*') { $anyEnabled = $true }
        }
        continue
    }

    $want = $Enable.IsPresent

    # 开启时：只有「已开启且命令确实是本目录的 sync-elf.ps1」才算无需改动。
    # 工程里原本手动配过别的命令（例如 copy axf）也要换成统一的那条。
    # 关闭时：本来就没开才跳过。
    if ($want) {
        $alreadyOurs = $state.Enabled -and ($state.Name -like '*sync-elf*')
        if ($alreadyOurs) {
            Write-Host ("[{0}] 已经开启且命令正确，无需改动" -f $leaf) -ForegroundColor DarkGray
            $anyEnabled = $true
            continue
        }
        if ($state.Enabled) {
            Write-Host ("[{0}] 原本指向别的命令，替换为统一的同步脚本" -f $leaf) -ForegroundColor DarkYellow
        }
    } elseif (-not $state.Enabled) {
        Write-Host ("[{0}] 已经是关闭状态，无需改动" -f $leaf) -ForegroundColor DarkGray
        continue
    }

    $newBlock = $block.Text
    if ($want) {
        $newBlock = [regex]::Replace($newBlock, '<RunUserProg1>\s*\d+\s*</RunUserProg1>', '<RunUserProg1>1</RunUserProg1>')
        $escaped = [System.Security.SecurityElement]::Escape($runCommand)
        $newBlock = [regex]::Replace($newBlock, '<UserProg1Name>.*?</UserProg1Name>', "<UserProg1Name>$escaped</UserProg1Name>", 'Singleline')
    } else {
        $newBlock = [regex]::Replace($newBlock, '<RunUserProg1>\s*\d+\s*</RunUserProg1>', '<RunUserProg1>0</RunUserProg1>')
        $newBlock = [regex]::Replace($newBlock, '<UserProg1Name>.*?</UserProg1Name>', '<UserProg1Name></UserProg1Name>', 'Singleline')
    }

    $updated = $text.Substring(0, $block.Start) + $newBlock + $text.Substring($block.End)

    $backup = $proj + '.bak-' + (Get-Date -Format 'yyyyMMdd-HHmmss')
    Copy-Item $proj $backup -Force
    [System.IO.File]::WriteAllText($proj, $updated, $enc)

    # 回读校验，不过就回滚
    $check = $enc.GetString([System.IO.File]::ReadAllBytes($proj))
    $vb = Get-AfterMakeBlock $check
    $vs = if ($null -ne $vb) { Get-BlockState $vb.Text } else { $null }
    if ($null -eq $vs -or $vs.Enabled -ne $want) {
        Write-Host ("[{0}] 写入后校验失败！正在回滚..." -f $leaf) -ForegroundColor Red
        Copy-Item $backup $proj -Force
        $failed++
        continue
    }

    Write-Host ("[{0}] {1}  (备份: {2})" -f $leaf, $(if ($want) { '已开启编译后自动同步' } else { '已取消编译后自动同步' }), (Split-Path $backup -Leaf)) -ForegroundColor Green
    $changed++
    if ($want) { $anyEnabled = $true }
}

Write-Host ''
if ($Status) {
    if ($anyEnabled) {
        Write-Host '当前：编译后会自动同步 elf。' -ForegroundColor Green
    } else {
        Write-Host '当前：没有开启自动同步，需要手动双击「同步 ELF.cmd」。' -ForegroundColor Yellow
    }
    exit 0
}

Write-Host ("完成：改动 {0} 个工程，失败 {1} 个" -f $changed, $failed)
if ($failed -gt 0) { exit 1 }
exit 0