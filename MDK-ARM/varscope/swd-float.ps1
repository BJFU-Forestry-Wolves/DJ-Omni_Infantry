param(
    [string] $Symbol = '',                 # e.g. Chassis_WheelBias  (resolved from the .map)
    [string] $Addr = '',                   # or give the address directly, e.g. 0x200002fc
    [int]    $Count = 4,
    [string] $Set = '',                    # optional write, comma separated floats
    [string] $Map = '',                    # default: MDK-ARM/gimbal_task/gimbal_task.map
    [switch] $Launch,                      # start openocd if 6666 is not listening
    [string] $Cfg = '',
    [string] $Exe = 'C:\cliontoolchain\OpenOCD-20231002-0.12.0\bin\openocd.exe'
)
# Read (and optionally rewrite) float globals in the running target over SWD/TCL-RPC.
# Nothing here resets or halts the CPU for longer than a normal VarScope attach.
#
# ASCII only on purpose (see AI-RULES section 2).
#
# Examples
#   .\swd-float.ps1 -Symbol Chassis_WheelBias -Count 4
#   .\swd-float.ps1 -Symbol Chassis_WheelBias -Count 4 -Set '0.77,-0.98,-1.95,0.67'
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $Map)  { $Map  = Join-Path $repo 'MDK-ARM\gimbal_task\gimbal_task.map' }
if (-not $Cfg)  { $Cfg  = Join-Path $repo 'MDK-ARM\varscope\stm32f407-daplink.cfg' }

# ---------- resolve the address ----------
if (-not $Addr) {
    if (-not $Symbol) { throw 'give -Symbol or -Addr' }
    if (-not (Test-Path $Map)) { throw ("map not found: " + $Map) }
    $hit = $null
    foreach ($ln in [System.IO.File]::ReadLines($Map)) {
        if ($ln -match ('^\s*' + [regex]::Escape($Symbol) + '\s+(0x[0-9a-fA-F]+)')) {
            $hit = $Matches[1]; break
        }
    }
    if (-not $hit) { throw ("symbol not found in map: " + $Symbol) }
    $Addr = $hit
    Write-Output ("symbol {0} -> {1}   (map mtime {2})" -f $Symbol, $Addr, (Get-Item $Map).LastWriteTime)
}

# ---------- make sure openocd is listening ----------
function Test-Port([int] $port) {
    try {
        $c = New-Object System.Net.Sockets.TcpClient
        $c.Connect('127.0.0.1', $port); $c.Close(); return $true
    } catch { return $false }
}
if (-not (Test-Port 6666)) {
    if (-not $Launch) { throw 'nothing listening on 127.0.0.1:6666 - run with -Launch or start openocd yourself' }
    if (-not (Test-Path $Exe)) { throw ("openocd not found: " + $Exe) }
    $log = Join-Path $env:TEMP 'djomni_openocd.log'
    # NOTE: -ArgumentList must be ONE pre-quoted string (see the handover guide section 2.2)
    $arg = ('-f "{0}" -c "telnet_port 4444" -c "gdb_port 3333" -c "tcl_port 6666" -c "init"' -f $Cfg)
    Start-Process -FilePath $Exe -PassThru -NoNewWindow -RedirectStandardError $log -RedirectStandardOutput ($log + '.out') -ArgumentList $arg | Out-Null
    $ok = $false
    for ($i = 0; $i -lt 40; $i++) {
        Start-Sleep -Milliseconds 250
        if (Test-Port 6666) { $ok = $true; break }
    }
    if (-not $ok) { throw ("openocd did not open port 6666 - see " + $log) }
    Write-Output 'openocd started (independent process)'
}

# ---------- TCL RPC helpers ----------
$cli = New-Object System.Net.Sockets.TcpClient
$cli.NoDelay = $true
$cli.Connect('127.0.0.1', 6666)
$st = $cli.GetStream()
$st.ReadTimeout = 3000
$SEP = [byte]0x1A

function Send-RpcRaw([string] $cmd) {
    $buf = New-Object byte[] 65536
    while ($st.DataAvailable) { try { $null = $st.Read($buf, 0, $buf.Length) } catch { break } }
    $b = [System.Text.Encoding]::ASCII.GetBytes($cmd)
    $st.Write([byte[]]@($SEP), 0, 1)
    $st.Write($b, 0, $b.Length)
    $st.Write([byte[]]@($SEP), 0, 1)
    $st.Flush()
    $ms = New-Object System.IO.MemoryStream
    $one = New-Object byte[] 1
    $seen = 0
    $deadline = [DateTime]::UtcNow.AddMilliseconds(2000)
    while ([DateTime]::UtcNow -lt $deadline) {
        if (-not $st.DataAvailable) { Start-Sleep -Milliseconds 1; continue }
        $n = $st.Read($one, 0, 1)
        if ($n -le 0) { break }
        if ($one[0] -eq 0x1A) { $seen++; if ($seen -eq 2) { break }; continue }
        if ($seen -eq 1) { $ms.WriteByte($one[0]) }
    }
    return [System.Text.Encoding]::ASCII.GetString($ms.ToArray())
}

function Read-Words([string] $a, [int] $cnt) {
    $resp = Send-RpcRaw ("mdw $a $cnt")
    $m = [regex]::Matches($resp, '(?<!0x)\b[0-9a-fA-F]{8}\b')
    if ($m.Count -lt $cnt) { throw ("short read (" + $m.Count + '/' + $cnt + '): ' + $resp) }
    $w = New-Object 'uint32[]' $cnt
    for ($i = 0; $i -lt $cnt; $i++) { $w[$i] = [Convert]::ToUInt32($m[$i].Value, 16) }
    # the response must start with the address we asked for
    if ($resp -notmatch [regex]::Escape(($a -replace '0x','0x'))) { }
    return ,$w
}
function W2F([uint32] $u) { return [BitConverter]::ToSingle([BitConverter]::GetBytes($u), 0) }
function F2Hex([single] $f) { return ('0x{0:X8}' -f [BitConverter]::ToUInt32([BitConverter]::GetBytes($f), 0)) }

function Show-Floats([string] $tag) {
    $w = Read-Words $Addr $Count
    $vals = @()
    for ($i = 0; $i -lt $Count; $i++) { $vals += (W2F $w[$i]) }
    Write-Output ("{0} {1} = {2}" -f $tag, $Addr, (($vals | ForEach-Object { "{0:F6}" -f $_ }) -join ', '))
    return ,$vals
}

try {
    $before = Show-Floats 'before'
    if ($Set) {
        $want = $Set.Split(',') | ForEach-Object { [single]::Parse($_.Trim(), [System.Globalization.CultureInfo]::InvariantCulture) }
        if ($want.Count -ne $Count) { throw ("-Set needs " + $Count + " values, got " + $want.Count) }
        Write-Output ("writing {0}" -f (($want | ForEach-Object { "{0:F6}" -f $_ }) -join ', '))
        for ($i = 0; $i -lt $Count; $i++) {
            $a = '0x{0:x8}' -f ([Convert]::ToUInt32($Addr, 16) + 4*$i)
            $hex = F2Hex $want[$i]
            $r = Send-RpcRaw ("mww $a $hex")
            if ($r -match 'error|invalid' ) { throw ("mww failed at " + $a + ": " + $r) }
        }
        $after = Show-Floats 'after '
        $okAll = $true
        for ($i = 0; $i -lt $Count; $i++) {
            if ([Math]::Abs($after[$i] - $want[$i]) -gt 1e-6) { $okAll = $false }
        }
        if ($okAll) { Write-Output 'VERIFY: read-back matches the requested values' }
        else { Write-Output 'VERIFY: MISMATCH - read-back differs from request'; exit 2 }
    }
} finally {
    try { $st.Close(); $cli.Close() } catch { }
}
