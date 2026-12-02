param(
    [double] $Seconds = 10,
    [string] $OutFile = '',
    [string] $StatusAddr = '0x2000848c',
    [string] $TickAddr   = '0x20000034'
)
$ErrorActionPreference = 'Stop'
if (-not $OutFile) { $OutFile = Join-Path $env:TEMP 'status_probe.csv' }

$cli = New-Object System.Net.Sockets.TcpClient
$cli.NoDelay = $true
$cli.Connect('127.0.0.1', 6666)
$st = $cli.GetStream()
$st.ReadTimeout = 3000
$SEP = [byte]0x1A

function Drain-Rpc {
    $buf = New-Object byte[] 65536
    while ($st.DataAvailable) {
        try { $null = $st.Read($buf, 0, $buf.Length) } catch { break }
    }
}

function Send-Rpc([string] $cmd) {
    Drain-Rpc
    $b = [Text.Encoding]::ASCII.GetBytes($cmd)
    $st.Write([byte[]]@($SEP), 0, 1)
    $st.Write($b, 0, $b.Length)
    $st.Write([byte[]]@($SEP), 0, 1)
    $st.Flush()
    $ms = New-Object System.IO.MemoryStream
    $one = New-Object byte[] 1
    $seen = 0
    $deadline = [DateTime]::UtcNow.AddMilliseconds(1500)
    while ([DateTime]::UtcNow -lt $deadline) {
        if (-not $st.DataAvailable) { Start-Sleep -Milliseconds 1; continue }
        $n = $st.Read($one, 0, 1)
        if ($n -le 0) { break }
        if ($one[0] -eq 0x1A) {
            $seen++
            if ($seen -eq 2) { break }
            continue
        }
        if ($seen -eq 1) { $ms.WriteByte($one[0]) }
    }
    return [Text.Encoding]::ASCII.GetString($ms.ToArray())
}

function Get-Words([string] $addr, [int] $count) {
    $resp = Send-Rpc ("mdw $addr $count")
    # openocd wraps mdw output at 8 words per line, each line prefixed '0xADDR:'.
    # Take every 8-hex-digit token that is NOT the 0xADDR prefix.
    $m = [regex]::Matches($resp, '(?<!0x)\b[0-9a-fA-F]{8}\b')
    if ($m.Count -lt $count) { return $null }
    $hex = @($m | ForEach-Object { $_.Value })
    if ($hex.Count -ne $count) { $hex = $hex[0..($count - 1)] }
    $w = New-Object 'uint32[]' $count
    for ($i = 0; $i -lt $count; $i++) { $w[$i] = [Convert]::ToUInt32($hex[$i], 16) }
    return ,$w
}

function W2F([uint32] $u) { return [BitConverter]::ToSingle([BitConverter]::GetBytes($u), 0) }

# --- address self-test ---
$w = Get-Words $StatusAddr 10
if ($null -eq $w) { throw 'cannot read status block' }
$mode = $w[0]
if ($mode -gt 5) { throw ("bad mode {0} - wrong address?" -f $mode) }
$t1 = (Get-Words $TickAddr 1)[0]
Start-Sleep -Milliseconds 600
$t2 = (Get-Words $TickAddr 1)[0]
$delta = $t2 - $t1
Write-Output (" selftest: mode={0}  uwTick +{1} over ~600ms" -f $mode, $delta)
if ($delta -lt 200 -or $delta -gt 1500) { throw ("uwTick delta implausible: {0}" -f $delta) }

# --- sampling: 2 small reads per sample (10-word status block + 1-word uwTick) ---
$rows = New-Object System.Collections.Generic.List[string]
$rows.Add('uwTick,mode,Vx,Vy,Wz,YawAngDeg,YawRad,trFR,trFL,trBL,trBR')
$t0 = [DateTime]::UtcNow
$n = 0; $bad = 0; $lastTick = -1
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
    $w = Get-Words $StatusAddr 10
    $tk = Get-Words $TickAddr 1
    if ($null -eq $w -or $null -eq $tk) { $bad++; if ($bad -gt 20) { throw 'too many bad reads' }; continue }
    $tick = $tk[0]
    if ($tick -eq $lastTick) { $bad++; continue }
    $lastTick = $tick
    $rows.Add(('{0},{1},{2},{3},{4},{5},{6},{7},{8},{9},{10}' -f `
        $tick, $w[0], (W2F $w[1]), (W2F $w[2]), (W2F $w[3]), (W2F $w[4]), (W2F $w[5]), `
        (W2F $w[6]), (W2F $w[7]), (W2F $w[8]), (W2F $w[9])))
    $n++
}
$sw.Stop()
[System.IO.File]::WriteAllLines($OutFile, $rows)
Write-Output (" done: {0} samples in {1:N1}s = {2:N1} Hz, bad={3}" -f $n, $sw.Elapsed.TotalSeconds, ($n / $sw.Elapsed.TotalSeconds), $bad)
Write-Output (" file: {0}" -f $OutFile)
try { $st.Close(); $cli.Close() } catch { }
