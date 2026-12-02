param(
    [string] $PortName = 'COM33',
    [int]    $Baud = 115200,
    [double] $Settle = 6,
    [double] $Measure = 12,
    [string] $Steps = 'SK=6,SK=8,SK=10',
    [int]    $Channels = 12,
    [string] $OutFile = ''
)
# Live parameter sweep over the wireless serial.
#  - opens COM33 once (write commands AND read the JustFloat stream)
#  - for every step: send "<ID>=<value>\n", wait Settle s, measure Measure s
#  - reports error / Gyro / motorOut / spdPID.sum statistics per step
#  - ALWAYS restores the first step at the end (baseline)
# 2026-12-02: firmware is 9 channels now. error is no longer transmitted,
#             it is recomputed as CH0 - CH1. Geometry:
#   CH0 yawTotalAngle CH1 yawRef CH2 gyroZ(rad/s) CH3 angPIDout(rad/s)
#   CH4 yawMotorOut   CH5 chassisWz(deg/s) CH6 limitedAngle CH7 wheelRpm CH8 spdPIDsum
# ASCII only (repo convention).
$ErrorActionPreference = 'Stop'
if (-not $OutFile) { $OutFile = Join-Path $env:TEMP 'sweep_result.csv' }
$FRAME = $Channels * 4 + 4
$TOFF  = $FRAME - 4

function Parse-Frames([byte[]]$data) {
    $len = $data.Length
    if ($len -lt ($FRAME * 2)) { return $null }
    $start = -1
    for ($i = $TOFF; $i -lt $len - 4; $i++) {
        if ($data[$i] -eq 0x00 -and $data[$i+1] -eq 0x00 -and $data[$i+2] -eq 0x80 -and $data[$i+3] -eq 0x7F) {
            $start = $i - $TOFF; break
        }
    }
    if ($start -lt 0) { return $null }
    $o = @{}
    for ($c = 0; $c -lt $Channels; $c++) { $o[$c] = New-Object System.Collections.Generic.List[double] }
    $p = $start
    while ($p + $FRAME -le $len) {
        if ($data[$p+$TOFF] -eq 0x00 -and $data[$p+$TOFF+1] -eq 0x00 -and $data[$p+$TOFF+2] -eq 0x80 -and $data[$p+$TOFF+3] -eq 0x7F) {
            for ($c = 0; $c -lt $Channels; $c++) { $o[$c].Add([BitConverter]::ToSingle($data, $p + $c * 4)) }
            $p += $FRAME
        } else { break }
    }
    if ($o[0].Count -lt 100) { return $null }
    return $o
}

function Stats($a) {
    $n = $a.Count
    if ($n -lt 2) { return [pscustomobject]@{ Mean = 0; Sd = 0; Pp = 0 } }
    $m = 0.0; $mn = [double]::MaxValue; $mx = [double]::MinValue
    foreach ($x in $a) { $m += $x; if ($x -lt $mn) { $mn = $x }; if ($x -gt $mx) { $mx = $x } }
    $m /= $n
    $v = 0.0; foreach ($x in $a) { $v += ($x - $m) * ($x - $m) }
    return [pscustomobject]@{ Mean = $m; Sd = [Math]::Sqrt($v / ($n - 1)); Pp = ($mx - $mn) }
}

$sp = New-Object System.IO.Ports.SerialPort $PortName, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 200
$sp.Open()
Start-Sleep -Milliseconds 200
$sp.DiscardInBuffer()
Write-Output ("port open: {0} @ {1}   channels={2} frame={3}B   settle={4}s measure={5}s" -f $PortName, $Baud, $Channels, $FRAME, $Settle, $Measure)

$list = $Steps.Split(',') | ForEach-Object { $_.Trim() } | Where-Object { $_ }
$rows = New-Object System.Collections.Generic.List[string]
$rows.Add('step,cmd,error_mean_deg,error_sd_deg,error_pp_deg,gyro_mean_dps,gyro_sd_dps,drift_deg_per_s,motorout_sd,spdsum_mean,chassiswz_mean,frames')

$first = $list[0]
$idx = 0
foreach ($cmd in $list) {
    $idx++
    Write-Output ("[{0}/{1}] {2}" -f $idx, $list.Count, $cmd)
    $b = [System.Text.Encoding]::ASCII.GetBytes($cmd + "`n")
    $sp.Write($b, 0, $b.Length)
    # drain during settle so the OS buffer never overflows
    $buf = New-Object byte[] 8192
    $swS = [Diagnostics.Stopwatch]::StartNew()
    while ($swS.Elapsed.TotalSeconds -lt $Settle) {
        try { $null = $sp.Read($buf, 0, $buf.Length) } catch { }
    }
    $swS.Stop()
    # collect during measure
    $ms = New-Object System.IO.MemoryStream
    $swM = [Diagnostics.Stopwatch]::StartNew()
    while ($swM.Elapsed.TotalSeconds -lt $Measure) {
        try {
            $n = $sp.Read($buf, 0, $buf.Length)
            if ($n -gt 0) { $ms.Write($buf, 0, $n) }
        } catch { }
    }
    $swM.Stop()
    $data = $ms.ToArray()
    $fr = Parse-Frames $data
    if ($null -eq $fr) {
        Write-Output "    no valid frames"
        $rows.Add(('{0},{1},,,,,,,,,,0' -f $idx, $cmd))
        continue
    }
    # error = CH0 - CH1  (recomputed; no longer a transmitted channel)
    $err = New-Object System.Collections.Generic.List[double]
    $cnt = $fr[0].Count
    for ($i = 0; $i -lt $cnt; $i++) { $err.Add($fr[0][$i] - $fr[1][$i]) }
    $e = Stats $err
    $g = Stats $fr[2]
    $o = Stats $fr[3]
    $s = Stats $fr[6]
    $w = Stats $fr[4]
    Write-Output ("    frames={0}  error mean={1,7:F3} sd={2,6:F3} pp={3,6:F3}   DRIFT={4,7:F3} deg/s   gyro_sd={5,6:F2}   spdsum={6,7:F1}   Wz={7,7:F2}" -f `
        $cnt, $e.Mean, $e.Sd, $e.Pp, ($g.Mean * 57.2958), ($g.Sd * 57.2958), $s.Mean, $w.Mean)
    $rows.Add(('{0},{1},{2:F4},{3:F4},{4:F4},{5:F4},{6:F3},{7:F4},{8:F4},{9:F2},{10:F3},{11}' -f `
        $idx, $cmd, $e.Mean, $e.Sd, $e.Pp, ($g.Mean * 57.2958), ($g.Sd * 57.2958), ($g.Mean * 57.2958), $o.Sd, $s.Mean, $w.Mean, $cnt))
}

# restore baseline
$rb = [System.Text.Encoding]::ASCII.GetBytes($first + "`n")
$sp.Write($rb, 0, $rb.Length)
Start-Sleep -Milliseconds 400
Write-Output ("restored: {0}" -f $first)
$sp.Close(); $sp.Dispose()
[System.IO.File]::WriteAllLines($OutFile, $rows)
Write-Output ("csv: {0}" -f $OutFile)
