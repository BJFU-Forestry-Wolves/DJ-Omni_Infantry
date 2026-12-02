param(
    [string] $PortName = 'COM33',
    [int] $Baud = 115200,
    [int] $Channels = 12,
    [double] $Ref0 = -0.3286,      # baseline pitch_ref (rad) - the value the gimbal currently sits at
    [double] $Ref1 = -0.3086,      # step target: Ref0 + 0.02 rad = +1.15 deg
    [double] $T0 = 2.5,            # s : step up at T0
    [double] $T1 = 5.5,            # s : step back at T1
    [double] $Seconds = 9.0,       # total capture
    [string] $OutFile = ''
)
# OPTIONAL / NOT NEEDED ON THIS CAR.
#   The owner prefers a MANUAL pitch up/down sweep (30 s, +-4 deg, ~1 s per stroke,
#   car static). analyze-pitch.ps1 section [7] computes the same sign/gain/lag from that
#   ordinary capture by regression - no step is required. This script is kept only as a
#   fallback for a reproducible +/-1.15 deg step (it needs the PR= command).
#
# One-key STEP TEST for the pitch inertial loop (Pitch tuning note section 3, test 1).
#   Captures the VOFA stream AND sends PR= commands on a fixed schedule, using ONE
#   serial port (COM33 can only be opened once).
#
#   timeline: 0 .. T0  : hold Ref0 (baseline)
#             T0 .. T1 : hold Ref1 (step of +0.02 rad = 1.15 deg)
#             T1 .. end: hold Ref0 (back)
#   It also forces PU=0 PD=0 first, so the step measures the RAW plant
#   d(INS.Roll)/d(pos_set) without the inertial loop fighting it.
#
# Then run:  analyze-pitch.ps1 -InFile vofa_pitch_step.csv
#   -> section [6] prints the SIGN (=> PU sign) and the GAIN.
# ASCII only (repo convention).
$ErrorActionPreference = 'Stop'
$PitchDmax = -0.68; $PitchUmax = 0.04
if ($Ref0 -lt $PitchDmax -or $Ref0 -gt $PitchUmax) { throw 'Ref0 outside the safety range' }
if ($Ref1 -lt $PitchDmax -or $Ref1 -gt $PitchUmax) { throw 'Ref1 outside the safety range' }
if (-not $OutFile) { $OutFile = Join-Path $env:TEMP 'vofa_pitch_step.csv' }

$FRAME = $Channels * 4 + 4
$TOFF  = $FRAME - 4
$TAIL0 = 0x00; $TAIL1 = 0x00; $TAIL2 = 0x80; $TAIL3 = 0x7F
$names = @('ch0_para.pos_rad','ch1_pos_set_rad','ch2_para.vel_rps','ch3_para.tor_Nm',
           'ch4_ins.Pitch_deg','ch5_ins.Roll_deg','ch6_gyroX_rps','ch7_gyroY_rps',
           'ch8_gyroZ_rps','ch9_chassisWz_dps','ch10_pitch_ref_rad','ch11_safetyFlags')
if ($Channels -ne 12) { $names = @(0..($Channels-1) | ForEach-Object { "ch$_" }) }

$inv = [System.Globalization.CultureInfo]::InvariantCulture
$f0  = $Ref0.ToString('F4', $inv)
$f1  = $Ref1.ToString('F4', $inv)

# scheduled commands: (time, text)
$ev = @(
    @(0.30, 'PU=0'),
    @(0.45, 'PD=0'),
    @(1.00, ('PR=' + $f0)),
    @($T0,  ('PR=' + $f1)),
    @($T1,  ('PR=' + $f0))
)
$evIdx = 0

$sp = New-Object System.IO.Ports.SerialPort $PortName, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 500
$sp.ReadBufferSize = 65536
$buf = New-Object System.IO.MemoryStream
$tmp = New-Object byte[] 4096
Write-Output ('opening {0} ...' -f $PortName)
$sp.Open()
Start-Sleep -Milliseconds 200
$sp.DiscardInBuffer()
Write-Output ('step: Ref0={0} rad -> Ref1={1} rad (delta {2:F4} rad = {3:F2} deg)' -f $f0, $f1, ($Ref1-$Ref0), (($Ref1-$Ref0)*57.2958))
Write-Output 'KEEP THE CAR STILL. Do not touch the stick or the mouse.'

$sw = [Diagnostics.Stopwatch]::StartNew()
try {
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        $now = $sw.Elapsed.TotalSeconds
        while ($evIdx -lt $ev.Count -and $now -ge $ev[$evIdx][0]) {
            $line = [string]$ev[$evIdx][1]
            $bytes = [System.Text.Encoding]::ASCII.GetBytes($line + "`n")
            $sp.Write($bytes, 0, $bytes.Length)
            Write-Output ('  [{0,5:F2}s] sent {1}' -f $now, $line)
            $evIdx++
        }
        try {
            $n = $sp.Read($tmp, 0, $tmp.Length)
            if ($n -gt 0) { $buf.Write($tmp, 0, $n) }
        } catch { }
    }
} finally {
    $sw.Stop()
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}

$data = $buf.ToArray()
$len = $data.Length
Write-Output (' received {0} bytes in {1:N2}s -> {2:N0} B/s' -f $len, $sw.Elapsed.TotalSeconds, ($len / $sw.Elapsed.TotalSeconds))

$start = -1
for ($i = $TOFF; $i -lt $len - 4; $i++) {
    if ($data[$i] -eq $TAIL0 -and $data[$i+1] -eq $TAIL1 -and $data[$i+2] -eq $TAIL2 -and $data[$i+3] -eq $TAIL3) { $start = $i - $TOFF; break }
}
if ($start -lt 0) { throw 'no valid JustFloat frame found - check baud / channel count' }

$rows = New-Object System.Collections.Generic.List[string]
$rows.Add('idx,' + ($names -join ','))
$frames = 0; $skip = 0
$p = $start
while ($p + $FRAME -le $len) {
    if ($data[$p+$TOFF] -eq $TAIL0 -and $data[$p+$TOFF+1] -eq $TAIL1 -and $data[$p+$TOFF+2] -eq $TAIL2 -and $data[$p+$TOFF+3] -eq $TAIL3) {
        $s = [string]::Format($inv, '{0}', $frames)
        for ($c = 0; $c -lt $Channels; $c++) {
            $v = [BitConverter]::ToSingle($data, $p + $c*4)
            $s = $s + ',' + $v.ToString('F5', $inv)
        }
        $rows.Add($s)
        $frames++
        $p += $FRAME
    } else {
        $skip++
        $found = -1
        for ($i = $p + 1; $i -lt $len - $FRAME; $i++) {
            if ($data[$i] -eq $TAIL0 -and $data[$i+1] -eq $TAIL1 -and $data[$i+2] -eq $TAIL2 -and $data[$i+3] -eq $TAIL3) { $found = $i - $TOFF; break }
        }
        if ($found -lt 0) { break }
        $p = $found
    }
}
$rate = $frames / $sw.Elapsed.TotalSeconds
$meta = [string]::Format($inv, '#meta,rate_hz={0:F3},frames={1},seconds={2:F3}', $rate, $frames, $sw.Elapsed.TotalSeconds)
$rows.Insert(0, $meta)
[System.IO.File]::WriteAllLines($OutFile, $rows)
Write-Output (' frames={0}  resync={1}  rate={2:N1} Hz' -f $frames, $skip, $rate)
Write-Output (' file: {0}' -f $OutFile)
Write-Output ''
Write-Output 'next: powershell -ExecutionPolicy Bypass -File analyze-pitch.ps1 -InFile "' + $OutFile + '"'
