param(
    [string] $PortName = 'COM33',
    [int] $Baud = 115200,
    [double] $Seconds = 90,
    [int] $Channels = 12,
    [string] $OutFile = ''
)
# Capture the VOFA JustFloat stream over the wireless serial.
# 2026-12-02 (round 3): 12 channels are now PITCH dedicated (52 B frames, ~221 fps on the wire).
#   CH0 para.pos(rad)      CH1 ctrl.pos_set(rad)  CH2 para.vel(rad/s)
#   CH3 para.tor(N*m)      CH4 ins->Pitch(deg)    CH5 ins->Roll(deg)  <- pitch axis
#   CH6/7/8 Gyro X/Y/Z(rad/s)  CH9 Chassis_Wz(deg/s)  CH10 pitch_ref(rad)
#   CH11 GimbalPitch_SafetyFlags (bit0 ref clamped, bit1 slew, bit2 imu active, bit3 act out)
# Analyze with analyze-pitch.ps1.
# ASCII only (repo convention).
$ErrorActionPreference = 'Stop'
if (-not $OutFile) { $OutFile = Join-Path $env:TEMP 'vofa_pitch.csv' }

$FRAME = $Channels * 4 + 4      # payload + 4B tail
$TOFF  = $FRAME - 4             # tail offset inside a frame
$names = @('ch0_para.pos_rad','ch1_pos_set_rad','ch2_para.vel_rps','ch3_para.tor_Nm',
           'ch4_ins.Pitch_deg','ch5_ins.Roll_deg','ch6_gyroX_rps','ch7_gyroY_rps',
           'ch8_gyroZ_rps','ch9_chassisWz_dps','ch10_pitch_ref_rad','ch11_safetyFlags')
if ($Channels -ne 12) { $names = @(0..($Channels-1) | ForEach-Object { "ch$_" }) }

$sp = New-Object System.IO.Ports.SerialPort $PortName, $Baud, 'None', 8, 'One'
$sp.ReadTimeout = 500
$sp.ReadBufferSize = 65536
$sp.Open()
Start-Sleep -Milliseconds 200
$sp.DiscardInBuffer()

$TAIL0 = 0x00; $TAIL1 = 0x00; $TAIL2 = 0x80; $TAIL3 = 0x7F

$buf = New-Object System.IO.MemoryStream
$tmp = New-Object byte[] 4096
$sw = [Diagnostics.Stopwatch]::StartNew()
while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
    try {
        $n = $sp.Read($tmp, 0, $tmp.Length)
        if ($n -gt 0) { $buf.Write($tmp, 0, $n) }
    } catch { }
}
$sw.Stop()
$sp.Close(); $sp.Dispose()

$data = $buf.ToArray()
$len = $data.Length
Write-Output (" received {0} bytes in {1:N2}s  -> {2:N0} B/s (line capacity at 115200 = 11520 B/s)" -f $len, $sw.Elapsed.TotalSeconds, ($len / $sw.Elapsed.TotalSeconds))

# --- align: find first complete frame (tail at $TOFF) ---
$start = -1
for ($i = $TOFF; $i -lt $len - 4; $i++) {
    if ($data[$i] -eq $TAIL0 -and $data[$i+1] -eq $TAIL1 -and $data[$i+2] -eq $TAIL2 -and $data[$i+3] -eq $TAIL3) {
        $start = $i - $TOFF
        break
    }
}
if ($start -lt 0) { throw 'no valid JustFloat frame found - check baud / channel count' }
Write-Output (" aligned: first frame starts at byte {0}, frame={1}B, {2} ch" -f $start, $FRAME, $Channels)

$rows = New-Object System.Collections.Generic.List[string]
$hdr = 'idx,' + ($names -join ',')
$rows.Add($hdr)
$frames = 0; $skip = 0
$p = $start
while ($p + $FRAME -le $len) {
    if ($data[$p+$TOFF] -eq $TAIL0 -and $data[$p+$TOFF+1] -eq $TAIL1 -and $data[$p+$TOFF+2] -eq $TAIL2 -and $data[$p+$TOFF+3] -eq $TAIL3) {
        $inv = [System.Globalization.CultureInfo]::InvariantCulture
        $s = [string]::Format($inv, '{0}', $frames)
        for ($c = 0; $c -lt $Channels; $c++) {
            $v = [BitConverter]::ToSingle($data, $p + $c*4)
            $s = $s + ',' + $v.ToString('F5', $inv)
        }
        $rows.Add($s)
        $frames++
        $p += $FRAME
    } else {
        # resync
        $skip++
        $found = -1
        for ($i = $p + 1; $i -lt $len - $FRAME; $i++) {
            if ($data[$i] -eq $TAIL0 -and $data[$i+1] -eq $TAIL1 -and $data[$i+2] -eq $TAIL2 -and $data[$i+3] -eq $TAIL3) { $found = $i - $TOFF; break }
        }
        if ($found -lt 0) { break }
        $p = $found
    }
}
$inv2 = [System.Globalization.CultureInfo]::InvariantCulture
$rate = $frames / $sw.Elapsed.TotalSeconds
$meta = [string]::Format($inv2, '#meta,rate_hz={0:F3},frames={1},seconds={2:F3}', $rate, $frames, $sw.Elapsed.TotalSeconds)
$rows.Insert(0, $meta)
[System.IO.File]::WriteAllLines($OutFile, $rows)
Write-Output (" frames={0}  resync={1}  rate={2:N1} Hz  (nominal 200 Hz at osDelay(5))" -f $frames, $skip, $rate)
Write-Output (" file: {0}" -f $OutFile)