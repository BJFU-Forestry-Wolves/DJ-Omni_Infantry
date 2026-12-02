param(
    [string] $InFile = '',
    [double] $Fs = 0,
    [double] $WinSec = 0.5,
    [double] $MinRunSec = 3.0,
    [double] $RefEps = 5e-5,
    [double] $RefDilateSec = 0.8,
    [double] $FFGain = -0.0463,
    [double] $KpSpd = 8.0,
    [double] $KiSpd = 0.02,
    [double] $KpAng = 0.45,
    [double] $KiAng = 0.01,
    [switch] $IsModeStrict = $true
)
# Analyse a 9-channel Yaw capture (see app_Debug.c send_data[]).
# 2026-12-02 note: USART6 TX DMA is DMA_CIRCULAR (usart.c:293), so the wire is
# saturated and the SAME buffer is re-transmitted between refreshes. The row grid
# is still uniform in time (measured rate), only ~30% of rows repeat the previous
# value. So: keep every row, and use the MEASURED row rate as Fs.
#
# The operator moves the stick during the capture, so everything is evaluated on
# the STATIC segments only (rows where yaw_ref is not changing, plus a settle guard).
#
# Geometry:
#   CH0 yawTotalAngle(deg) CH1 yawRef(deg) CH2 gyroZ(rad/s) CH3 angPIDout(rad/s)
#   CH4 yawMotorOut       CH5 chassisWz(deg/s) CH6 limitedAngle(deg)
#   CH7 chassisWheelRpm   CH8 spdPIDsum
# ASCII only (repo convention). PowerShell 5.1 compatible.
$ErrorActionPreference = 'Stop'
if (-not $InFile) {
    $cand = Get-ChildItem -Path $env:TEMP -Filter 'vofa_*.csv' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $cand) { throw 'no vofa_*.csv in TEMP - pass -InFile' }
    $InFile = $cand.FullName
}
Write-Output ("file: {0}" -f $InFile)

$lines = [System.IO.File]::ReadAllLines($InFile)
# optional '#meta' line written by capture-vofa.ps1
$lineStart = 0
if ($lines[0].StartsWith('#')) {
    Write-Output ("meta: {0}" -f $lines[0])
    $m = [regex]::Match($lines[0], 'rate_hz=([0-9.]+)')
    if ($m.Success -and $Fs -le 0) { $Fs = [double]::Parse($m.Groups[1].Value, [System.Globalization.CultureInfo]::InvariantCulture) }
    $lineStart = 1
}
$hdr = $lines[$lineStart].Split(',')
$map = @{}
for ($i = 0; $i -lt $hdr.Length; $i++) {
    $m = [regex]::Match($hdr[$i], '^(ch\d+)_')
    if ($m.Success) { $map[$m.Groups[1].Value] = $i }
}
if (-not $map.ContainsKey('ch8')) { throw ('expected 9 channels, header = ' + ($hdr -join '|')) }
$n = $lines.Count - 1 - $lineStart
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$c = @{}
foreach ($k in $map.Keys) { $c[$k] = New-Object 'double[]' $n }
for ($i = $lineStart + 1; $i -lt $lines.Count; $i++) {
    $p = $lines[$i].Split(',')
    foreach ($k in $map.Keys) { $c[$k][$i-1-$lineStart] = [double]::Parse($p[$map[$k]], $inv) }
}
# ---- 2026-12-02 compatibility remap: OLD semantic keys <- NEW 12-channel layout ----
# physical: 0 yawTotal 1 yawRef 2 gyro 3 motorOut 4 chassisWz 5 limitedAngle 6 spdSum
#           7 FR 8 FL 9 BL 10 BR 11 FL_cmd
# old keys used by the analysis code below: 0 yawTotal 1 ref 2 gyro 3 angPIDout
#           4 motorOut 5 wz 6 limitedAngle 7 wheelFL 8 spdSum
$raw = $c
$c = @{}
$c['ch0'] = $raw['ch0']; $c['ch1'] = $raw['ch1']; $c['ch2'] = $raw['ch2']
$c['ch4'] = $raw['ch3']; $c['ch5'] = $raw['ch4']; $c['ch6'] = $raw['ch5']
$c['ch7'] = $raw['ch8']; $c['ch8'] = $raw['ch6']
# angPID.output is no longer transmitted: angOut = (motorOut - ff - ki*sum)/kp + gyro
$c['ch3'] = New-Object 'double[]' $n
for ($i = 0; $i -lt $n; $i++) {
    $ffr = $FFGain * $c['ch5'][$i]
    $c['ch3'][$i] = ($c['ch4'][$i] - $ffr - $KiSpd * $c['ch8'][$i]) / $KpSpd + $c['ch2'][$i]
}
if ($Fs -le 0) { $Fs = 288.0; Write-Output '  (no meta line and no -Fs: assuming 288 Hz)' }

function Stat($a) {
    if ($a.Count -lt 2) { return [pscustomobject]@{ N=$a.Count; Mean=0.0; Sd=0.0; Min=0.0; Max=0.0; Pp=0.0 } }
    $m = 0.0; foreach ($x in $a) { $m += $x }; $m /= $a.Count
    $v = 0.0; $mn = [double]::MaxValue; $mx = [double]::MinValue
    foreach ($x in $a) { $v += ($x-$m)*($x-$m); if ($x -lt $mn) { $mn = $x }; if ($x -gt $mx) { $mx = $x } }
    return [pscustomobject]@{ N=$a.Count; Mean=$m; Sd=[Math]::Sqrt($v/($a.Count-1)); Min=$mn; Max=$mx; Pp=($mx-$mn) }
}

# ---------- [0] meta + circular-DMA duplicate check ----------
$dup = 0
for ($i = 1; $i -lt $n; $i++) {
    $same = $true
    for ($k = 0; $k -lt 9; $k++) { if ($c["ch$k"][$i] -ne $c["ch$k"][$i-1]) { $same = $false; break } }
    if ($same) { $dup++ }
}
$dupFrac = $dup / [double]$n
Write-Output ''
Write-Output '==== [0] time base ===='
Write-Output ("rows={0}  Fs={1:F1} Hz -> duration={2:F1} s" -f $n, $Fs, ($n / $Fs))
Write-Output ("exact duplicate rows = {0} ({1:P1}) -> real data refresh ~ {2:F0} Hz" -f $dup, $dupFrac, ($Fs * (1.0 - $dupFrac)))
Write-Output '  (expected for DMA_CIRCULAR: wire rate = 11520/frame_bytes, refresh = Debug_Task 200 Hz)'

# ---------- [1] static segments (yaw_ref not moving) ----------
# 2026-12-02: Chassis_FOLLOW forces  Chassis_Wz == 4.5*(limited_angle-170.62) (clamped +-120),
# and no other mode has that relation. So the mode can be reconstructed per row from the data
# itself - no extra channel needed. Anything else (NULL / SEP / XTL) must be excluded.
$isFollow = New-Object 'bool[]' $n
$followRows = 0
for ($i = 0; $i -lt $n; $i++) {
    $pred = 4.5 * ($c['ch6'][$i] - 170.62)
    if ($pred -gt 120) { $pred = 120 }
    if ($pred -lt -120) { $pred = -120 }
    if ([Math]::Abs($c['ch5'][$i] - $pred) -lt 0.3) { $isFollow[$i] = $true; $followRows++ }
}
Write-Output ''
Write-Output '==== [1] mode reconstruction (Chassis_Wz == 4.5*(limited-170.62) => Chassis_FOLLOW) ===='
Write-Output ("  rows in Chassis_FOLLOW = {0} ({1:P1}) ; other modes = {2:P1}" -f $followRows, ($followRows/[double]$n), (1.0-$followRows/[double]$n))
if ($IsModeStrict -and $followRows -lt 0.05) {
    Write-Output '  !! almost no FOLLOW rows: wrong switch position for this test. Abort.'
    return
}

$dil = [int][Math]::Round($RefDilateSec * $Fs)
$move = New-Object 'bool[]' $n
for ($i = 1; $i -lt $n; $i++) {
    if ([Math]::Abs($c['ch1'][$i] - $c['ch1'][$i-1]) -gt $RefEps) {
        $a = $i - $dil; if ($a -lt 0) { $a = 0 }
        $b = $i + $dil; if ($b -ge $n) { $b = $n - 1 }
        for ($j = $a; $j -le $b; $j++) { $move[$j] = $true }
    }
}
# exclude non-FOLLOW rows as well
for ($i = 0; $i -lt $n; $i++) { if (-not $isFollow[$i] -and $IsModeStrict) { $move[$i] = $true } }
$runs = New-Object System.Collections.Generic.List[object]
$i = 0
while ($i -lt $n) {
    if (-not $move[$i]) {
        $j = $i
        while ($j -lt $n -and -not $move[$j]) { $j++ }
        $len = ($j - $i) / $Fs
        if ($len -ge $MinRunSec) { $runs.Add([pscustomobject]@{ Start=$i; End=$j-1; Sec=$len }) }
        $i = $j
    } else { $i++ }
}
$staticRows = 0
foreach ($r in $runs) { $staticRows += ($r.End - $r.Start + 1) }
Write-Output ''
Write-Output '==== [1] static segments (yaw_ref unchanged) ===='
Write-Output ("total={0:F1}s of {1:F1}s ({2:P0})  in {3} runs (>= {4}s each)" -f ($staticRows/$Fs), ($n/$Fs), ($staticRows/[double]$n), $runs.Count, $MinRunSec)
$k = 0
foreach ($r in $runs) {
    $k++
    $seg = New-Object 'double[]' ($r.End - $r.Start + 1)
    for ($q = 0; $q -lt $seg.Length; $q++) { $seg[$q] = $c['ch0'][$r.Start+$q] - $c['ch1'][$r.Start+$q] }
    $s = Stat $seg
    $refd = $c['ch1'][$r.End] - $c['ch1'][$r.Start]
    Write-Output ("  run{0,2}: t={1,6:F1}..{2,6:F1}s  len={3,5:F1}s  error mean={4,7:F4} sd={5,6:F4} pp={6,6:F4} deg   dRef={7:F4}" -f $k, ($r.Start/$Fs), ($r.End/$Fs), $r.Sec, $s.Mean, $s.Sd, $s.Pp, $refd)
}
if ($runs.Count -eq 0) { throw 'no static segment found - capture a longer window or wiggle less' }

# ---------- [2] per-run windowed sigma + burst detection ----------
Write-Output ''
Write-Output '==== [2] intermittency inside static segments ===='
$W = [int]($Fs * $WinSec)
if ($W -lt 8) { $W = 8 }
$allQuiet = New-Object System.Collections.Generic.List[double]
$allBurst = New-Object System.Collections.Generic.List[double]
$burstList = New-Object System.Collections.Generic.List[object]
$k = 0
foreach ($r in $runs) {
    $k++
    $sigs = New-Object System.Collections.Generic.List[double]
    for ($s = $r.Start; $s + $W -le $r.End + 1; $s += $W) {
        $seg = New-Object 'double[]' $W
        for ($q = 0; $q -lt $W; $q++) { $seg[$q] = $c['ch0'][$s+$q] - $c['ch1'][$s+$q] }
        $sigs.Add((Stat $seg).Sd)
    }
    if ($sigs.Count -lt 3) { continue }
    $sorted = $sigs | Sort-Object
    $med = $sorted[[int]($sorted.Count/2)]
    $thr = [Math]::Max(3.0 * $med, 0.04)
    for ($x = 0; $x -lt $sigs.Count; $x++) {
        if ($sigs[$x] -le $thr) { $allQuiet.Add($sigs[$x]) } else { $allBurst.Add($sigs[$x]) }
    }
    $x2 = 0
    while ($x2 -lt $sigs.Count) {
        if ($sigs[$x2] -gt $thr) {
            $y = $x2; $peak = 0.0
            while ($y -lt $sigs.Count -and $sigs[$y] -gt $thr) { if ($sigs[$y] -gt $peak) { $peak = $sigs[$y] }; $y++ }
            $burstList.Add([pscustomobject]@{ Run=$k; T=(($r.Start + $x2*$W)/$Fs); Len=(($y-$x2)*$WinSec); Peak=$peak })
            $x2 = $y
        } else { $x2++ }
    }
    Write-Output ("  run{0,2}: windows={1,3}  median sigma={2:F4}  max={3:F4}  threshold={4:F4}" -f $k, $sigs.Count, $med, $sorted[$sorted.Count-1], $thr)
}
function Med($list) { if ($list.Count -eq 0) { return 0.0 }; $s = $list | Sort-Object; return $s[[int]($s.Count/2)] }
Write-Output ''
Write-Output ("STATIC aggregate:  quiet-floor sigma (median) = {0:F4} deg   over {1} windows" -f (Med $allQuiet), $allQuiet.Count)
if ($allBurst.Count -gt 0) {
    Write-Output ("                   burst sigma max        = {0:F4} deg   over {1} windows ({2:P1} of static time)" -f (($allBurst | Measure-Object -Maximum).Maximum), $allBurst.Count, ($allBurst.Count/[double]($allBurst.Count+$allQuiet.Count)))
} else { Write-Output '                   NO burst above threshold in static time' }
Write-Output ("bursts: {0}" -f $burstList.Count)
foreach ($b in $burstList) { Write-Output ("  t={0,6:F1}s  len={1,4:F1}s  peak sigma={2:F4} deg" -f $b.T, $b.Len, $b.Peak) }

# ---------- [3] dominant frequency of the strongest burst ----------
function DftPeak($seg, $fs, $f0, $f1, $steps) {
    $N = $seg.Count
    $m = 0.0; foreach ($x in $seg) { $m += $x }; $m /= $N
    $best = 0.0; $bestf = 0.0
    for ($kk = 0; $kk -le $steps; $kk++) {
        $fr = $f0 + ($f1 - $f0) * $kk / $steps
        $w = 2.0 * [Math]::PI * $fr / $fs
        $re = 0.0; $im = 0.0
        for ($q = 0; $q -lt $N; $q++) { $re += ($seg[$q]-$m)*[Math]::Cos($w*$q); $im += ($seg[$q]-$m)*[Math]::Sin($w*$q) }
        $pw = $re*$re + $im*$im
        if ($pw -gt $best) { $best = $pw; $bestf = $fr }
    }
    return $bestf
}
Write-Output ''
Write-Output '==== [3] dominant frequency + per-channel phasor (who drives whom) ===='
function Phasor($arr, $s0, $N, $fs, $f) {
    $w = 2.0*[Math]::PI*$f/$fs
    $m = 0.0
    for ($q = 0; $q -lt $N; $q++) { $m += $arr[$s0+$q] }
    $m /= $N
    $re = 0.0; $im = 0.0
    for ($q = 0; $q -lt $N; $q++) { $d = $arr[$s0+$q]-$m; $re += $d*[Math]::Cos($w*$q); $im -= $d*[Math]::Sin($w*$q) }
    return [pscustomobject]@{ Amp=(2.0*[Math]::Sqrt($re*$re+$im*$im)/$N); Phase=([Math]::Atan2($im,$re)*57.29578) }
}
$longest = $runs | Sort-Object Sec -Descending | Select-Object -First 1
if ($null -ne $longest -and ($longest.End - $longest.Start) -gt 64) {
    $N3 = $longest.End - $longest.Start + 1
    $segE = New-Object 'double[]' $N3
    for ($q = 0; $q -lt $N3; $q++) { $segE[$q] = $c['ch0'][$longest.Start+$q] - $c['ch1'][$longest.Start+$q] }
    $fpk = DftPeak $segE $Fs 0.2 6.0 116
    Write-Output ("  longest static+FOLLOW run = {0:F1}s from t={1:F1}s" -f $longest.Sec, ($longest.Start/$Fs))
    Write-Output ("  dominant frequency = {0:F3} Hz   (error sd over this run = {1:F4} deg)" -f $fpk, (Stat $segE).Sd)
    $pe = Phasor $segE 0 $N3 $Fs $fpk
    Write-Output ''
    Write-Output ("  {0,-5} {1,-22} {2,12} {3,12} {4,10}" -f 'CH', 'quantity', 'amplitude', 'phase(deg)', 'vs error')
    $rows3 = @(
        @('ch0','yawTotalAngle (deg)'),
        @('ch2','gyroZ (deg/s)'),
        @('ch3','angPID out (rad/s)'),
        @('ch4','yawMotorOut'),
        @('ch5','chassisWz (deg/s)'),
        @('ch6','limitedAngle (deg)'),
        @('ch7','chassisWheel (rpm)'))
    foreach ($r in $rows3) {
        $ph = Phasor $c[$r[0]] $longest.Start $N3 $Fs $fpk
        $rel = $ph.Phase - $pe.Phase
        while ($rel -gt 180) { $rel -= 360 }
        while ($rel -lt -180) { $rel += 360 }
        Write-Output ("  {0,-5} {1,-22} {2,12:F4} {3,12:F1} {4,10:F1}" -f $r[0], $r[1], $ph.Amp, $ph.Phase, $rel)
    }
    # chassis angle estimate = yawTotal - limitedAngle  (encoder direction is calibrated to match)
    $chi = New-Object 'double[]' $n
    for ($q = 0; $q -lt $n; $q++) { $chi[$q] = $c['ch0'][$q] - $c['ch6'][$q] }
    $phc = Phasor $chi $longest.Start $N3 $Fs $fpk
    $relc = $phc.Phase - $pe.Phase
    while ($relc -gt 180) { $relc -= 360 }
    while ($relc -lt -180) { $relc += 360 }
    Write-Output ("  chassis-angle estimate (yawTotal-limitedAngle): amp={0:F3} deg  phase vs error={1:F1} deg" -f $phc.Amp, $relc)
} else { Write-Output '  (no static+FOLLOW run long enough)' }

# ---------- [4] controller terms on STATIC rows only ----------
$ffS = New-Object System.Collections.Generic.List[double]
$spS = New-Object System.Collections.Generic.List[double]
$siA = New-Object System.Collections.Generic.List[double]
$siB = New-Object System.Collections.Generic.List[double]
$aiS = New-Object System.Collections.Generic.List[double]
foreach ($r in $runs) {
    for ($q = $r.Start; $q -le $r.End; $q++) {
        $ff  = $FFGain * $c['ch5'][$q]
        $spP = $KpSpd * ($c['ch3'][$q] - $c['ch2'][$q])
        $ffS.Add($ff); $spS.Add($spP)
        $siA.Add($c['ch4'][$q] - $ff - $spP)
        $siB.Add($KiSpd * $c['ch8'][$q])
        $aiS.Add(($c['ch3'][$q] - $KpAng * ($c['ch1'][$q] - $c['ch0'][$q])) / $KiAng)
    }
}
Write-Output ''
Write-Output '==== [4] controller terms (static rows only) ===='
$a1 = Stat $ffS; $a2 = Stat $spS; $a3 = Stat $siA; $a4 = Stat $siB; $a5 = Stat $aiS
Write-Output ("ff       = {0,7:F4} * CH5        mean={1,8:F4} sd={2,7:F4}" -f $FFGain, $a1.Mean, $a1.Sd)
Write-Output ("speedP   = {0,7:F4} * (CH3-CH2)  mean={1,8:F4} sd={2,7:F4}" -f $KpSpd, $a2.Mean, $a2.Sd)
Write-Output ("speedI_a = CH4-ff-speedP        mean={0,8:F4} sd={1,7:F4}" -f $a3.Mean, $a3.Sd)
Write-Output ("speedI_b = {0,7:F4} * CH8        mean={1,8:F4} sd={2,7:F4}   <-- must match speedI_a" -f $KiSpd, $a4.Mean, $a4.Sd)
Write-Output ("  mismatch = {0:F4}   (should be ~0; large => a term is missing / wrong gain)" -f ($a3.Mean - $a4.Mean))
Write-Output ("angleI   = (CH3-KpAng*err)/{0,5:F2}  mean={1,9:F2}   (sum_max=150)" -f $KiAng, $a5.Mean)

# ---------- [5] decision inputs ----------
$la = New-Object System.Collections.Generic.List[double]
$wh = New-Object System.Collections.Generic.List[double]
$wzS = New-Object System.Collections.Generic.List[double]
$moS = New-Object System.Collections.Generic.List[double]
$ssS = New-Object System.Collections.Generic.List[double]
$gyS = New-Object System.Collections.Generic.List[double]
foreach ($r in $runs) {
    for ($q = $r.Start; $q -le $r.End; $q++) {
        $la.Add($c['ch6'][$q]); $wh.Add($c['ch7'][$q]); $wzS.Add($c['ch5'][$q])
        $moS.Add($c['ch4'][$q]); $ssS.Add($c['ch8'][$q]); $gyS.Add($c['ch2'][$q])
    }
}
$wz = Stat $wzS; $mo = Stat $moS; $ss = Stat $ssS; $whs = Stat $wh; $gy = Stat $gyS; $las = Stat $la
Write-Output ''
Write-Output '==== [5] DECISION INPUTS (static rows only) ===='
Write-Output ("CH5 chassisWz     mean={0,9:F3} min={1,9:F3} max={2,9:F3} deg/s  -> static ff = {3:F4} output" -f $wz.Mean, $wz.Min, $wz.Max, ($FFGain*$wz.Mean))
Write-Output ("CH6 limitedAngle  mean={0,9:F3} min={1,9:F3} max={2,9:F3} deg  (follow equilibrium = 170.62)" -f $las.Mean, $las.Min, $las.Max)
$moveFrac = (($wh | Where-Object { [Math]::Abs($_) -gt 0.05 }).Count) / [double]$wh.Count
Write-Output ("CH7 chassisWheel  mean={0,9:F3} sd={1:F3} rpm ; above 0.05 rpm in {2:P1} of frames" -f $whs.Mean, $whs.Sd, $moveFrac)
Write-Output ("CH8 spdPID.sum    mean={0,9:F1} min={1,9:F1} max={2,9:F1}      -> static integral output = {3:F4}" -f $ss.Mean, $ss.Min, $ss.Max, ($KiSpd*$ss.Mean))
Write-Output ("CH4 yawMotorOut   mean={0,9:F4} sd={1:F4} min={2:F4} max={3:F4}  (stiction threshold measured = ~2.7)" -f $mo.Mean, $mo.Sd, $mo.Min, $mo.Max)
Write-Output ("CH2 gyroZ         sd={0:F3} deg/s" -f ($gy.Sd*57.2958))
$maxStep = 0.0; $wrapAt = -1
for ($i = 1; $i -lt $n; $i++) {
    $d = [Math]::Abs($c['ch6'][$i] - $c['ch6'][$i-1])
    if ($d -gt $maxStep) { $maxStep = $d; $wrapAt = $i }
}
Write-Output ("CH6 max |delta| = {0:F2} deg at t={1:F1}s  (>180 => 0/360 wrap jump)" -f $maxStep, ($wrapAt/$Fs))

# ---------- [6] verdict ----------
$staticFF = [Math]::Abs($FFGain * $wz.Mean)
$staticInt = [Math]::Abs($KiSpd * $ss.Mean)
Write-Output ''
Write-Output '==== [6] VERDICT ===='
Write-Output ("|static ff|             = {0:F3} output   (candidate B: stuck follow loop)" -f $staticFF)
Write-Output ("|static speed integral| = {0:F3} output   (candidate A: integral pumping)" -f $staticInt)
Write-Output ("|mean yawMotorOut|      = {0:F3} output   (sum of all terms; stiction ~2.7)" -f [Math]::Abs($mo.Mean))
if ($staticFF -gt 0.5 -and $staticFF -gt $staticInt) {
    Write-Output '  => candidate B leads: the parked preload is a fake feedforward.'
    Write-Output '     Decide it with the FF=0 experiment (same static condition, 90 s).'
} elseif ($staticInt -gt 0.5 -and $staticInt -gt $staticFF) {
    Write-Output '  => candidate A leads: the speed-loop integral is pumping.'
    Write-Output '     Decide it with SI=0 (or SM=20), same static condition, 90 s.'
} else {
    Write-Output '  => neither static term is large: the bursts are not explained by a parked preload.'
    Write-Output '     Look at the CH4/CH2 waveform inside a burst and at CH7 (is the chassis creeping?).'
}
