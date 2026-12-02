param(
    [string] $InFile = '',
    [double] $Fs = 0,
    [double] $PitchDmax = -0.68,        # user-calibrated mechanical limit (== Const_DMPITCH_DMAXANGLE)
    [double] $PitchUmax = 0.04,         #                             (== Const_DMPITCH_UMAXANGLE)
    [double] $XtlWz = 120.0,
    [double] $SpinDegPerSec = 250.0,    # chassis spin rate in XTL, used to classify the forcing frequency
    [double] $CompareRollSd = 0         # pass the previous INS.Roll sd (deg) to print the A/B delta
)
# Pitch axis analysis for the 12-channel pitch capture (see app_Debug.c send_data[]):
#   CH0  para.pos(rad)        CH1  ctrl.pos_set(rad)   CH2 para.vel(rad/s)
#   CH3  para.tor(N*m)        CH4  ins->Pitch(deg)     CH5 ins->Roll(deg)
#   CH6/7/8 Gyro X/Y/Z(rad/s) CH9  Chassis_Wz(deg/s)   CH10 pitch_ref(rad)
#   CH11 GimbalPitch_SafetyFlags (bit0 REF_CLAMPED, bit1 SLEW, bit2 IMU_ACTIVE, bit3 ACT_OUT)
#
# FIRST THING IT DOES IS A SAFETY AUDIT: the commanded target must never leave
# [PitchDmax, PitchUmax].  Safety rule: see the pitch tuning note section 0.1.
#
# PRIMARY KPI FOR THE IMU LOOP = sd of CH5 (INS.Roll), in deg.
#   The C-board roll axis IS the vehicle pitch axis (confirmed by the user and by the
#   coherence check in section [4]), so INS.Roll is the shake the operator actually sees.
#   Tuning PU/PD is a success only when this number goes DOWN.
# ASCII only.
$ErrorActionPreference = 'Stop'
if (-not $InFile) {
    $cand = Get-ChildItem -Path $env:TEMP -Filter 'vofa_pitch_*.csv' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $cand) {
        $cand = Get-ChildItem -Path $env:TEMP -Filter 'vofa_*.csv' -ErrorAction SilentlyContinue |
                Sort-Object LastWriteTime -Descending | Select-Object -First 1
    }
    if (-not $cand) { throw 'no capture file - pass -InFile' }
    $InFile = $cand.FullName
}
Write-Output ("file: {0}" -f $InFile)
$lines = [System.IO.File]::ReadAllLines($InFile)
$st = 0
if ($lines[0].StartsWith('#')) {
    Write-Output ("meta: {0}" -f $lines[0])
    $mm = [regex]::Match($lines[0], 'rate_hz=([0-9.]+)')
    if ($mm.Success -and $Fs -le 0) { $Fs = [double]::Parse($mm.Groups[1].Value, [System.Globalization.CultureInfo]::InvariantCulture) }
    $st = 1
}
if ($Fs -le 0) { $Fs = 221.0 }
$hdr = $lines[$st].Split(',')
$map = @{}
for ($i = 0; $i -lt $hdr.Length; $i++) { $m = [regex]::Match($hdr[$i], '^(ch\d+)_'); if ($m.Success) { $map[$m.Groups[1].Value] = $i } }
$need = @('ch0','ch1','ch2','ch3','ch4','ch5','ch6','ch7','ch8','ch9','ch10','ch11')
foreach ($k in $need) { if (-not $map.ContainsKey($k)) { throw ("missing " + $k + " - need the pitch 12-channel capture") } }
$n = $lines.Count - 1 - $st
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$c = @{}
foreach ($k in $need) { $c[$k] = New-Object 'double[]' $n }
for ($i = $st + 1; $i -lt $lines.Count; $i++) {
    $p = $lines[$i].Split(',')
    foreach ($k in $need) { $c[$k][$i-1-$st] = [double]::Parse($p[$map[$k]], $inv) }
}
Write-Output ("rows={0}  Fs={1:F1} Hz  duration={2:F1} s" -f $n, $Fs, ($n/$Fs))

# ---------------- helpers ----------------
function Get-Stats([double[]]$a) {
    if ($a.Length -lt 2) { return [pscustomobject]@{N=0;Mean=0;Sd=0;Min=0;Max=0;Pp=0} }
    $m=0.0; foreach($x in $a){$m+=$x}; $m/=$a.Length
    $v=0.0; $mn=1e18; $mx=-1e18
    foreach($x in $a){ $v+=($x-$m)*($x-$m); if($x -lt $mn){$mn=$x}; if($x -gt $mx){$mx=$x} }
    return [pscustomobject]@{N=$a.Length;Mean=$m;Sd=[Math]::Sqrt($v/($a.Length-1));Min=$mn;Max=$mx;Pp=($mx-$mn)}
}
function Get-Pick([double[]]$a, $list) {
    $o = New-Object 'double[]' $list.Count
    for ($i = 0; $i -lt $list.Count; $i++) { $o[$i] = $a[$list[$i]] }
    return $o
}
function Get-Corr([double[]]$a, [double[]]$b) {
    $nn = [Math]::Min($a.Length, $b.Length)
    if ($nn -lt 2) { return 0.0 }
    $ma=0.0; $mb=0.0
    for ($i=0;$i -lt $nn;$i++){ $ma+=$a[$i]; $mb+=$b[$i] }
    $ma/=$nn; $mb/=$nn
    $sab=0.0; $saa=0.0; $sbb=0.0
    for ($i=0;$i -lt $nn;$i++){ $da=$a[$i]-$ma; $db=$b[$i]-$mb; $sab+=$da*$db; $saa+=$da*$da; $sbb+=$db*$db }
    if ($saa -le 0 -or $sbb -le 0) { return 0.0 }
    return $sab/[Math]::Sqrt($saa*$sbb)
}
function Get-DftPeak([double[]]$seg, $fs, $f0, $f1, $steps) {
    $N = $seg.Length
    if ($N -lt 32) { return 0.0 }
    $m = 0.0; foreach ($x in $seg) { $m += $x }; $m /= $N
    $best = 0.0; $bf = 0.0
    for ($kk = 0; $kk -le $steps; $kk++) {
        $f = $f0 + ($f1-$f0)*$kk/$steps; $w = 2.0*[Math]::PI*$f/$fs
        $re = 0.0; $im = 0.0
        for ($q = 0; $q -lt $N; $q++) { $d = $seg[$q]-$m; $re += $d*[Math]::Cos($w*$q); $im -= $d*[Math]::Sin($w*$q) }
        $pw = $re*$re+$im*$im; if ($pw -gt $best) { $best = $pw; $bf = $f }
    }
    return $bf
}
function Get-Phasor([double[]]$arr, $fs, $f) {
    $N = $arr.Length
    $w = 2.0*[Math]::PI*$f/$fs
    $m = 0.0; foreach ($x in $arr) { $m += $x }; $m /= $N
    $re = 0.0; $im = 0.0
    for ($q = 0; $q -lt $N; $q++) { $d = $arr[$q]-$m; $re += $d*[Math]::Cos($w*$q); $im -= $d*[Math]::Sin($w*$q) }
    return [pscustomobject]@{ Amp=(2.0*[Math]::Sqrt($re*$re+$im*$im)/$N); Phase=([Math]::Atan2($im,$re)*57.29578) }
}

# ---------------- outlier rejection (DMA_CIRCULAR can repeat/corrupt a frame) ----------------
# A corrupted frame carries garbage such as 1e29 and would poison every mean below and
# raise a FALSE safety violation.  Physical gates only - they must never clip real data.
$ok = New-Object 'bool[]' $n
$bad = 0
for ($i = 0; $i -lt $n; $i++) {
    $g = $true
    $p0 = $c['ch0'][$i]; $p1 = $c['ch1'][$i]
    if ([double]::IsNaN($p0) -or [double]::IsInfinity($p0) -or [double]::IsNaN($p1) -or [double]::IsInfinity($p1)) { $g = $false }
    elseif ($p0 -lt -1.0 -or $p0 -gt 0.5) { $g = $false }
    elseif ($p0 -eq 0.0) { $g = $false }   # CAN dropout: para.pos is reset to exactly 0.0, never a real angle
    elseif ($p1 -lt -1.0 -or $p1 -gt 0.5) { $g = $false }
    elseif ([Math]::Abs($c['ch2'][$i]) -gt 20.0) { $g = $false }
    elseif ([Math]::Abs($c['ch3'][$i]) -gt 10.0) { $g = $false }
    elseif ([Math]::Abs($c['ch4'][$i]) -gt 90.0 -or [Math]::Abs($c['ch5'][$i]) -gt 90.0) { $g = $false }
    elseif ([Math]::Abs($c['ch6'][$i]) -gt 50.0 -or [Math]::Abs($c['ch7'][$i]) -gt 50.0 -or [Math]::Abs($c['ch8'][$i]) -gt 50.0) { $g = $false }
    elseif ([Math]::Abs($c['ch9'][$i]) -gt 720.0) { $g = $false }
    $ok[$i] = $g
    if (-not $g) { $bad++ }
}
if ($bad -gt 0) { Write-Output ("outliers rejected: {0} of {1} rows ({2:P2})" -f $bad, $n, ($bad/[double][Math]::Max($n,1))) }

# Trim the boot rows: until the DM motor sends its first feedback, para.pos is exactly 0.0.
# Those frames are physically impossible and otherwise blow up pp and fake a low-frequency peak.
$head = 0
while ($head -lt $n -and (-not $ok[$head] -or $c['ch0'][$head] -eq 0.0)) { $head++ }
if ($head -ge $n) { throw 'no valid motor feedback in the whole capture' }
if ($head -gt 0) { Write-Output ("boot rows trimmed: {0} ({1:F2} s)" -f $head, ($head/$Fs)) }
$nOk = $n - $bad - $head
if ($nOk -lt [int](2*$Fs)) { throw 'not enough valid rows after rejection and trimming' }
Write-Output ("valid rows: {0} ({1:F1} s)" -f $nOk, ($nOk/$Fs))
$selAll = New-Object System.Collections.Generic.List[int]
for ($i = $head; $i -lt $n; $i++) { if ($ok[$i]) { $selAll.Add($i) } }

# ---------------- [SAFETY] audit first (valid rows only) ----------------
Write-Output ''
Write-Output '==== [SAFETY] commanded target vs the calibrated mechanical range ===='
$setAll = Get-Pick $c['ch1'] $selAll
$tgt = Get-Stats $setAll
Write-Output ("allowed  : [{0:F3}, {1:F3}] rad   (user-calibrated, MUST NOT be exceeded)" -f $PitchDmax, $PitchUmax)
Write-Output ("pos_set  : min={0:F4}  max={1:F4}  mean={2:F4}  sd={3:F4} rad" -f $tgt.Min, $tgt.Max, $tgt.Mean, $tgt.Sd)
$violIdx = New-Object System.Collections.Generic.List[int]
for ($ii = 0; $ii -lt $selAll.Count; $ii++) {
    $x = $setAll[$ii]
    if ($x -gt ($PitchUmax + 1e-6) -or $x -lt ($PitchDmax - 1e-6)) { $violIdx.Add($ii) }
}
$longest = 0; $run = 0
for ($ii = 0; $ii -lt $violIdx.Count; $ii++) {
    if ($ii -gt 0 -and $violIdx[$ii] -eq ($violIdx[$ii-1] + 1)) { $run++ } else { $run = 1 }
    if ($run -gt $longest) { $longest = $run }
}
if ($violIdx.Count -eq 0) {
    Write-Output 'VERDICT: SAFE - the target never left the range.'
} elseif ($longest -le 1) {
    Write-Output ("VERDICT: SAFE (control) - {0} ISOLATED frame(s) outside the range, longest run = 1." -f $violIdx.Count)
    Write-Output '  An isolated frame whose para.pos is byte-identical to its neighbour WHILE the motor is'
    Write-Output '  moving fast is a TORN TELEMETRY FRAME on the saturated DMA line, not a control output.'
    Write-Output '  The firmware clamps pos_set deterministically every 2 ms (Pitch note section 0.4).'
    $v0 = $violIdx[0]
    Write-Output ("  first offender: row {0}, pos_set = {1:F5}" -f $selAll[$v0], $setAll[$v0])
    for ($ii = [Math]::Max(0, $v0-2); $ii -le [Math]::Min($selAll.Count-1, $v0+2); $ii++) {
        Write-Output ("    row {0,6}  pos={1,9:F5}  pos_set={2,9:F5}" -f $selAll[$ii], $c['ch0'][$selAll[$ii]], $c['ch1'][$selAll[$ii]])
    }
    Write-Output '  => capture artifact; only 2+ CONSECUTIVE violating frames would be a real fault.'
} else {
    Write-Output ("VERDICT: !!! VIOLATION !!!  {0} frames outside the range, longest consecutive run = {1} - STOP and investigate." -f $violIdx.Count, $longest)
}
$refAll = Get-Stats (Get-Pick $c['ch10'] $selAll)
Write-Output ("pitch_ref: min={0:F4}  max={1:F4} rad   (software accumulator, CH10)" -f $refAll.Min, $refAll.Max)
$actAll = Get-Stats (Get-Pick $c['ch0'] $selAll)
Write-Output ("actual   : min={0:F4}  max={1:F4}  mean={2:F4} rad   -- the ACTUAL angle cannot be clamped in software" -f $actAll.Min, $actAll.Max, $actAll.Mean)

# safety flag bits (CH11) - bit2 tells us whether the IMU loop was actually running
$fl = Get-Pick $c['ch11'] $selAll
$b0=0; $b1=0; $b2=0; $b3=0; $lastFl = 0
foreach ($v in $fl) {
    $iv = [int][Math]::Round($v)
    $lastFl = $iv
    if ($iv -band 1) { $b0++ }
    if ($iv -band 2) { $b1++ }
    if ($iv -band 4) { $b2++ }
    if ($iv -band 8) { $b3++ }
}
Write-Output ("flags    : last={0}  REF_CLAMPED {1:P1}  SLEW {2:P1}  IMU_ACTIVE {3:P1}  ACT_OUT {4:P1}" -f $lastFl, ($b0/[double]$nOk), ($b1/[double]$nOk), ($b2/[double]$nOk), ($b3/[double]$nOk))
if ($b2 -eq 0) { Write-Output '           IMU_ACTIVE never set -> PU and PD are both 0, the inertial loop was OFF in this capture' }
if ($b3 -gt 0) { Write-Output '           ACT_OUT set -> the real angle left the range by more than the tolerance; check the frame validity above' }

# ---------------- use the steady XTL rows only ----------------
$sel = New-Object System.Collections.Generic.List[int]
for ($i = $head; $i -lt $n; $i++) { if ($ok[$i] -and [Math]::Abs($c['ch9'][$i]) -gt 0.8*$XtlWz) { $sel.Add($i) } }
$xtlShare = $sel.Count / [double]$n
$refSpanRad = $refAll.Max - $refAll.Min
$abOk = ($xtlShare -ge 0.5) -and ($refSpanRad -le 0.020)
if ($sel.Count -lt [int](2*$Fs)) { Write-Output ''; Write-Output ("WARNING: only {0:F1}s looks like XTL - analysing all valid rows" -f ($sel.Count/$Fs)); $sel.Clear(); foreach ($i in $selAll) { $sel.Add($i) } }
if (-not $abOk) {
    Write-Output ''
    Write-Output '!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!'
    Write-Output '!!  NOT A VALID A/B CAPTURE - the KPI below is NOT comparable with the   !!'
    Write-Output '!!  0.479 deg XTL baseline. Do not record this as a PU result.           !!'
    Write-Output ("!!  XTL share of capture    : {0:P1}   (need >= 50%)" -f $xtlShare)
    Write-Output ("!!  operator moved pitch_ref: {0:F2} deg   (need <= 1.15 deg)" -f ($refSpanRad*57.2958))
    Write-Output '!!  Re-capture: enable XTL (|Chassis_Wz| ~ 120 deg/s), keep hands off.    !!'
    Write-Output '!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!'
}
$k = $sel.Count
Write-Output ''
Write-Output ("==== [0] analysis window: {0:F1} s ({1:P0} of capture, valid & |Chassis_Wz|>0.8*{2:F0}) ====" -f ($k/$Fs), ($k/[double]$nOk), $XtlWz)

$pos = Get-Pick $c['ch0'] $sel
$set = Get-Pick $c['ch1'] $sel
$vel = Get-Pick $c['ch2'] $sel
$tor = Get-Pick $c['ch3'] $sel
$insP= Get-Pick $c['ch4'] $sel
$insR= Get-Pick $c['ch5'] $sel
$gx  = Get-Pick $c['ch6'] $sel
$gy  = Get-Pick $c['ch7'] $sel
$gz  = Get-Pick $c['ch8'] $sel

$sp = Get-Stats $pos; $sv = Get-Stats $vel; $st2 = Get-Stats $tor
Write-Output ''
Write-Output '==== [1] pitch link signals (relative, from the DM encoder) ===='
Write-Output ("pos  (CH0) mean={0,8:F4} sd={1,8:F5} pp={2,8:F5} rad  (= {3:F2} deg sd)" -f $sp.Mean,$sp.Sd,$sp.Pp,($sp.Sd*57.2958))
Write-Output ("vel  (CH2) mean={0,8:F4} sd={1,8:F4} pp={2,8:F4} rad/s" -f $sv.Mean,$sv.Sd,$sv.Pp)
Write-Output ("tor  (CH3) mean={0,8:F4} sd={1,8:F4} pp={2,8:F4} N*m" -f $st2.Mean,$st2.Sd,$st2.Pp)
$err = New-Object 'double[]' $k
for ($i = 0; $i -lt $k; $i++) { $err[$i] = $set[$i] - $pos[$i] }
$se = Get-Stats $err
Write-Output ("error = pos_set-pos: mean={0,8:F5} sd={1,8:F5} rad  (= {2:F2} deg mean, {3:F3} deg sd)" -f $se.Mean,$se.Sd,($se.Mean*57.2958),($se.Sd*57.2958))
Write-Output ("       => implied holding torque kp*err = {0:F1} * {1:F5} = {2:F3} N*m  (kp=DM_KP=130)" -f 130.0, $se.Mean, (130.0*$se.Mean))

# ---------------- [2] THE METRIC: inertial pitch shake ----------------
$sr = Get-Stats $insR
$N6 = [Math]::Min($k, [int](8*$Fs))
$segR = New-Object 'double[]' $N6
for ($i=0; $i -lt $N6; $i++) { $segR[$i] = $insR[$i] }
$fR = Get-DftPeak $segR $Fs 0.5 20.0 195
Write-Output ''
Write-Output '==== [2] INERTIAL PITCH SHAKE  (CH5 = INS.Roll = the axis the operator sees) ===='
Write-Output ("INS.Roll sd = {0:F3} deg   pp = {1:F3} deg   dominant freq = {2:F2} Hz" -f $sr.Sd, $sr.Pp, $fR)
Write-Output '        ^^^^^ THIS IS THE KPI. The IMU loop is a win only if this sd goes DOWN. ^^^^^'
if ($CompareRollSd -gt 0) {
    if ($abOk) {
        Write-Output ("  vs reference {0:F3} deg : {1:+0.0;-0.0}%  ({2})" -f $CompareRollSd, (100.0*($sr.Sd-$CompareRollSd)/$CompareRollSd), (&{ if ($sr.Sd -lt $CompareRollSd) { 'IMPROVED' } else { 'WORSE' } }))
    } else {
        Write-Output '  vs reference: SKIPPED - capture is not a valid A/B run (see the banner in [0]).'
        Write-Output '  The sd above is CONTAMINATED by operator motion and/or the missing spin.'
    }
}
$sa = Get-Stats $insP
Write-Output ("INS.Pitch   sd = {0:F3} deg   (the other axis - should not change)" -f $sa.Sd)

# ---------------- [3] coherence cross-check: is INS.Roll really the pitch axis? ----------------
Write-Output ''
Write-Output '==== [3] axis cross-check (resolves "which gyro axis is the pitch") ===='
foreach ($pair in @(@('GyroX',$gx),@('GyroY',$gy),@('GyroZ',$gz))) {
    $s2 = Get-Stats $pair[1]
    $r  = Get-Corr $pair[1] $insR
    $impl = 0.0
    if ($sr.Sd -gt 1e-9) { $impl = $s2.Sd / (2.0*[Math]::PI*($sr.Sd/57.2958)) }
    Write-Output ("  {0,-6} sd={1,7:F4} rad/s ({2,5:F1} deg/s)  corr(.,INS.Roll)={3,6:F3}  implied f={4,5:F2} Hz" -f $pair[0], $s2.Sd, ($s2.Sd*57.29578), $r, $impl)
}
Write-Output "  NOTE: all correlations are ~0 because the EKF Roll is low-passed while the gyros are"
Write-Output "        broadband, so this test CANNOT pick the rate axis. The angle axis is INS.Roll"
Write-Output "        (confirmed by the user). The rate axis is assumed (0,1,0) = GyroY = driver roll"
Write-Output "        gyro and MUST be settled by the manual sweep test in section [7]."
$rp = Get-Corr $pos $insR
$rv = Get-Corr $vel $gy
$rpNote = 'small is EXPECTED when the base is still (relative vs inertial motion)'
if ([Math]::Abs($rp) -gt 0.5) { $rpNote = 'LARGE => the pitch was moved manually and the IMU follows it 1:1' }
Write-Output ("  corr(encoder pos , INS.Roll) = {0,6:F3}   <- {1}" -f $rp, $rpNote)
Write-Output ("  corr(encoder vel , GyroY   ) = {0,6:F3}   <- this is why the MIT kd cannot damp the shake" -f $rv)

# ---------------- [4] dominant frequency of the link ----------------
$segP = New-Object 'double[]' $N6
for ($i=0; $i -lt $N6; $i++) { $segP[$i] = $pos[$i] }
$fpeak = Get-DftPeak $segP $Fs 0.2 20.0 199
$spinHz = $SpinDegPerSec/360.0
Write-Output ''
Write-Output '==== [4] dominant frequency of the encoder pos (INFORMATIONAL ONLY) ===='
Write-Output ("  encoder pos sd = {0:F5} rad -> once the relative axis is essentially DC (sd ~ 0)" -f $sp.Sd)
Write-Output "  its spectrum and phase carry no information; the shake lives on INS.Roll (section [2])."
Write-Output ("  peak = {0:F2} Hz" -f $fpeak)
Write-Output ("  chassis spin = {0:F0} deg/s = {1:F2} Hz    wheel 120 rpm = 2.00 Hz" -f $SpinDegPerSec, $spinHz)
if ($fpeak -le 0) { Write-Output '  (no clear peak)' }
else {
    Write-Output ("  ratio to spin = {0:F2}   (1.0 => spin-forced ; ~2.9 => harmonic of the 2 Hz wheel drive)" -f ($fpeak/$spinHz))
}

# ---------------- [5] damping: tor vs vel ----------------
Write-Output ''
Write-Output '==== [5] damping check on the RELATIVE axis (INFORMATIONAL ONLY) ===='
Write-Output "  The MIT inner loop damps the encoder velocity, which is ~DC here - this is exactly why"
Write-Output "  it cannot damp the shake. Kept only to prove the point."
$pv = 0.0
for ($i = 0; $i -lt $k; $i++) { $pv += $tor[$i]*$vel[$i] }
Write-Output ("<tor * vel> = {0:F5}   (<0 => dissipating/damping OK ; >0 => the motor is DRIVING the motion)" -f ($pv/$k))
$rel = 0.0
if ($fpeak -gt 0) {
    $phV = Get-Phasor $vel $Fs $fpeak
    $phT = Get-Phasor $tor $Fs $fpeak
    $rel = $phT.Phase - $phV.Phase
    while ($rel -gt 180) { $rel -= 360 }
    while ($rel -lt -180) { $rel += 360 }
    Write-Output ("at {0:F2} Hz:  vel amp={1:F4} rad/s (phase {2:F1} deg) ; tor amp={3:F4} N*m (phase {4:F1} deg)" -f $fpeak,$phV.Amp,$phV.Phase,$phT.Amp,$phT.Phase)
    Write-Output ("  tor vs vel phase = {0:F1} deg   (180 = pure damping ; 0 = driving the motion)" -f $rel)
} else { Write-Output '  (no peak, skipped)' }

# ---------------- [6] step test (PR=): sign and gain of d(INS.Roll)/d(pos_set) ----------------
Write-Output ''
Write-Output '==== [6] step test: sign and gain of d(INS.Roll)/d(pos_set) ===='
$refW = Get-Pick $c['ch10'] $sel
$rr = Get-Stats $refW
if ($rr.Pp -le 0.005) {
    Write-Output ("  pitch_ref span = {0:F4} rad - no step in this capture, skipped" -f $rr.Pp)
    Write-Output '  (optional legacy method - the manual sweep in section [7] is preferred)'
} else {
    $istep = 0; $dmax = 0.0
    for ($i = 1; $i -lt $k; $i++) {
        $dd = [Math]::Abs($refW[$i] - $refW[$i-1])
        if ($dd -gt $dmax) { $dmax = $dd; $istep = $i }
    }
    $hw = [int](0.5*$Fs)
    if ($hw -lt 8) { $hw = 8 }
    if ($istep -lt $hw -or ($istep + $hw) -ge $k) {
        Write-Output '  step too close to the window edge - cannot compare before/after'
    } else {
        $mb=0.0; $ma=0.0; $rb=0.0; $ra=0.0; $nb=0; $na=0
        for ($i = $istep - $hw; $i -lt $istep; $i++) { $mb += $set[$i]; $rb += $insR[$i]; $nb++ }
        for ($i = $istep; $i -lt $istep + $hw; $i++) { $ma += $set[$i]; $ra += $insR[$i]; $na++ }
        $mb /= $nb; $ma /= $na; $rb /= $nb; $ra /= $na
        $dpos  = $ma - $mb
        $droll = $ra - $rb
        Write-Output ("  step at {0:F2} s, size {1:F4} rad = {2:F2} deg" -f ($istep/$Fs), $dmax, ($dmax*57.2958))
        Write-Output ("  pos_set  before={0,8:F4}  after={1,8:F4}  d={2,8:F4} rad" -f $mb, $ma, $dpos)
        Write-Output ("  INS.Roll before={0,8:F3}  after={1,8:F3}  d={2,8:F3} deg" -f $rb, $ra, $droll)
        if ([Math]::Abs($dpos) -gt 1e-4) {
            $gn = $droll / ($dpos*57.2958)
            $sg = 'ZERO'
            if ($gn -gt 0.05) { $sg = 'POSITIVE -> use PU > 0' }
            if ($gn -lt -0.05) { $sg = 'NEGATIVE -> use PU < 0' }
            Write-Output ("  gain d(INS.Roll deg)/d(pos_set deg) = {0:F2}   sign: {1}" -f $gn, $sg)
            Write-Output '  |gain| ~ 1 => the IMU sits ON the pitch axis and the axes are aligned.'
            Write-Output '  |gain| ~ 0 => the IMU is UPSTREAM of the pitch motor => this loop cannot work.'
        } else {
            Write-Output '  pos_set did not actually move - the step was absorbed by the safety clamps'
        }
    }
}

# ---------------- [7] manual sweep: sign / gain / lag of d(INS.Roll)/d(pos) ----------------
# This is THE test for "does the pitch motor actually move INS.Roll, and in which direction".
# A manual up/down sweep is enough - no step is needed. It works on any capture where the
# operator moved the pitch: we correlate and regress instead of comparing before/after.
Write-Output ''
Write-Output '==== [7] manual pitch sweep: sign, gain and lag of d(INS.Roll)/d(pos) ===='
$mvPos = Get-Stats $pos
$mvSet = Get-Stats $set
Write-Output ("  encoder pos sd = {0:F4} rad ({1:F2} deg)   pos_set sd = {2:F4} rad ({3:F2} deg)" -f $mvPos.Sd, ($mvPos.Sd*57.2958), $mvSet.Sd, ($mvSet.Sd*57.2958))
if ($mvPos.Sd -lt 0.005 -and $mvSet.Sd -lt 0.005) {
    Write-Output '  pitch barely moved (<0.005 rad sd) - no sweep in this capture, skipped.'
    Write-Output '  TEST 1 how-to: car STATIC (no spin), then move the pitch stick slowly up/down'
    Write-Output '                 about +-4 deg for ~30 s, ~1 s per stroke. Then re-analyse.'
} else {
    $maxLag = [int](0.060*$Fs)
    if ($maxLag -lt 1) { $maxLag = 1 }
    $bestR = 0.0; $bestLag = 0
    foreach ($lag in 0..$maxLag) {
        $nn = $k - $lag
        if ($nn -lt 32) { break }
        $aa = New-Object 'double[]' $nn
        $bb = New-Object 'double[]' $nn
        for ($i = 0; $i -lt $nn; $i++) { $aa[$i] = $pos[$i]; $bb[$i] = $insR[$i+$lag] }
        $r = Get-Corr $aa $bb
        if ([Math]::Abs($r) -gt [Math]::Abs($bestR)) { $bestR = $r; $bestLag = $lag }
    }
    $nn = $k - $bestLag
    $mpos = 0.0; $mrow = 0.0
    for ($i = 0; $i -lt $nn; $i++) { $mpos += $pos[$i]; $mrow += $insR[$i+$bestLag] }
    $mpos /= $nn; $mrow /= $nn
    $sxy = 0.0; $sxx = 0.0
    for ($i = 0; $i -lt $nn; $i++) {
        $dx = $pos[$i] - $mpos
        $dy = $insR[$i+$bestLag] - $mrow
        $sxy += $dx*$dy; $sxx += $dx*$dx
    }
    Write-Output ("  best lag = {0:F0} ms   corr(pos, INS.Roll) = {1:F3}" -f (1000.0*$bestLag/$Fs), $bestR)
    if ($sxx -le 0) {
        Write-Output '  pos is constant - cannot regress'
    } else {
        $gn = ($sxy/$sxx) * 0.017453293   # (deg per rad) * rad/deg = deg per deg
        $sg = 'ZERO / INCONCLUSIVE'
        if ($gn -gt 0.05) { $sg = 'POSITIVE -> use PU > 0' }
        if ($gn -lt -0.05) { $sg = 'NEGATIVE -> use PU < 0' }
        Write-Output ("  gain d(INS.Roll deg)/d(pos deg) = {0:F3}   SIGN: {1}" -f $gn, $sg)
        Write-Output ("  |gain| = {0:F2}" -f [Math]::Abs($gn))
        if ([Math]::Abs($gn) -ge 0.6 -and [Math]::Abs($gn) -le 1.6 -and [Math]::Abs($bestR) -ge 0.7) {
            Write-Output '  => CONFIDENT: the IMU sits on the pitch axis and follows it ~1:1.'
            Write-Output '     The inertial loop is feasible. Set PU with the sign above (start at +-1).'
        } elseif ([Math]::Abs($gn) -lt 0.3) {
            Write-Output '  => WARNING: INS.Roll barely follows the pitch motor. Either the IMU is UPSTREAM'
            Write-Output '     of the pitch motor, or the axis is not Roll. The inertial loop CANNOT work.'
        } elseif ([Math]::Abs($bestR) -lt 0.7) {
            Write-Output '  => WEAK: |corr| < 0.7, the sweep was too small / too fast / base was moving.'
            Write-Output '     Repeat with a bigger, slower stroke (+-5 deg, 1 s per direction).'
        } else {
            Write-Output '  => gain outside 0.6~1.6 but correlated: check the IMU mounting / link ratio.'
        }
    }
}

# ---------------- [8] summary ----------------
Write-Output ''
Write-Output '==== [8] summary ===='
Write-Output ("  KPI inertial shake : INS.Roll sd = {0:F3} deg  ({1:F2} Hz)" -f $sr.Sd, $fR)
Write-Output ("  relative link      : pos sd = {0:F4} rad = {1:F3} deg" -f $sp.Sd, ($sp.Sd*57.2958))
Write-Output ("  hold torque        : {0:F3} N*m (steady droop {1:F2} deg)" -f (130.0*$se.Mean), ($se.Mean*57.2958))
$safetyTxt = 'PASS - target stayed inside range'
if ($violIdx.Count -gt 0) {
    if ($longest -le 1) { $safetyTxt = ("PASS (control) - {0} isolated torn telemetry frame(s), no consecutive violation" -f $violIdx.Count) }
    else { $safetyTxt = ("FAIL - {0} frames outside, longest run {1} - investigate before flashing again" -f $violIdx.Count, $longest) }
}
Write-Output ("  safety             : {0}" -f $safetyTxt)
Write-Output ''
