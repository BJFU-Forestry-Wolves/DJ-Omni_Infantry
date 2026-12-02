param(
    [string] $InFile = '',
    [double] $Fs = 0,
    [double] $WinSec = 0.5,
    [double] $FFGain = -0.0463,
    [double] $KpSpd = 8.0,
    [double] $KiSpd = 0.02,
    [double] $KpAng = 0.45,
    [double] $KiAng = 0.01,
    [double] $XtlWz = 120.0
)
# XTL (small-gyro) analysis: tracking quality, one-sided overshoot, damping, loop terms.
# Geometry: CH0 yawTotal(deg) CH1 yawRef(deg) CH2 gyroZ(rad/s) CH3 angPIDout(rad/s)
#           CH4 yawMotorOut CH5 chassisWz(deg/s) CH6 limitedAngle(deg)
#           CH7 chassisWheelRpm CH8 spdPIDsum
# ASCII only.
$ErrorActionPreference = 'Stop'
if (-not $InFile) {
    $cand = Get-ChildItem -Path $env:TEMP -Filter 'vofa_xtl_*.csv' -ErrorAction SilentlyContinue |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if (-not $cand) { throw 'no vofa_xtl_*.csv - pass -InFile' }
    $InFile = $cand.FullName
}
Write-Output ("file: {0}" -f $InFile)
$lines = [System.IO.File]::ReadAllLines($InFile)
$st = 0
if ($lines[0].StartsWith('#')) { Write-Output ("meta: {0}" -f $lines[0]); $m = [regex]::Match($lines[0],'rate_hz=([0-9.]+)'); if ($m.Success -and $Fs -le 0) { $Fs = [double]::Parse($m.Groups[1].Value,[System.Globalization.CultureInfo]::InvariantCulture) }; $st = 1 }
$hdr = $lines[$st].Split(',')
$map = @{}
for ($i = 0; $i -lt $hdr.Length; $i++) { $mm = [regex]::Match($hdr[$i], '^(ch\d+)_'); if ($mm.Success) { $map[$mm.Groups[1].Value] = $i } }
if (-not $map.ContainsKey('ch8')) { throw 'need 9 channels' }
$n = $lines.Count - 1 - $st
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$c = @{}
foreach ($k in $map.Keys) { $c[$k] = New-Object 'double[]' $n }
for ($i = $st + 1; $i -lt $lines.Count; $i++) { $p = $lines[$i].Split(','); foreach ($k in $map.Keys) { $c[$k][$i-1-$st] = [double]::Parse($p[$map[$k]], $inv) } }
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
if ($Fs -le 0) { $Fs = 288.0; Write-Output '  (assuming 288 Hz)' }

function Stat($a) {
    if ($a.Count -lt 2) { return [pscustomobject]@{N=0;Mean=0;Sd=0;Min=0;Max=0;Pp=0} }
    $m = 0.0; foreach ($x in $a) { $m += $x }; $m /= $a.Count
    $v = 0.0; $mn = 1e18; $mx = -1e18
    foreach ($x in $a) { $v += ($x-$m)*($x-$m); if ($x -lt $mn) { $mn = $x }; if ($x -gt $mx) { $mx = $x } }
    return [pscustomobject]@{N=$a.Count;Mean=$m;Sd=[Math]::Sqrt($v/($a.Count-1));Min=$mn;Max=$mx;Pp=($mx-$mn)}
}
$err = New-Object 'double[]' $n
for ($i = 0; $i -lt $n; $i++) { $err[$i] = $c['ch0'][$i] - $c['ch1'][$i] }

# ---------- [0] mode / spin verification ----------
$wzS = Stat $c['ch5']
$whS2 = Stat $c['ch7']
$xtlRows = 0
for ($i = 0; $i -lt $n; $i++) { if ([Math]::Abs($c['ch5'][$i] - $XtlWz) -lt 1.0) { $xtlRows++ } }
Write-Output ''
Write-Output '==== [0] mode + spin ===='
Write-Output ("duration={0:F1}s  rows={1}  Fs={2:F1} Hz" -f ($n/$Fs), $n, $Fs)
Write-Output ("CH5 chassisWz : mean={0:F3} min={1:F2} max={2:F2} ; rows at exactly {3:F0} = {4:P1}  => {5}" -f `
    $wzS.Mean, $wzS.Min, $wzS.Max, $XtlWz, ($xtlRows/[double]$n), (&{ if (($xtlRows/[double]$n) -gt 0.8) { 'Chassis_XTL' } else { 'NOT XTL' } }))
Write-Output ("CH7 wheel rpm : mean={0:F2} sd={1:F2} min={2:F1} max={3:F1}  (XTL with Wz=120 => about -120)" -f $whS2.Mean, $whS2.Sd, $whS2.Min, $whS2.Max)
Write-Output ("CH1 yawRef    : {0}" -f (Stat $c['ch1']))
Write-Output ("CH6 limitedAngle : min={0:F1} max={1:F1} (should sweep 0..360 continuously in XTL)" -f (Stat $c['ch6']).Min, (Stat $c['ch6']).Max)
if (($xtlRows/[double]$n) -lt 0.8) { Write-Output '  !! not XTL - the rest of this report is for XTL only' }

# ---------- [1] tracking quality + one-sided overshoot ----------
$e = Stat $err
$skew = 0.0; $kurt = 0.0
for ($i = 0; $i -lt $n; $i++) { $d = ($err[$i]-$e.Mean)/$e.Sd; $skew += $d*$d*$d; $kurt += $d*$d*$d*$d }
$skew /= $n; $kurt = $kurt/$n - 3.0
Write-Output ''
Write-Output '==== [1] tracking quality (error = CH0-CH1) ===='
Write-Output ("mean={0,8:F4}  sd={1,7:F4}  pp={2,7:F4} deg" -f $e.Mean, $e.Sd, $e.Pp)
Write-Output ("min={0,8:F4}  max={1,8:F4}  |min|/|max| = {2:F3}   (>1 => excursions are bigger on the NEGATIVE side)" -f $e.Min, $e.Max, ([Math]::Abs($e.Min)/[Math]::Abs($e.Max)))
Write-Output ("skewness={0:F3}  excess kurtosis={1:F3}   (skew<0 => tail on the negative side)" -f $skew, $kurt)
$srt = $err | Sort-Object
foreach ($p in @(0.1,1,5,25,50,75,95,99,99.9)) {
    Write-Output ("  p{0,-5} = {1,8:F4} deg" -f $p, $srt[[int][Math]::Min($n-1, [Math]::Floor($n*$p/100))])
}
$neg = 0; for ($i = 0; $i -lt $n; $i++) { if ($err[$i] -lt $e.Mean) { $neg++ } }
Write-Output ("below-mean fraction = {0:P1} (50% = symmetric)" -f ($neg/[double]$n))

# ---------- [2] excursions and overshoot ratio ----------
# excursion = contiguous run with |err-mean| > 2 sd
$thr = 2.0*$e.Sd
$ex = New-Object System.Collections.Generic.List[object]
$i = 0
while ($i -lt $n) {
    if ([Math]::Abs($err[$i]-$e.Mean) -gt $thr) {
        $j = $i; $pk = 0.0; $pks = 0
        while ($j -lt $n -and [Math]::Abs($err[$j]-$e.Mean) -gt $thr) {
            $v = $err[$j]-$e.Mean
            if ([Math]::Abs($v) -gt [Math]::Abs($pk)) { $pk = $v; $pks = 1 }
            $j++
        }
        # reverse peak within the following 2 s
        $k1 = $j; $k2 = [Math]::Min($n-1, $j + [int](2.0*$Fs)); $rev = 0.0
        for ($q = $k1; $q -le $k2; $q++) { $v = $err[$q]-$e.Mean; if ($v*$pk -lt 0 -and [Math]::Abs($v) -gt [Math]::Abs($rev)) { $rev = $v } }
        $ex.Add([pscustomobject]@{ T=($i/$Fs); Sign=[Math]::Sign($pk); Peak=$pk; Rev=$rev; Ratio=(&{ if ([Math]::Abs($pk) -gt 0) { [Math]::Abs($rev)/[Math]::Abs($pk) } else { 0 } }) })
        $i = $j
    } else { $i++ }
}
Write-Output ''
Write-Output ("==== [2] excursions beyond 2 sigma (={0:F3} deg) ====" -f $thr)
Write-Output ("count={0}   over {1:F1}s  => one every {2:F1}s" -f $ex.Count, ($n/$Fs), (&{ if ($ex.Count -gt 0) { ($n/$Fs)/$ex.Count } else { 0 } }))
$posN = 0; $negN = 0; $rpos = New-Object System.Collections.Generic.List[double]; $rneg = New-Object System.Collections.Generic.List[double]
foreach ($x in $ex) { if ($x.Sign -gt 0) { $posN++; $rpos.Add($x.Ratio) } else { $negN++; $rneg.Add($x.Ratio) } }
function M($a) { if ($a.Count -eq 0) { return 'n/a' }; $s = 0.0; foreach ($v in $a) { $s += $v }; return ("{0:F3} (n={1})" -f ($s/$a.Count), $a.Count) }
Write-Output ("  positive excursions: {0}   mean overshoot ratio = {1}" -f $posN, (M $rpos))
Write-Output ("  negative excursions: {0}   mean overshoot ratio = {1}" -f $negN, (M $rneg))
Write-Output '  (overshoot ratio = reverse peak / first peak; ~0.5 critically damped, >1 = clear overshoot)'
foreach ($x in ($ex | Sort-Object { [Math]::Abs($_.Peak) } -Descending | Select-Object -First 10)) {
    Write-Output ("   t={0,6:F2}s  peak={1,7:F3}  reverse={2,7:F3}  ratio={3:F2}" -f $x.T, $x.Peak, $x.Rev, $x.Ratio)
}

# ---------- [3] damping sign ----------
$p = 0.0; $pp = 0; $W = [int]$Fs; $tot = 0; $rsum = 0.0
for ($i = 0; $i -lt $n; $i++) { $p += $c['ch4'][$i]*($c['ch2'][$i]*57.29578) }
for ($k = 0; $k + $W -le $n; $k += $W) {
    $mm = 0.0; $gm = 0.0
    for ($q = 0; $q -lt $W; $q++) { $mm += $c['ch4'][$k+$q]; $gm += $c['ch2'][$k+$q] }
    $mm /= $W; $gm /= $W
    $sxy = 0.0; $sxx = 0.0; $syy = 0.0
    for ($q = 0; $q -lt $W; $q++) { $dx = $c['ch4'][$k+$q]-$mm; $dy = $c['ch2'][$k+$q]-$gm; $sxy += $dx*$dy; $sxx += $dx*$dx; $syy += $dy*$dy }
    if ($sxx -le 0 -or $syy -le 0) { continue }
    $rsum += $sxy/[Math]::Sqrt($sxx*$syy); $tot++
}
Write-Output ''
Write-Output '==== [3] damping ===='
Write-Output ("<motorOut * gyro_dps> = {0:F4}  (ok in XTL: the ff does the holding, sign is dominated by the constant ff)" -f ($p/$n))
Write-Output ("mean corr(motorOut, gyro) over 1 s windows = {0:F3} (n={1})" -f ($rsum/$tot), $tot)

# ---------- [4] loop terms ----------
$ff = $FFGain*$XtlWz
$spPm = 0.0; $spIm = 0.0; $spIm2 = 0.0; $angIm = 0.0
for ($i = 0; $i -lt $n; $i++) {
    $sp = $KpSpd*($c['ch3'][$i]-$c['ch2'][$i])
    $spPm += $sp
    $spIm += $c['ch4'][$i] - $ff - $sp
    $spIm2 += $KiSpd*$c['ch8'][$i]
    $angIm += ($c['ch3'][$i] - $KpAng*($c['ch1'][$i]-$c['ch0'][$i]))/$KiAng
}
Write-Output ''
Write-Output '==== [4] loop terms (means) ===='
Write-Output ("ff         = {0:F4} * {1:F0} = {2,7:F4}" -f $FFGain, $XtlWz, $ff)
Write-Output ("speedP     mean = {0,8:F4}" -f ($spPm/$n))
Write-Output ("speedI_a   mean = {0,8:F4}   (from motorOut)" -f ($spIm/$n))
Write-Output ("speedI_b   mean = {0,8:F4}   (= 0.02*CH8, cross-check)" -f ($spIm2/$n))
Write-Output ("  mismatch      = {0:F4}" -f (($spIm-$spIm2)/$n))
Write-Output ("angleI(sum) mean = {0,8:F2}   (sum_max=150)" -f ($angIm/$n))
Write-Output ("CH4 motorOut mean = {0,8:F4}  sd={1:F4} min={2:F3} max={3:F3}  (output_max=20)" -f (Stat $c['ch4']).Mean, (Stat $c['ch4']).Sd, (Stat $c['ch4']).Min, (Stat $c['ch4']).Max)
Write-Output ("CH8 spdPID.sum mean= {0,8:F1}  min={1:F1} max={2:F1}" -f (Stat $c['ch8']).Mean, (Stat $c['ch8']).Min, (Stat $c['ch8']).Max)
Write-Output ("CH2 gyro sd = {0:F3} deg/s" -f ((Stat $c['ch2']).Sd*57.29578))

# ---------- [5] spectrum ----------
function DftPeak($seg,$fs,$f0,$f1,$steps) {
    $N = $seg.Count; $m = 0.0; foreach ($x in $seg) { $m += $x }; $m /= $N
    $best = 0.0; $bf = 0.0
    for ($k = 0; $k -le $steps; $k++) {
        $f = $f0 + ($f1-$f0)*$k/$steps; $w = 2.0*[Math]::PI*$f/$fs
        $re = 0.0; $im = 0.0
        for ($q = 0; $q -lt $N; $q++) { $d = $seg[$q]-$m; $re += $d*[Math]::Cos($w*$q); $im -= $d*[Math]::Sin($w*$q) }
        $pw = $re*$re+$im*$im; if ($pw -gt $best) { $best = $pw; $bf = $f }
    }
    return $bf
}
$seg = New-Object 'double[]' ([Math]::Min($n, [int](6*$Fs)))
for ($q = 0; $q -lt $seg.Length; $q++) { $seg[$q] = $err[$q] }
Write-Output ''
Write-Output '==== [5] dominant frequency of the error (first 6 s) ===='
Write-Output ("  peak in 0.2-10 Hz = {0:F2} Hz" -f (DftPeak $seg $Fs 0.2 10.0 147))
