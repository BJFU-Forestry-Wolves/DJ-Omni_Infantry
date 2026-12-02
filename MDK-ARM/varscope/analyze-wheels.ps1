param(
    [string] $InFile = '',
    [double] $Fs = 0,
    [double] $XtlWz = 120.0,
    [double] $WheelDiaM = 0.1524,
    [double] $CleanTol = 0.5,
    [double] $MinRunSec = 1.5,
    [double] $BiasFR = -0.07, [double] $BiasFL = -0.82, [double] $BiasBL = -0.77, [double] $BiasBR = -0.06,
    [double] $TrimFR = 1.0267, [double] $TrimFL = 1.0434, [double] $TrimBL = 1.0429, [double] $TrimBR = 1.0124
)
# Chassis translation diagnosis from a 12-channel capture taken in steady Chassis_XTL.
#
# v2 (2026-12-02): the wheel speeds HUNT (sd 5-7 rpm on a 120 rpm target), so a plain mean
# over a short clean window is not trustworthy. This version
#   * uses the MEDIAN (robust to the hunting),
#   * splits the clean time into contiguous runs and tests consistency between runs,
#   * reports the hunting amplitude.
#
# Forward mixing (sticks centred => Vx=Vy=0):  cmd_i = (-Wz + bias_i) * trim_i
# Inverse mixing (what the robot really does): Vx=(FL+BL-FR-BR)/4, Vy=(BL+BR-FR-FL)/4,
#   W=-(FR+FL+BL+BR)/4.   Vx/Vy != 0 while spinning == "walks in one fixed direction".
# Bias so every wheel measures exactly -Wz:  bias_i' = -Wz/(g_i*trim_i) + Wz,  g_i=M_i/C_i
# CH11 (commanded FL wheel) == (-Wz+bias_FL)*trim_FL exactly when the stick is untouched,
# so it doubles as a "was the operator driving?" flag. Clean rows are selected with it.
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
foreach ($k in $need) { if (-not $map.ContainsKey($k)) { throw ("missing " + $k + " - need a 12-channel capture") } }
$n = $lines.Count - 1 - $st
$inv = [System.Globalization.CultureInfo]::InvariantCulture
$c = @{}
foreach ($k in $need) { $c[$k] = New-Object 'double[]' $n }
for ($i = $st + 1; $i -lt $lines.Count; $i++) {
    $p = $lines[$i].Split(',')
    foreach ($k in $need) { $c[$k][$i-1-$st] = [double]::Parse($p[$map[$k]], $inv) }
}
Write-Output ("rows={0}  Fs={1:F1} Hz  duration={2:F1} s" -f $n, $Fs, ($n/$Fs))

# ---------- clean-row selection ----------
$expFL = (-$XtlWz + $BiasFL) * $TrimFL
$clean = New-Object 'bool[]' $n
$nXtl = 0; $nClean = 0
for ($i = 0; $i -lt $n; $i++) {
    if ([Math]::Abs($c['ch4'][$i] - $XtlWz) -lt 2.0) {
        $nXtl++
        if ([Math]::Abs($c['ch11'][$i] - $expFL) -lt $CleanTol) { $clean[$i] = $true; $nClean++ }
    }
}
Write-Output ''
Write-Output '==== [0] usable data ===='
Write-Output ("XTL rows   = {0} ({1:F1} s)" -f $nXtl, ($nXtl/$Fs))
Write-Output ("clean rows = {0} ({1:F1} s, {2:P0} of XTL)  [stick untouched: CH11 within +-{3} rpm of {4:F3}]" -f `
    $nClean, ($nClean/$Fs), ($nClean/[double][Math]::Max(1,$nXtl)), $CleanTol, $expFL)

$runs = New-Object System.Collections.Generic.List[object]
$i = 0
while ($i -lt $n) {
    if ($clean[$i]) {
        $j = $i; while ($j -lt $n -and $clean[$j]) { $j++ }
        if (($j-$i)/$Fs -ge $MinRunSec) { $runs.Add([pscustomobject]@{S=$i;E=$j-1}) }
        $i = $j
    } else { $i++ }
}
Write-Output ("clean runs = {0} (>= {1:F1} s each)" -f $runs.Count, $MinRunSec)
if ($runs.Count -eq 0) { throw 'no usable clean run - capture again with the stick untouched for 20-30 s' }

function Med-CH($ch, $run) {
    $a = New-Object System.Collections.Generic.List[double]
    for ($q = $run.S; $q -le $run.E; $q++) { $a.Add($c[$ch][$q]) }
    $s = $a | Sort-Object
    return $s[[int]($s.Count/2)]
}
function Mean-CH($ch, $run) {
    $s = 0.0; $k = 0
    for ($q = $run.S; $q -le $run.E; $q++) { $s += $c[$ch][$q]; $k++ }
    return ($s/[Math]::Max(1,$k))
}
function Sd-CH($ch, $run) {
    $m = Mean-CH $ch $run; $v = 0.0; $k = 0
    for ($q = $run.S; $q -le $run.E; $q++) { $v += ($c[$ch][$q]-$m)*($c[$ch][$q]-$m); $k++ }
    return [Math]::Sqrt($v/[Math]::Max(1,($k-1)))
}
$mps = [Math]::PI * $WheelDiaM / 60.0

# ---------- per-run drift (consistency test) ----------
Write-Output ''
Write-Output '==== [1] translation per clean run (median-based, consistency check) ===='
Write-Output ("{0,-20} {1,7} {2,9} {3,9} {4,9} {5,11}" -f 'run','len(s)','Vx(rpm)','Vy(rpm)','W(rpm)','drift mm/s')
$vxList = New-Object System.Collections.Generic.List[double]
$vyList = New-Object System.Collections.Generic.List[double]
foreach ($r in $runs) {
    $fr = Med-CH 'ch7' $r; $fl = Med-CH 'ch8' $r; $bl = Med-CH 'ch9' $r; $br = Med-CH 'ch10' $r
    $vx = ($fl + $bl - $fr - $br)/4.0
    $vy = ($bl + $br - $fr - $fl)/4.0
    $w  = -($fr + $fl + $bl + $br)/4.0
    $vxList.Add($vx); $vyList.Add($vy)
    $dr = [Math]::Sqrt($vx*$vx + $vy*$vy)
    Write-Output ("t={0,6:F1}..{1,6:F1}s {2,7:F1} {3,9:F3} {4,9:F3} {5,9:F3} {6,11:F2}" -f ($r.S/$Fs), ($r.E/$Fs), (($r.E-$r.S+1)/$Fs), $vx, $vy, $w, ($dr*$mps*1000.0))
}
$vxS = $vxList | Sort-Object
$vyS = $vyList | Sort-Object
$vxMed = $vxS[[int]($vxS.Count/2)]
$vyMed = $vyS[[int]($vyS.Count/2)]
Write-Output ''
Write-Output ("Vx across runs: median={0:F3}  range {1:F3}..{2:F3} rpm" -f $vxMed, $vxS[0], $vxS[$vxS.Count-1])
$sameSign = $true
foreach ($v in $vxList) { if ($v*$vxMed -lt 0) { $sameSign = $false } }
if ($sameSign -and $vxList.Count -ge 3) { Write-Output '  => Vx keeps the SAME SIGN in every run: systematic translation, not noise.' }
else { Write-Output '  => Vx changes sign between runs: estimate is inside the noise - need a longer clean window.' }

# ---------- pooled wheel table ----------
Write-Output ''
Write-Output '==== [2] per-wheel tracking (pooled clean rows, median) ===='
function Med-All($ch) {
    $a = New-Object System.Collections.Generic.List[double]
    foreach ($r in $runs) { for ($q = $r.S; $q -le $r.E; $q++) { $a.Add($c[$ch][$q]) } }
    $s = $a | Sort-Object
    return $s[[int]($s.Count/2)]
}
$mFR = Med-All 'ch7'; $mFL = Med-All 'ch8'; $mBL = Med-All 'ch9'; $mBR = Med-All 'ch10'
$cmdFR = (-$XtlWz + $BiasFR) * $TrimFR
$cmdFL = (-$XtlWz + $BiasFL) * $TrimFL
$cmdBL = (-$XtlWz + $BiasBL) * $TrimBL
$cmdBR = (-$XtlWz + $BiasBR) * $TrimBR
Write-Output ("{0,-4} {1,12} {2,12} {3,11} {4,11} {5,11}" -f 'wheel','cmd(rpm)','median','g=meas/cmd','sd(rpm)','err vs -Wz')
$rows2 = @(@('FR',$cmdFR,$mFR,'ch7'),@('FL',$cmdFL,$mFL,'ch8'),@('BL',$cmdBL,$mBL,'ch9'),@('BR',$cmdBR,$mBR,'ch10'))
$sdList = New-Object System.Collections.Generic.List[double]
foreach ($r in $rows2) {
    $sd = Sd-CH $r[3] $runs[0]
    $sdList.Add($sd)
    Write-Output ("{0,-4} {1,12:F3} {2,12:F3} {3,11:F4} {4,11:F3} {5,11:F3}" -f $r[0], $r[1], $r[2], ($r[2]/$r[1]), $sd, ($r[2] + $XtlWz))
}
Write-Output ("wheel hunting sd = {0:F1}..{1:F1} rpm on a {2:F0} rpm target  (the wheels are not steady; that also shakes the base)" -f `
    (($sdList | Measure-Object -Minimum).Minimum), (($sdList | Measure-Object -Maximum).Maximum), $XtlWz)

# ---------- deadband check ----------
$flCmdTel = Med-All 'ch11'
Write-Output ''
Write-Output '==== [3] stick-centre / deadband check ===='
Write-Output ("CH11 median={0:F3}  expected={1:F3}  diff={2:F3} rpm" -f $flCmdTel, $cmdFL, ($flCmdTel - $cmdFL))

# ---------- inverse mixing ----------
$Vx = ($mFL + $mBL - $mFR - $mBR)/4.0
$Vy = ($mBL + $mBR - $mFR - $mFL)/4.0
$W  = -($mFR + $mFL + $mBL + $mBR)/4.0
$driftRpm = [Math]::Sqrt($Vx*$Vx + $Vy*$Vy)
Write-Output ''
Write-Output '==== [4] inverse mixing (pooled medians) ===='
Write-Output ("rotation      W  = {0,8:F3} rpm-equivalent" -f $W)
Write-Output ("translation   Vx = {0,8:F3} rpm -> {1,7:F2} mm/s" -f $Vx, ($Vx*$mps*1000.0))
Write-Output ("              Vy = {0,8:F3} rpm -> {1,7:F2} mm/s" -f $Vy, ($Vy*$mps*1000.0))
Write-Output ("resultant drift  = {0:F3} rpm -> {1:F2} mm/s  ({2:F0} cm/min, wheel dia {3:F0} mm assumed)" -f $driftRpm, ($driftRpm*$mps*1000.0), ($driftRpm*$mps*6000.0), ($WheelDiaM*1000.0))
$four = @($mFR,$mFL,$mBL,$mBR)
Write-Output ("spread (max-min) = {0:F3} rpm   mean = {1:F3} rpm" -f ((($four|Measure-Object -Maximum).Maximum)-(($four|Measure-Object -Minimum).Minimum)), (($mFR+$mFL+$mBL+$mBR)/4.0))

# ---------- proposed bias ----------
Write-Output ''
Write-Output '==== [5] proposed Chassis_WheelBias ===='
$pFR = -$XtlWz/(($mFR/$cmdFR)*$TrimFR) + $XtlWz
$pFL = -$XtlWz/(($mFL/$cmdFL)*$TrimFL) + $XtlWz
$pBL = -$XtlWz/(($mBL/$cmdBL)*$TrimBL) + $XtlWz
$pBR = -$XtlWz/(($mBR/$cmdBR)*$TrimBR) + $XtlWz
Write-Output ("  current : {{ {0:F2}, {1:F2}, {2:F2}, {3:F2} }}" -f $BiasFR, $BiasFL, $BiasBL, $BiasBR)
Write-Output ("  proposed: {{ {0:F2}, {1:F2}, {2:F2}, {3:F2} }}" -f $pFR, $pFL, $pBL, $pBR)
$nFR = (-$XtlWz + $pFR)*$TrimFR; $nFL = (-$XtlWz + $pFL)*$TrimFL
$nBL = (-$XtlWz + $pBL)*$TrimBL; $nBR = (-$XtlWz + $pBR)*$TrimBR
$qFR = ($mFR/$cmdFR)*$nFR; $qFL = ($mFL/$cmdFL)*$nFL
$qBL = ($mBL/$cmdBL)*$nBL; $qBR = ($mBR/$cmdBR)*$nBR
$nVx = ($qFL + $qBL - $qFR - $qBR)/4.0
$nVy = ($qBL + $qBR - $qFR - $qFL)/4.0
$nDr = [Math]::Sqrt($nVx*$nVx + $nVy*$nVy)
Write-Output ("  projected: Vx={0:F3} Vy={1:F3} -> {2:F2} mm/s (was {3:F2})" -f $nVx, $nVy, ($nDr*$mps*1000.0), ($driftRpm*$mps*1000.0))
Write-Output ''
Write-Output 'Chassis_WheelBias is volatile float[4] { FR, FL, BL, BR } -> writable over SWD, no reflash.'
