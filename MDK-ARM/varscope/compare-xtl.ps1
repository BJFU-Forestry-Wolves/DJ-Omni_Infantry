param(
    [string] $FileA = "$env:TEMP\vofa_xtl_02.csv",
    [string] $FileB = "$env:TEMP\vofa_xtl_03.csv",
    [double] $Fs = 0,
    [double] $XtlWz = 120.0,
    [double] $MinSegSec = 3.0
)
# Side-by-side comparison of two XTL captures, using only the steady Chassis_XTL segments.
# Metrics: tracking quality, one-sided overshoot ratio, amplitude asymmetry, damping proxies.
# Usage:  .\compare-xtl.ps1 -FileA old.csv -FileB new.csv
# ASCII only.
$ErrorActionPreference = 'Stop'
$Files = @($FileA, $FileB)

function Stat($a) {
    if ($a.Count -lt 2) { return [pscustomobject]@{N=0;Mean=0;Sd=0;Min=0;Max=0;Pp=0} }
    $m=0.0; foreach($x in $a){$m+=$x}; $m/=$a.Count
    $v=0.0; $mn=1e18; $mx=-1e18
    foreach($x in $a){ $v+=($x-$m)*($x-$m); if($x -lt $mn){$mn=$x}; if($x -gt $mx){$mx=$x} }
    return [pscustomobject]@{N=$a.Count;Mean=$m;Sd=[Math]::Sqrt($v/($a.Count-1));Min=$mn;Max=$mx;Pp=($mx-$mn)}
}

function DftPeak($seg,$fs,$f0,$f1,$steps) {
    $N=$seg.Count; if ($N -lt 64) { return 0.0 }
    $m=0.0; foreach($x in $seg){$m+=$x}; $m/=$N
    $best=0.0; $bf=0.0
    for ($k=0; $k -le $steps; $k++) {
        $f=$f0+($f1-$f0)*$k/$steps; $w=2.0*[Math]::PI*$f/$fs
        $re=0.0; $im=0.0
        for ($q=0; $q -lt $N; $q++) { $d=$seg[$q]-$m; $re+=$d*[Math]::Cos($w*$q); $im-=$d*[Math]::Sin($w*$q) }
        $pw=$re*$re+$im*$im; if ($pw -gt $best) { $best=$pw; $bf=$f }
    }
    return $bf
}

function Analyze([string] $path) {
    if (-not (Test-Path $path)) { throw ("missing: " + $path) }
    $lines = [System.IO.File]::ReadAllLines($path)
    $st = 0; $fs = $Fs
    if ($lines[0].StartsWith('#')) {
        $mm = [regex]::Match($lines[0], 'rate_hz=([0-9.]+)')
        if ($mm.Success -and $fs -le 0) { $fs = [double]::Parse($mm.Groups[1].Value,[System.Globalization.CultureInfo]::InvariantCulture) }
        $st = 1
    }
    if ($fs -le 0) { $fs = 288.0 }
    $hdr = $lines[$st].Split(',')
    $mapc = @{}
    for ($i=0; $i -lt $hdr.Length; $i++) { $m2=[regex]::Match($hdr[$i],'^(ch\d+)_'); if($m2.Success){ $mapc[$m2.Groups[1].Value]=$i } }
    $n = $lines.Count - 1 - $st
    $inv = [System.Globalization.CultureInfo]::InvariantCulture
    $c = @{}
    foreach ($k in $mapc.Keys) { $c[$k] = New-Object 'double[]' $n }
    for ($i = $st+1; $i -lt $lines.Count; $i++) { $p=$lines[$i].Split(','); foreach($k in $mapc.Keys){ $c[$k][$i-1-$st]=[double]::Parse($p[$mapc[$k]],$inv) } }
# ---- 2026-12-02 compatibility remap (no angPID channel needed here) ----
$raw = $c
$c = @{}
$c['ch0'] = $raw['ch0']; $c['ch1'] = $raw['ch1']; $c['ch2'] = $raw['ch2']
$c['ch4'] = $raw['ch3']; $c['ch5'] = $raw['ch4']; $c['ch6'] = $raw['ch5']
$c['ch7'] = $raw['ch8']; $c['ch8'] = $raw['ch6']

    # XTL segments: CH5 clamped at +XtlWz
    $isX = New-Object 'bool[]' $n
    for ($i=0; $i -lt $n; $i++) { if ([Math]::Abs($c['ch5'][$i]-$XtlWz) -lt 2.0) { $isX[$i]=$true } }
    $segs = New-Object System.Collections.Generic.List[object]
    $i = 0
    while ($i -lt $n) {
        if ($isX[$i]) {
            $j=$i; while ($j -lt $n -and $isX[$j]) { $j++ }
            if (($j-$i)/$fs -ge $MinSegSec) { $segs.Add([pscustomobject]@{S=$i;E=$j-1}) }
            $i=$j
        } else { $i++ }
    }
    $tot = 0
    foreach ($s in $segs) { $tot += ($s.E-$s.S+1) }

    $errL = New-Object System.Collections.Generic.List[double]
    $wL   = New-Object System.Collections.Generic.List[double]
    $moL  = New-Object System.Collections.Generic.List[double]
    $gyL  = New-Object System.Collections.Generic.List[double]
    $ssL  = New-Object System.Collections.Generic.List[double]
    $dphi = New-Object System.Collections.Generic.List[double]
    foreach ($s in $segs) {
        for ($q=$s.S; $q -le $s.E; $q++) {
            $errL.Add($c['ch0'][$q]-$c['ch1'][$q]); $wL.Add($c['ch7'][$q])
            $moL.Add($c['ch4'][$q]); $gyL.Add($c['ch2'][$q]); $ssL.Add($c['ch8'][$q])
        }
        for ($q=$s.S+1; $q -le $s.E; $q++) {
            $d=$c['ch6'][$q]-$c['ch6'][$q-1]
            if ($d -gt 180) { $d -= 360 }; if ($d -lt -180) { $d += 360 }
            $dphi.Add($d)
        }
    }
    $E = Stat $errL; $Wl = Stat $wL; $Mo = Stat $moL; $Gy = Stat $gyL; $Ss = Stat $ssL; $Dp = Stat $dphi
    $spin = ($Dp.Mean)*$fs

    # excursions beyond 2 sd over the pooled segment, classified by sign
    $m = $E.Mean; $sd = $E.Sd; $thr = 2.0*$sd
    $posN=0; $negN=0; $posPk=New-Object System.Collections.Generic.List[double]; $negPk=New-Object System.Collections.Generic.List[double]
    $posR=New-Object System.Collections.Generic.List[double]; $negR=New-Object System.Collections.Generic.List[double]
    foreach ($s in $segs) {
        $i = $s.S
        while ($i -le $s.E) {
            if ([Math]::Abs($errL[$i-$s.S+0] - $m) -gt $thr) { } # placeholder (unused)
            $i++
        }
    }
    # do it on the concatenated series
    $arr = $errL.ToArray()
    $nn = $arr.Length
    $i = 0
    while ($i -lt $nn) {
        if ([Math]::Abs($arr[$i]-$m) -gt $thr) {
            $j=$i; $pk=0.0
            while ($j -lt $nn -and [Math]::Abs($arr[$j]-$m) -gt $thr) { $v=$arr[$j]-$m; if([Math]::Abs($v) -gt [Math]::Abs($pk)){$pk=$v}; $j++ }
            $k2=[Math]::Min($nn-1, $j + [int](1.5*$fs)); $rev=0.0
            for ($q=$j; $q -le $k2; $q++) { $d=$arr[$q]-$m; if ($d*$pk -lt 0 -and [Math]::Abs($d) -gt [Math]::Abs($rev)) { $rev=$d } }
            $rt = 0.0; if ([Math]::Abs($pk) -gt 0) { $rt=[Math]::Abs($rev)/[Math]::Abs($pk) }
            if ($pk -gt 0) { $posN++; $posPk.Add([Math]::Abs($pk)); $posR.Add($rt) } else { $negN++; $negPk.Add([Math]::Abs($pk)); $negR.Add($rt) }
            $i=$j
        } else { $i++ }
    }
    function Avg($l) { if ($l.Count -eq 0) { return 0.0 }; $t=0.0; foreach($x in $l){$t+=$x}; return ($t/$l.Count) }
    $pp = Avg $posPk; $np = Avg $negPk; $pr = Avg $posR; $nr = Avg $negR
    # absolute-threshold exposure (fair across runs even when sigma changes)
    $a02=0; $a04=0
    for ($q=0; $q -lt $nn; $q++) { $d=[Math]::Abs($arr[$q]-$m); if ($d -gt 0.2) { $a02++ }; if ($d -gt 0.4) { $a04++ } }
    $segSec = $nn/$fs
    $pct02 = 0.0; $pct04 = 0.0
    if ($nn -gt 0) { $pct02 = 100.0*$a02/$nn; $pct04 = 100.0*$a04/$nn }
    # dominant frequency of the first 6 s of the longest segment
    $lg = $segs | Sort-Object { $_.E - $_.S } -Descending | Select-Object -First 1
    $fdom = 0.0
    if ($null -ne $lg) {
        $len = [Math]::Min(6.0*$fs, ($lg.E-$lg.S+1))
        $segA = New-Object 'double[]' ([int]$len)
        for ($q=0; $q -lt $len; $q++) { $segA[$q] = $c['ch0'][$lg.S+$q]-$c['ch1'][$lg.S+$q] }
        $fdom = DftPeak $segA $fs 0.2 10.0 147
    }
    return [pscustomobject]@{
        File=(Split-Path $path -Leaf); Fs=$fs; SegSec=($tot/$fs); NSeg=$segs.Count
        Spin=$spin; ErrMean=$E.Mean; ErrSd=$E.Sd; ErrPp=$E.Pp; ErrMin=$E.Min; ErrMax=$E.Max
        Exc=$posN+$negN; PosN=$posN; NegN=$negN; PosPeak=$pp; NegPeak=$np; PosRatio=$pr; NegRatio=$nr
        Asym=(&{ if ($pp -gt 0) { $np/$pp } else { 0 } })
        Pct02=$pct02; Pct04=$pct04
        WheelMean=$Wl.Mean; WheelTarget=(-$XtlWz); SpdSum=$Ss.Mean; MotOut=$Mo.Mean; GyroSd=($Gy.Sd*57.29578); Fdom=$fdom
    }
}

$rows = @()
foreach ($f in $Files) { $rows += (Analyze $f) }
Write-Output ''
Write-Output '================ XTL comparison (steady segments only) ================'
$labels = @('file','XTL seconds','segments','chassis spin deg/s','error mean','error sd','error pp','error min','error max',
            'excursions','pos n','neg n','pos mean peak','neg mean peak','pos overshoot ratio','neg overshoot ratio',
            'asym neg/pos','time above 0.2 deg %','time above 0.4 deg %','left-front wheel rpm','spdPID.sum mean','motorOut mean','gyro sd dps','dominant f Hz')
$props  = @('File','SegSec','NSeg','Spin','ErrMean','ErrSd','ErrPp','ErrMin','ErrMax','Exc','PosN','NegN','PosPeak','NegPeak',
            'PosRatio','NegRatio','Asym','Pct02','Pct04','WheelMean','SpdSum','MotOut','GyroSd','Fdom')
$fmt    = @('{0}','{0:F1}','{0}','{0:F1}','{0:F4}','{0:F4}','{0:F4}','{0:F4}','{0:F4}','{0}','{0}','{0}','{0:F3}','{0:F3}',
            '{0:F2}','{0:F2}','{0:F2}','{0:F2}','{0:F2}','{0:F3}','{0:F1}','{0:F3}','{0:F2}','{0:F2}')
Write-Output ("{0,-24} {1,-14} {2,-14}" -f 'metric','A (baseline)','B (new)')
Write-Output ('-'*56)
for ($k=0; $k -lt $props.Count; $k++) {
    $va = $rows[0].($props[$k]); $vb = $rows[1].($props[$k])
    $sa = if ($fmt[$k] -eq '{0}') { [string]$va } else { $fmt[$k] -f $va }
    $sb = if ($fmt[$k] -eq '{0}') { [string]$vb } else { $fmt[$k] -f $vb }
    Write-Output ("{0,-24} {1,-14} {2,-14}" -f $labels[$k], $sa, $sb)
}
Write-Output ''
Write-Output 'direction of improvement: error sd/pp down, overshoot ratio down toward ~0.5, asym closer to 1.00'
