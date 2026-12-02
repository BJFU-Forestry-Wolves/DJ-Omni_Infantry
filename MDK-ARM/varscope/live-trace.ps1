# =============================================================================
#  live-trace.ps1  --  headless live variable trace for DJ-Omni_Infantry
#
#  Reads firmware globals over SWD WITHOUT halting or resetting the CPU, by
#  driving OpenOCD's TCL RPC port directly. No VarScope GUI needed.
#
#  Symbol addresses are resolved from MDK-ARM\gimbal_task\gimbal_task.map at
#  run time, so a re-flash does NOT require editing this script.
#
#  Read MDK-ARM\varscope\LIVE-TRACE.md before using this. Short version:
#    1. NEVER pass reset / halt. The robot must keep running.
#    2. The .map must belong to the build that is actually flashed.
#    3. Always run -SelfTest first.
#
#  ASCII only on purpose (repo convention: cmd/PowerShell codepage safety).
#
#  Examples:
#    .\live-trace.ps1 -SelfTest                 # validate addresses, then exit
#    .\live-trace.ps1 -Seconds 60               # trace 60 s into %TEMP%
#    .\live-trace.ps1 -Seconds 120 -OutFile D:\run.csv
# =============================================================================

[CmdletBinding()]
param(
    [int]    $Seconds  = 60,
    [string] $OutFile  = (Join-Path $env:TEMP 'djomni_live_trace.csv'),
    [switch] $SelfTest,
    [switch] $KeepOpen,
    [switch] $NoLaunch,
    [string] $MapPath  = '',
    [string] $CfgPath  = '',
    [string] $OcdExe   = 'C:\cliontoolchain\OpenOCD-20231002-0.12.0\bin\openocd.exe'
)

$ErrorActionPreference = 'Stop'

# ---------------------------------------------------------------- paths ------
$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $MapPath) { $MapPath = Join-Path $repoRoot 'MDK-ARM\gimbal_task\gimbal_task.map' }
if (-not $CfgPath) { $CfgPath = Join-Path $repoRoot 'MDK-ARM\varscope\stm32f407-daplink.cfg' }

foreach ($p in @($MapPath, $CfgPath, $OcdExe)) {
    if (-not (Test-Path $p)) { throw "missing: $p" }
}

# --------------------------------------------------- map -> symbol table -----
Write-Host "[1/7] parsing map: $MapPath"
$mapLines = Get-Content -LiteralPath $MapPath -ErrorAction Stop
if ($mapLines.Count -lt 100) { throw "map looks truncated ($($mapLines.Count) lines) - rebuild first" }

function Resolve-Sym {
    param([string]$Name)
    $pat = '(^|\s)' + [regex]::Escape($Name) + '\s+0x([0-9a-fA-F]{8})\s'
    foreach ($ln in $mapLines) {
        $m = [regex]::Match($ln, $pat)
        if ($m.Success) { return [Convert]::ToInt32($m.Groups[2].Value, 16) }
    }
    return $null
}

$WANT = [ordered]@{
    Chassis_StatusData           = $null
    Motor_ChassisFontRightMotor  = $null
    Motor_ChassisFontLeftMotor   = $null
    Motor_ChassisBackLeftMotor   = $null
    Motor_ChassisBackRightMotor  = $null
    uwTick                       = $null
    gimbalyaw_fdb                = $null
    DM_KP                        = $null
    DM_KD                        = $null
}
$missing = @()
foreach ($k in @($WANT.Keys)) {
    $a = Resolve-Sym $k
    if ($null -eq $a) { $missing += $k } else { $WANT[$k] = $a }
}
if ($missing.Count) { throw ("symbols not found in map: " + ($missing -join ', ')) }
if ($WANT['Motor_ChassisFontRightMotor'] -ge $WANT['Motor_ChassisBackRightMotor']) {
    throw "motor symbols are not in ascending order - unexpected layout, abort"
}
foreach ($k in $WANT.Keys) { Write-Host ("      {0,-28} 0x{1:x8}" -f $k, $WANT[$k]) }

# struct layouts -- see LIVE-TRACE.md section 3.1
$OFF_ENC_SPEED = 8      # Motor_MotorTypeDef.encoder.speed
$MOTOR_SIZE    = 88     # sizeof(Motor_MotorTypeDef)

# ------------------------------------------------------- start openocd -------
function Test-RpcPort {
    # Is something already listening and accepting on the TCL RPC port?
    if (-not $NoLaunch) { }
    try {
        $c = New-Object System.Net.Sockets.TcpClient
        $iar = $c.BeginConnect('127.0.0.1', 6666, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne(400)) { $c.Close(); return $false }
        $c.EndConnect($iar); $c.Close()
        return $true
    } catch { return $false }
}

if (-not $NoLaunch -and (Test-RpcPort)) {
    # REUSE instead of kill+relaunch. Every extra openocd start/stop cycle is a
    # probe connect/disconnect; cheap CMSIS-DAP sticks eventually wedge into
    # "CMSIS-DAP command CMD_INFO failed" and then need a physical USB replug.
    Write-Host '[2/7] openocd already listening on 6666 -> REUSING it (no probe churn)'
    Write-Host '[3/7] skipped launch'
} elseif (-not $NoLaunch) {
    $stray = Get-Process openocd -ErrorAction SilentlyContinue
    if ($stray) {
        Write-Host "[2/7] killing stray openocd ($($stray.Count) proc) that is not answering on 6666"
        $stray | Stop-Process -Force
        Start-Sleep -Milliseconds 600
    } else {
        Write-Host "[2/7] no stale openocd"
    }

    Write-Host "[3/7] launching openocd"
    $ocdLog = Join-Path $env:TEMP 'djomni_openocd.log'
    if (Test-Path $ocdLog) { Remove-Item $ocdLog -Force }
    $ocdProc = Start-Process -FilePath $OcdExe -PassThru -NoNewWindow `
        -RedirectStandardError $ocdLog -RedirectStandardOutput "$ocdLog.out" `
        -ArgumentList ('-f "{0}" -c "telnet_port 4444" -c "gdb_port 3333" -c "tcl_port 6666" -c "init"' -f $CfgPath)
    # NOTE: Start-Process joins -ArgumentList with spaces WITHOUT quoting, which turns
    # "-c telnet_port 4444" into a stray "4444" argument -> "Unexpected command line
    # argument: 4444". Always pass one pre-quoted string (also protects paths with spaces).

    $ready = $false
    for ($i = 0; $i -lt 100; $i++) {
        Start-Sleep -Milliseconds 150
        if (Test-Path $ocdLog) {
            if (Select-String -LiteralPath $ocdLog -Pattern 'Listening on port 6666' -Quiet) { $ready = $true; break }
            if (Select-String -LiteralPath $ocdLog -Pattern 'CMD_INFO failed|could not claim|Entity not found' -Quiet) {
                Write-Host '--- openocd log ---'; Get-Content $ocdLog
                throw 'probe is wedged (CMD_INFO failed). Unplug the DAPLink USB HEAD from the PC, wait 2 s, plug back. pnputil/restart-device does NOT power-cycle it.'
            }
            if (Select-String -LiteralPath $ocdLog -Pattern 'Error|failed|could not' -Quiet) {
                Write-Host '--- openocd log ---'; Get-Content $ocdLog; throw 'openocd failed to start'
            }
        }
        if ($ocdProc.HasExited) { throw "openocd exited early (code $($ocdProc.ExitCode)) - see $ocdLog" }
    }
    if (-not $ready) { throw "openocd did not open port 6666 within 15 s - see $ocdLog" }
    $script:weLaunchedOcd = $true
    Write-Host '      openocd ready on 6666'
} else {
    Write-Host '[2/7] -NoLaunch: assuming openocd already running on 6666'
    Write-Host '[3/7] skipped'
}

# ------------------------------------------------------------ RPC client -----
$script:cli = $null; $script:stream = $null; $script:scratch = New-Object byte[] 262144

function Connect-Rpc {
    $script:cli = New-Object System.Net.Sockets.TcpClient
    $script:cli.Connect('127.0.0.1', 6666)
    $script:cli.ReceiveTimeout = 5000
    $script:stream = $script:cli.GetStream()
}

function Drain-Rpc {
    # Discard any bytes left over from an earlier (possibly aborted) command.
    # Without this, one desynced frame shifts EVERY later read by one
    # -> you get plausible-looking garbage (see LIVE-TRACE.md pitfall 15).
    if (-not $script:stream) { return }
    try {
        $guard = 0
        while ($script:stream.DataAvailable -and $guard -lt 64) {
            $null = $script:stream.Read($script:scratch, 0, $script:scratch.Length)
            $guard++
        }
    } catch { }
}

function Rpc-Call {
    param([string]$Cmd, [int]$TimeoutMs = 5000)
    Drain-Rpc
    $payload = [Text.Encoding]::ASCII.GetBytes($Cmd)
    $script:stream.Write([byte[]]@(0x1A), 0, 1)
    $script:stream.Write($payload, 0, $payload.Length)
    $script:stream.Write([byte[]]@(0x1A), 0, 1)
    $script:stream.Flush()
    $acc = New-Object System.Collections.Generic.List[byte]
    $sw = [Diagnostics.Stopwatch]::StartNew()
    while ($sw.ElapsedMilliseconds -lt $TimeoutMs) {
        if ($script:stream.DataAvailable) {
            $n = $script:stream.Read($script:scratch, 0, $script:scratch.Length)
            for ($i = 0; $i -lt $n; $i++) { $acc.Add($script:scratch[$i]) }
        }
        # NOTE: no Start-Sleep here on purpose. A 1-2 ms poll sleep adds up fast
        # (Windows timer granularity ~15 ms) and dominated the sample period
        # (~300 ms/sample -> ~100 ms/sample once removed). RPC responses are short.
        $f = $acc.IndexOf([byte]0x1A)
        if ($f -ge 0) {
            for ($j = $f + 1; $j -lt $acc.Count; $j++) {
                if ($acc[$j] -eq 0x1A) {
                    return [Text.Encoding]::ASCII.GetString($acc.GetRange($f + 1, $j - $f - 1).ToArray())
                }
            }
        }
    }
    throw "RPC timeout: $Cmd"
}

function Extract-Words {
    param([string]$Text)
    $w = New-Object System.Collections.Generic.List[string]
    foreach ($ln in ($Text -split "`r?`n")) {
        if ($ln -match '^\s*0x[0-9a-fA-F]{8}:(.*)$') {
            foreach ($tok in ($Matches[1] -split '\s+')) {
                if ($tok -match '^[0-9a-fA-F]{8}$') { $w.Add($tok) }
            }
        }
    }
    return , $w
}

function Get-FirstAddr {
    param([string]$Text)
    $m = [regex]::Match($Text, '^\s*0x([0-9a-fA-F]{8}):')
    if ($m.Success) { return [Convert]::ToInt32($m.Groups[1].Value, 16) }
    return $null
}

function Get-Block {
    param([int]$Addr, [int]$Count, [int]$Tries = 4)
    $lastErr = ''
    for ($t = 1; $t -le $Tries; $t++) {
        try {
            Drain-Rpc
            $txt = Rpc-Call ("mdw 0x{0:x8} {1}" -f $Addr, $Count)
            $w = Extract-Words $txt
            $fa = Get-FirstAddr $txt
            # BOTH checks matter: count alone does not catch a frame that belongs
            # to a different address but happens to have enough words.
            if ($w.Count -ge $Count -and $null -ne $fa -and $fa -eq $Addr) { return , $w }
            $lastErr = ("addr/count mismatch (asked 0x{0:x8}, got 0x{1} / {2}w)" -f $Addr, $(if ($null -ne $fa) { '{0:x8}' -f $fa } else { 'none' }), $w.Count)
        } catch { $lastErr = $_.Exception.Message }
        Start-Sleep -Milliseconds 60
        if ($t -eq 2) {
            # Reconnect only the TCP socket to openocd. NEVER relaunch openocd here:
            # repeated probe connect/disconnect churn is what wedges cheap CMSIS-DAP
            # probes into "CMD_INFO failed" (needs a physical USB replug).
            try { Close-Rpc } catch { }
            try { Connect-Rpc } catch { }
        }
    }
    throw ("read failed @0x{0:x8} x{1} after {2} tries : {3}" -f $Addr, $Count, $Tries, $lastErr)
}

function W2F { param([string]$h)
    $b = New-Object byte[] 4
    for ($i = 0; $i -lt 4; $i++) { $b[3 - $i] = [Convert]::ToByte($h.Substring($i * 2, 2), 16) }
    [BitConverter]::ToSingle($b, 0)
}
function W2I { param([string]$h) [Convert]::ToInt32($h, 16) }

# --------------------------------------------------------- connect + probe ---
Write-Host '[4/7] connecting TCL RPC 127.0.0.1:6666'
Connect-Rpc
$state = (Rpc-Call 'stm32f4x.cpu curstate') -replace '\s+', ' '
Write-Host "      target state: $state"
if ($state -notmatch 'running') {
    Write-Warning "target is NOT running (state=$state). This script never halts or resets; if you halted it elsewhere, resume it first."
}

# ------------------------------------------------------------ self test ------
Write-Host '[5/7] self test (address validity)'
$fail = 0

# (a) uwTick must advance roughly with wall clock -> proves live + correct addr
$t0 = W2I (Get-Block $WANT['uwTick'] 1)[0]
$sw = [Diagnostics.Stopwatch]::StartNew()
Start-Sleep -Milliseconds 1000
$t1 = W2I (Get-Block $WANT['uwTick'] 1)[0]
$sw.Stop()
$elapsed = $sw.ElapsedMilliseconds
$delta = $t1 - $t0
if ($delta -lt ($elapsed - 400) -or $delta -gt ($elapsed + 400)) {
    Write-Host ("      FAIL uwTick advanced {0} ms over {1} ms -> wrong address or firmware mismatch" -f $delta, $elapsed)
    $fail++
} else {
    Write-Host ("      OK   uwTick advanced {0} ms over {1} ms" -f $delta, $elapsed)
}

# (b) chassis_mode must be a valid enum
$st = Get-Block $WANT['Chassis_StatusData'] 10
$mode = W2I $st[0]
$names = @{ 0 = 'NULL'; 1 = 'SEP'; 2 = 'FOLLOW'; 3 = 'XTL'; 4 = 'Fp' }
if (-not $names.ContainsKey($mode)) {
    Write-Host ("      FAIL chassis_mode = {0} (not 0..4) -> wrong address" -f $mode); $fail++
} else {
    Write-Host ("      OK   chassis_mode = {0} ({1})" -f $mode, $names[$mode])
}

# (c) every wheel raw angle must be inside 0..8191 (structural check)
$angOk = $true
foreach ($mn in 'Motor_ChassisFontRightMotor', 'Motor_ChassisFontLeftMotor', 'Motor_ChassisBackLeftMotor', 'Motor_ChassisBackRightMotor') {
    $ang = W2F (Get-Block $WANT[$mn] 1)[0]
    if ($ang -lt -1 -or $ang -gt 8192) {
        Write-Host ("      FAIL {0}.encoder.angle = {1} (outside 0..8191)" -f $mn, $ang); $angOk = $false
    }
}
if ($angOk) { Write-Host '      OK   all 4 wheel raw angles in 0..8191' } else { $fail++ }

# (d) DM_KP / DM_KD must be sane floats (informational)
$kp = W2F (Get-Block $WANT['DM_KP'] 1)[0]
$kd = W2F (Get-Block $WANT['DM_KD'] 1)[0]
$sane = ($kp -gt 0 -and $kp -lt 1000 -and $kd -ge 0 -and $kd -lt 100)
Write-Host ("      {0} DM_KP={1} DM_KD={2}" -f $(if ($sane) { 'OK  ' } else { 'WARN' }), [Math]::Round($kp, 3), [Math]::Round($kd, 3))
if (-not $sane) { $fail++ }

function Close-Rpc {
    if ($script:cli) {
        try { Rpc-Call 'exit' | Out-Null } catch { }
        try { $script:cli.Close() } catch { }
        $script:cli = $null
    }
}

$script:weLaunchedOcd = $false
function Stop-Ocd {
    if ($NoLaunch) { return }
    if (-not $script:weLaunchedOcd) {
        # We reused an openocd that was already running (started by the user, by a
        # previous run, or by VarScope). Do NOT kill it - that would be surprising
        # and it would also cost another probe connect/disconnect cycle.
        Write-Host '      left the pre-existing openocd running (we did not start it)'
        return
    }
    try {
        if (-not $script:cli) { Connect-Rpc }
        try { Rpc-Call 'shutdown' | Out-Null } catch { }
    } catch { }
    Start-Sleep -Milliseconds 800
    $p = Get-Process openocd -ErrorAction SilentlyContinue
    if ($p) { $p | Stop-Process -Force; Start-Sleep -Milliseconds 400 }
    Write-Host '      openocd shut down, probe released'
}

if ($fail -gt 0) {
    Close-Rpc; Stop-Ocd
    throw "self test failed ($fail check(s)) - DO NOT trust any reading until this passes"
}

if ($SelfTest) {
    Close-Rpc; Stop-Ocd
    Write-Host '[6/7] -SelfTest: all checks passed, exiting without sampling'
    Write-Host '[7/7] done'
    return
}

# ------------------------------------------------------------- sampling ------
Write-Host ("[6/7] sampling {0} s -> {1}" -f $Seconds, $OutFile)

# Sampling strategy: MANY SMALL READS, not one big block.
# Measured cost of `mdw` over TCL RPC is ~5-10 ms fixed + ~3.1 ms per word, so
# reading a 150-word window costs ~440-500 ms (2 Hz). Reading only the 5 words we
# need per motor (21 ms each) plus a 10-word status read (32 ms) costs ~120 ms
# (8 Hz) - about 2.5x faster for the same information.
$statusAddr = $WANT['Chassis_StatusData']
$N_STAT     = 10    # chassis_mode + Vx/Vy/Wz + YawAngle/Rad + 4 wheel targets
$N_MOTOR    = 5     # encoder.angle(0) last_speed(1) speed(2) current(3) current_a(4)
$W_SPEED    = [int]($OFF_ENC_SPEED / 4)   # 2
$W_CURA     = 4
$W_ANGLE    = 0
Write-Host ("      per sample: 1 x {1}w status @0x{0:x8} + 4 x {2}w motors + uwTick + yaw" -f $statusAddr, $N_STAT, $N_MOTOR)

$header = 'uwTick,mode,Vx,Vy,Wz,YawAngleDeg,trFR,trFL,trBL,trBR,spFR,spFL,spBL,spBR,curAFR,curAFL,curABL,curABR,angFR,angFL,angBL,angBR,yawFdb'
Set-Content -LiteralPath $OutFile -Value $header -Encoding ascii

$motorKeys = 'Motor_ChassisFontRightMotor', 'Motor_ChassisFontLeftMotor', 'Motor_ChassisBackLeftMotor', 'Motor_ChassisBackRightMotor'
$script:csvBuf = New-Object System.Collections.Generic.List[string]
$tStart = Get-Date
$n = 0
$nBad = 0
while (((Get-Date) - $tStart).TotalSeconds -lt $Seconds) {
    try {
        $s = Get-Block $statusAddr $N_STAT
        $mv = W2I $s[0]
        # Sanity gate: chassis_mode is an enum 0..4. A desynced frame almost always
        # trips this (we once saw 0x2000F308 here). Drop the sample rather than write
        # garbage into the CSV - a bad row is worse than a missing one.
        if (-not $names.ContainsKey($mv)) {
            $nBad++
            Write-Warning ("dropped sample: chassis_mode={0} looks desynced" -f $mv)
            continue
        }
        $m = @()
        foreach ($mn in $motorKeys) { $m += , (Get-Block $WANT[$mn] $N_MOTOR) }   # comma keeps each block intact
        $row = @(
            (W2I (Get-Block $WANT['uwTick'] 1)[0]), $mv,
            (W2F $s[1]), (W2F $s[2]), (W2F $s[3]), (W2F $s[4]),
            (W2F $s[6]), (W2F $s[7]), (W2F $s[8]), (W2F $s[9])
        )
        foreach ($b in $m) { $row += (W2F $b[$W_SPEED]) }   # speed
        foreach ($b in $m) { $row += (W2F $b[$W_CURA]) }    # current_a
        foreach ($b in $m) { $row += (W2F $b[$W_ANGLE]) }   # raw angle
        $row += (W2F (Get-Block $WANT['gimbalyaw_fdb'] 1)[0])
        # Buffer rows and flush in batches: Add-Content costs ~9 ms per call
        # (open/append/close + AV scan) which is significant at these sample rates.
        $script:csvBuf.Add(($row | ForEach-Object { if ($_ -is [single] -or $_ -is [double]) { '{0:G8}' -f $_ } else { $_ } }) -join ',')
        $n++
        if ($script:csvBuf.Count -ge 20) {
            Add-Content -LiteralPath $OutFile -Encoding ascii -Value $script:csvBuf
            $script:csvBuf.Clear()
        }
        if ($n % 50 -eq 0) {
            # NOTE: print the mode from THIS sample, not a stale variable. An earlier
            # version printed the self-test mode and it looked like the robot never
            # left FOLLOW while the CSV clearly said XTL.
            Write-Host ("      n={0,4}  t={1,3}s  mode={2} ({3})  spFR={4:N1}  bad={5}" -f `
                $n, [int]((Get-Date) - $tStart).TotalSeconds, $mv, $names[$mv], (W2F $m[0][$W_SPEED]), $nBad)
        }
    } catch {
        Write-Warning $_.Exception.Message
        try { $script:cli.Close() } catch { }
        Start-Sleep -Milliseconds 300
        Connect-Rpc
    }
}

# flush whatever is still buffered
if ($script:csvBuf.Count -gt 0) {
    Add-Content -LiteralPath $OutFile -Encoding ascii -Value $script:csvBuf
    $script:csvBuf.Clear()
}

Close-Rpc
if (-not $KeepOpen) { Stop-Ocd }

Write-Host ("[7/7] done. samples={0}  file={1}" -f $n, $OutFile)
if ($KeepOpen) { Write-Host '      -KeepOpen: openocd still running (VarScope cannot connect until you kill it)' }
