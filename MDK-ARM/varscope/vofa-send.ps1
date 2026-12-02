param(
    [string] $PortName = 'COM33',
    [int] $Baud = 115200,
    [Parameter(Mandatory=$true)][string] $Command
)
# Send one VOFA tuning command to the firmware over the wireless serial.
# Wire format expected by vofa_set_sram_data(): "<2-char ID>=<value>\n"
# Examples:
#   .\vofa-send.ps1 -Command 'YM=150'   # Yaw angle-loop sum_max
#   .\vofa-send.ps1 -Command 'YM=0'     # disable the integral (pure P)
#   .\vofa-send.ps1 -Command 'YI=0.005' # Yaw angle-loop ki
# ASCII only on purpose (repo convention: cmd/PowerShell codepage safety).
$ErrorActionPreference = 'Stop'
$sp = New-Object System.IO.Ports.SerialPort $PortName, $Baud, 'None', 8, 'One'
try {
    $sp.Open()
    Start-Sleep -Milliseconds 150
    $sp.DiscardInBuffer()
    $bytes = [System.Text.Encoding]::ASCII.GetBytes($Command + "`n")
    $sp.Write($bytes, 0, $bytes.Length)
    Start-Sleep -Milliseconds 300
    Write-Output ("sent: [" + $Command + "] -> " + $PortName)
}
finally {
    # NOTE: System.IO.Ports.SerialPort has no Flush() in .NET Framework;
    # the stream flush happens inside Write()/Close(). Always close in finally.
    if ($sp.IsOpen) { $sp.Close() }
    $sp.Dispose()
}
