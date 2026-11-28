<#
.SYNOPSIS
    Talk to the TC264 debug UART: send keys, capture what comes back.

.DESCRIPTION
    Opens the port, optionally discards stale bytes, sends a string of keys
    (one char per firmware command, e.g. "[[[[" or "e"), then reads for
    -ReadMs milliseconds and prints everything, with \r removed.

    The firmware echoes nothing itself; keys are single ASCII characters and
    every handler prints its own line(s).

.EXAMPLE
    .\serial_ctl.ps1 -Port COM4 -Send "e" -ReadMs 1200
    .\serial_ctl.ps1 -Port COM4 -Send "[[[[[[[[[[" -ReadMs 600
    .\serial_ctl.ps1 -Port COM4 -ReadMs 800
#>
[CmdletBinding()]
param(
    [string]$Port = "COM4",
    [int]$Baud = 115200,
    [string]$Send = "",
    [int]$ReadMs = 1000,
    [int]$SettleMs = 120,
    [switch]$NoDiscard
)

$ErrorActionPreference = "Stop"

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud,
        [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.ReadTimeout = 30
$sp.WriteTimeout = 1000

try {
    $sp.Open()
    Start-Sleep -Milliseconds $SettleMs
    if (-not $NoDiscard) { $sp.DiscardInBuffer() }

    if ($Send -ne "") {
        $sp.Write($Send)
    }

    $sb = New-Object System.Text.StringBuilder
    $deadline = (Get-Date).AddMilliseconds($ReadMs)
    while ((Get-Date) -lt $deadline) {
        $n = $sp.BytesToRead
        if ($n -gt 0) {
            $buf = New-Object byte[] $n
            [void]$sp.Read($buf, 0, $n)
            [void]$sb.Append([System.Text.Encoding]::ASCII.GetString($buf))
        } else {
            Start-Sleep -Milliseconds 10
        }
    }
    $text = $sb.ToString() -replace "`r", ""
    Write-Output $text
}
finally {
    if ($sp.IsOpen) { $sp.Close() }
}
