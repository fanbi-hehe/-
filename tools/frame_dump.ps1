<#
.SYNOPSIS
    Receive one complete 188x120 grayscale frame from the TC264 debug UART.

.DESCRIPTION
    The firmware command '4' (IDLE only) captures the current camera frame and
    sends:
        FRAME <w> <h> <tick>\r\n
        <w*h raw bytes>
        \r\nSUM <8 hex digits>\r\nEND\r\n
    This script sends '4', reads exactly w*h bytes, verifies the checksum and
    writes both a .pgm (exact grayscale) and a .bmp (easy to view on Windows).

.EXAMPLE
    .\frame_dump.ps1 -Port COM5
    .\frame_dump.ps1 -Port COM5 -OutDir .\frames -TimeoutSec 30
#>
[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [string]$Port,
    [int]$Baud = 115200,
    [string]$OutDir = ".",
    [int]$TimeoutSec = 20
)

$ErrorActionPreference = "Stop"

function Read-ByteOrTimeout {
    param([System.IO.Ports.SerialPort]$Sp)
    try { return $Sp.ReadByte() } catch [System.TimeoutException] { return -1 }
}

$sp = New-Object System.IO.Ports.SerialPort($Port, $Baud,
        [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
$sp.ReadTimeout = 1000
$sp.WriteTimeout = 1000

try {
    $sp.Open()
    Start-Sleep -Milliseconds 150
    $sp.DiscardInBuffer()

    Write-Host "sending '4' (IDLE only), waiting for FRAME header..."
    $sp.Write("4")

    # ---- header -------------------------------------------------------
    $headerText = ""
    $deadline = (Get-Date).AddSeconds($TimeoutSec)
    $match = $null
    while ((Get-Date) -lt $deadline) {
        $b = Read-ByteOrTimeout -Sp $sp
        if ($b -lt 0) { continue }
        $headerText += [char]$b
        if ($headerText.Length -gt 4096) {
            $headerText = $headerText.Substring($headerText.Length - 4096)
        }
        $match = [regex]::Match($headerText, 'FRAME (\d+) (\d+) (\d+)\r\n')
        if ($match.Success) { break }
    }
    if (-not $match -or -not $match.Success) {
        throw "no FRAME header within $TimeoutSec s (is the car in IDLE?)"
    }

    $w = [int]$match.Groups[1].Value
    $h = [int]$match.Groups[2].Value
    $tick = $match.Groups[3].Value
    $count = $w * $h
    Write-Host ("frame {0}x{1}, tick {2}, {3} bytes" -f $w, $h, $tick, $count)

    # ---- pixel data ---------------------------------------------------
    $data = New-Object byte[] $count
    $offset = 0
    $deadline = (Get-Date).AddSeconds($TimeoutSec)
    while ($offset -lt $count) {
        if ((Get-Date) -gt $deadline) { throw "pixel data timeout at $offset/$count" }
        try {
            $read = $sp.Read($data, $offset, [Math]::Min(4096, $count - $offset))
        } catch [System.TimeoutException] {
            continue
        }
        if ($read -le 0) { continue }
        $offset += $read
    }

    # ---- checksum / trailer ------------------------------------------
    $tail = ""
    $deadline = (Get-Date).AddSeconds(5)
    while ((Get-Date) -lt $deadline -and $tail -notmatch "END") {
        $b = Read-ByteOrTimeout -Sp $sp
        if ($b -ge 0) { $tail += [char]$b }
    }
    $sumMatch = [regex]::Match($tail, 'SUM ([0-9A-Fa-f]{8})')
    if (-not $sumMatch.Success) { throw "no SUM trailer: '$tail'" }

    $sum = 0
    foreach ($v in $data) { $sum = ($sum + [int]$v) -band 0xFFFFFFFF }
    $expected = [Convert]::ToUInt32($sumMatch.Groups[1].Value, 16)
    if ($sum -ne $expected) {
        throw ("checksum mismatch: got {0:X8}, expected {1:X8} (retry or lower baud)" -f $sum, $expected)
    }

    # ---- save ---------------------------------------------------------
    if (-not (Test-Path -LiteralPath $OutDir)) {
        New-Item -ItemType Directory -Path $OutDir | Out-Null
    }
    $base = Join-Path $OutDir ("frame_{0}" -f $tick)

    $pgmHeader = [Text.Encoding]::ASCII.GetBytes("P5`n$w $h`n255`n")
    $pgm = New-Object byte[] ($pgmHeader.Length + $data.Length)
    [Array]::Copy($pgmHeader, 0, $pgm, 0, $pgmHeader.Length)
    [Array]::Copy($data, 0, $pgm, $pgmHeader.Length, $data.Length)
    [IO.File]::WriteAllBytes("$base.pgm", $pgm)

    $rowSize = [int]([Math]::Floor((($w * 3) + 3) / 4) * 4)
    $fs = [IO.File]::Create("$base.bmp")
    $bw = New-Object IO.BinaryWriter($fs)
    try {
        $bw.Write([byte][char]'B'); $bw.Write([byte][char]'M')
        $bw.Write([int](54 + $rowSize * $h))
        $bw.Write([int]0)
        $bw.Write([int]54)
        $bw.Write([int]40)
        $bw.Write([int]$w)
        $bw.Write([int]$h)
        $bw.Write([int16]1)
        $bw.Write([int16]24)
        $bw.Write([int]0)
        $bw.Write([int]($rowSize * $h))
        $bw.Write([int]2835); $bw.Write([int]2835)
        $bw.Write([int]0); $bw.Write([int]0)

        $row = New-Object byte[] $rowSize
        for ($y = $h - 1; $y -ge 0; $y--) {
            [Array]::Clear($row, 0, $rowSize)
            $src = $y * $w
            for ($x = 0; $x -lt $w; $x++) {
                $v = $data[$src + $x]
                $i3 = $x * 3
                $row[$i3] = $v
                $row[$i3 + 1] = $v
                $row[$i3 + 2] = $v
            }
            $bw.Write($row, 0, $rowSize)
        }
    } finally {
        $bw.Close()
    }

    Write-Host ("OK  sum={0:X8}  {1}.pgm  {2}.bmp" -f $sum, $base, $base)
}
finally {
    if ($sp.IsOpen) { $sp.Close() }
}
