<#
.SYNOPSIS
    Capture a burst of raw frames while the car is pushed by hand.

.DESCRIPTION
    Calls frame_dump.ps1 -Count times with a short gap, so one slow manual pass
    through an element (roundabout, cross) yields a sequence of frames along the
    path. Each frame is ~2 s of UART time, so Count=8 is roughly 20 s.

    The car must be in IDLE; key '4' is refused otherwise and the call times out.

.EXAMPLE
    .\burst_frame.ps1 -Port COM4 -OutDir .\data\20261128_环岛 -Count 8
#>
[CmdletBinding()]
param(
    [string]$Port = "COM4",
    [string]$OutDir = ".",
    [int]$Count = 8,
    [int]$GapMs = 400
)

$ErrorActionPreference = "Continue"
$dump = Join-Path $PSScriptRoot "frame_dump.ps1"

if (-not (Test-Path -LiteralPath $OutDir)) {
    New-Item -ItemType Directory -Path $OutDir | Out-Null
}

for ($i = 1; $i -le $Count; $i++) {
    Write-Output ("=== {0}/{1} ===" -f $i, $Count)
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File $dump -Port $Port -OutDir $OutDir -TimeoutSec 20
    if ($LASTEXITCODE -ne 0) {
        Write-Output "  (dump failed, stopping)"
        break
    }
    if ($i -lt $Count) { Start-Sleep -Milliseconds $GapMs }
}

Write-Output "=== done ==="
Get-ChildItem -LiteralPath $OutDir -Filter *.pgm | Select-Object Name, Length
