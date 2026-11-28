<#
.SYNOPSIS
    Guarded one-lap runner for the TC264 car.

.DESCRIPTION
    Reads the firmware's own scanline table (key 'v') and only launches (key 'r')
    when the lookahead rows actually see a valid track. Then runs for -Seconds,
    stops (key 's'), prints the state and optionally dumps the 512-entry CSV (key 'Z').

.EXAMPLE
    .\run_guard.ps1 -Port COM4 -Seconds 6
    .\run_guard.ps1 -Port COM4 -Seconds 6 -CsvDir .\data\lap1
#>
[CmdletBinding()]
param(
    [string]$Port = "COM4",
    [int]$Seconds = 6,
    [string]$CsvDir = "",
    [switch]$SkipGuard
)

$ErrorActionPreference = "Stop"
$ctl = Join-Path $PSScriptRoot "serial_ctl.ps1"

function Tx([string]$keys, [int]$ms) {
    return (powershell.exe -NoProfile -ExecutionPolicy Bypass -File $ctl -Port $Port -Send $keys -ReadMs $ms)
}

$v = Tx "v" 1000
Write-Output "--- scanline (v) ---"
Write-Output $v

$ok = $true
foreach ($row in 45, 60) {
    $m = [regex]::Match($v, "y=\s*$row\s+l=\s*(\d+)\s+r=\s*(\d+)\s+mid=\s*(-?\d+)\s+midF=\s*(-?\d+)\s+v=(\d+)")
    if (-not $m.Success) {
        Write-Output "row $row : NOT FOUND"
        $ok = $false
        continue
    }
    Write-Output ("row {0}: l={1} r={2} valid={3}" -f $row, $m.Groups[1].Value, $m.Groups[2].Value, $m.Groups[5].Value)
    if ($m.Groups[5].Value -ne "1") { $ok = $false }
}

if (-not $ok -and -not $SkipGuard) {
    Write-Output "=== GUARD BLOCKED: lookahead rows are not valid, not launching ==="
    exit 2
}

$st = Tx "p" 900
Write-Output "--- state ---"
Write-Output $st

$devStart = $null
$m = [regex]::Match($st, "V542 dev=(-?\d+)")
if ($m.Success) { $devStart = [int]$m.Groups[1].Value }
if ($null -ne $devStart) {
    Write-Output ("start dev = {0}" -f $devStart)
    if ([Math]::Abs($devStart) -gt 25 -and -not $SkipGuard) {
        Write-Output "=== GUARD BLOCKED: car is not lined up (|dev| > 25), reposition it ==="
        exit 4
    }
}

Write-Output "--- launching ---"
$r = Tx "r" 1200
Write-Output $r
if ($r -match "rejected") {
    Write-Output "=== RUN REJECTED ==="
    exit 3
}

Start-Sleep -Seconds $Seconds

Write-Output "--- stopping ---"
Write-Output (Tx "s" 800)
Write-Output "--- state after ---"
Write-Output (Tx "p" 900)

if ($CsvDir -ne "") {
    if (-not (Test-Path -LiteralPath $CsvDir)) { New-Item -ItemType Directory -Path $CsvDir | Out-Null }
    Write-Output "--- dumping CSV (Z) ---"
    $csv = Tx "Z" 7000
    $out = Join-Path $CsvDir "telemetry.csv"
    $csv | Out-File -LiteralPath $out -Encoding ascii
    Write-Output ("saved {0} ({1} lines)" -f $out, ($csv -split "`n").Count)
}
