param(
    [Parameter(Mandatory=$true)]
    [string]$Port
)

$ErrorActionPreference = "Stop"

Write-Host "=== Flashing 5 GHz + dual-band ESP-NOW hub c5_coprocessor to XIAO ESP32-C5 on $Port ===" -ForegroundColor Cyan
Write-Host "CRITICAL 5V SAFETY: Remove the HAT 5V isolation shunt (M2-N2) BEFORE plugging USB-C into the XIAO C5!" -ForegroundColor Yellow

$c5Dir = (Join-Path $PSScriptRoot "..\c5_coprocessor")
& cmd /c "cd /d `"$c5Dir`" && call C:\Users\atruett\esp\esp-idf\export.bat && idf.py -p $Port flash"
if ($LASTEXITCODE -ne 0) { throw "c5_coprocessor flash failed ($LASTEXITCODE)" }
Write-Host "Done! Unplug XIAO USB-C before re-inserting the M2-N2 5V shunt." -ForegroundColor Green
