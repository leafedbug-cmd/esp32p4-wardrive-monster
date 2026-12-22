param(
    [Parameter(Mandatory=$true)]
    [string]$Port
)

$ErrorActionPreference = "Stop"

Write-Host "=== Flashing dedicated 5 GHz Wi-Fi 6 c5_coprocessor to XIAO ESP32-C5 on $Port ===" -ForegroundColor Cyan
Write-Host "CRITICAL 5V SAFETY: Remove the HAT 5V isolation shunt (M2-N2) BEFORE plugging USB-C into the XIAO C5!" -ForegroundColor Yellow

. "G:\Active\github\esp-idf-v5.5.5\export.ps1" | Out-Null
Push-Location (Join-Path $PSScriptRoot "..\c5_coprocessor")
try {
    & idf.py -p $Port flash
    if ($LASTEXITCODE -ne 0) { throw "c5_coprocessor flash failed ($LASTEXITCODE)" }
} finally {
    Pop-Location
}
Write-Host "Done! Unplug XIAO USB-C before re-inserting the M2-N2 5V shunt." -ForegroundColor Green
