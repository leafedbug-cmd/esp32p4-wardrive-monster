param(
    [string]$Uf2Path = (Join-Path $PSScriptRoot "nrf52840_ble.uf2"),
    [int]$TimeoutSeconds = 12
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $Uf2Path)) {
    throw "UF2 image not found: $Uf2Path. Build first with PlatformIO."
}

function Find-Uf2Drive {
    foreach ($vol in (Get-Volume | Where-Object { $_.DriveLetter })) {
        $info = "$($vol.DriveLetter):\INFO_UF2.TXT"
        if (Test-Path $info) {
            $txt = Get-Content $info -Raw -ErrorAction SilentlyContinue
            if ($txt -match "nRF52840|NICENANO|Feather") {
                return "$($vol.DriveLetter):"
            }
        }
    }
    return $null
}

function Find-NrfComPort {
    $ports = Get-CimInstance Win32_PnPEntity -Filter "Present='True' AND PNPClass='Ports'" -ErrorAction SilentlyContinue
    foreach ($p in $ports) {
        if ($p.DeviceID -match "VID_239A" -and $p.Name -match "\((COM\d+)\)") {
            return $Matches[1]
        }
    }
    return $null
}

$drive = Find-Uf2Drive
if (-not $drive) {
    $com = Find-NrfComPort
    if (-not $com) {
        throw "No UF2 drive and no VID_239A nRF52840 COM port found."
    }
    Write-Host "Triggering software UF2 reset on $com..."
    $sp = New-Object System.IO.Ports.SerialPort($com, 115200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
    $sp.DtrEnable = $true
    $sp.ReadTimeout = 500
    $sp.WriteTimeout = 500
    $sp.Open()
    $sp.Write("UF2`r`n")
    Start-Sleep -Milliseconds 150
    $sp.Close()
    $sp.Dispose()

    $deadline = (Get-Date).AddSeconds(3)
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 250
        $drive = Find-Uf2Drive
        if ($drive) { break }
    }

    if (-not $drive) {
        Write-Host "UF2 command did not mount drive; trying 1200-baud DTR touch on $com..."
        try {
            $sp2 = New-Object System.IO.Ports.SerialPort($com, 1200, [System.IO.Ports.Parity]::None, 8, [System.IO.Ports.StopBits]::One)
            $sp2.DtrEnable = $true
            $sp2.Open()
            Start-Sleep -Milliseconds 120
            $sp2.DtrEnable = $false
            Start-Sleep -Milliseconds 120
            $sp2.Close()
            $sp2.Dispose()
        } catch {
            # Setting 1200 baud may reset the USB CDC device mid-Open, which is expected.
        }
        Start-Sleep -Milliseconds 1200

        $deadline2 = (Get-Date).AddSeconds(3)
        while ((Get-Date) -lt $deadline2) {
            Start-Sleep -Milliseconds 250
            $drive = Find-Uf2Drive
            if ($drive) { break }
        }
    }

    if (-not $drive) {
        $dfuCom = $null
        $ports = Get-CimInstance Win32_PnPEntity -Filter "Present='True' AND PNPClass='Ports'" -ErrorAction SilentlyContinue
        foreach ($p in $ports) {
            if ($p.DeviceID -match "VID_239A" -and $p.Name -match "\((COM\d+)\)") {
                $dfuCom = $Matches[1]
                break
            }
        }
        $zipPath = Join-Path $PSScriptRoot ".pio\build\promicro_nrf52840\firmware.zip"
        $nrfUtil = "C:\Users\austin\.platformio\packages\tool-adafruit-nrfutil\adafruit-nrfutil.py"
        if ($dfuCom -and (Test-Path $zipPath) -and (Test-Path $nrfUtil)) {
            Write-Host "Falling back to serial DFU on $dfuCom with $zipPath..."
            & python $nrfUtil dfu serial -pkg $zipPath -p $dfuCom -b 115200 --singlebank
            if ($LASTEXITCODE -ne 0) {
                throw "Serial DFU fallback failed on $dfuCom."
            }
            Write-Host "Flashed via serial DFU cleanly."
            exit 0
        }
        throw "Timed out waiting for NICENANO UF2 drive after sending UF2 / 1200-baud touch."
    }
}

$dest = Join-Path "$drive\" (Split-Path $Uf2Path -Leaf)
Write-Host "Bootloader info ($drive):"
Get-Content "$drive\INFO_UF2.TXT" | ForEach-Object { Write-Host "  $_" }
Write-Host "Flashing $Uf2Path -> $dest"
Copy-Item -Path $Uf2Path -Destination $dest -Force
Write-Host "Flashed UF2 image cleanly."
