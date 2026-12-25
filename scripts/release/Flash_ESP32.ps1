#Requires -Version 5.1
<#
.SYNOPSIS
    Flash pre-built ISDC 2027 ESP32 / ESP32-S3 LoRa Kill TX, Kill RX, or RF Scanner firmware (.bin) via esptool.
#>
[CmdletBinding()]
param(
    [ValidateSet("esp32-kill-tx", "esp32-kill-rx", "esp32-rf-scanner")]
    [string]$Role = "esp32-kill-tx",
    [ValidateSet("esp32dev", "esp32s3")]
    [string]$Chip = "esp32s3",
    [Parameter(Mandatory = $true)]
    [string]$Port
)

$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$MergedBin = Join-Path $Here "$Role-$Chip-merged.bin"
$AppBin = Join-Path $Here "$Role-$Chip-firmware.bin"
$TargetChip = if ($Chip -eq "esp32s3") { "esp32s3" } else { "esp32" }

if (-not (Get-Command python -ErrorAction SilentlyContinue)) {
    throw "Python 3.10+ required. Install Python or run Install_Optional_Python_Tools.bat first."
}

$esptoolOk = $false
try { python -m esptool version | Out-Null; $esptoolOk = $true } catch { $esptoolOk = $false }
if (-not $esptoolOk) {
    Write-Host "Installing esptool via pip..." -ForegroundColor Yellow
    python -m pip install --upgrade esptool
}

if (Test-Path $MergedBin) {
    Write-Host "Flashing merged image $MergedBin to $Port ($TargetChip)..." -ForegroundColor Cyan
    python -m esptool --chip $TargetChip --port $Port --baud 460800 write_flash -z 0x0 $MergedBin
} elseif (Test-Path $AppBin) {
    $BootBin = Join-Path $Here "$Role-$Chip-bootloader.bin"
    $PartBin = Join-Path $Here "$Role-$Chip-partitions.bin"
    if ((Test-Path $BootBin) -and (Test-Path $PartBin)) {
        $BootOffset = if ($Chip -eq "esp32s3") { "0x0" } else { "0x1000" }
        python -m esptool --chip $TargetChip --port $Port --baud 460800 write_flash -z `
            $BootOffset $BootBin 0x8000 $PartBin 0x10000 $AppBin
    } else {
        python -m esptool --chip $TargetChip --port $Port --baud 460800 write_flash -z 0x10000 $AppBin
    }
} else {
    throw "Firmware image not found for $Role ($Chip) in $Here"
}

Write-Host "[OK] Flashed $Role ($Chip) cleanly on $Port." -ForegroundColor Green
