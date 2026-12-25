#Requires -Version 5.1
<#
.SYNOPSIS
    First-time Windows setup for ISDC 2027 GCS:
    - Configures Windows Defender Firewall rules for MAVLink/Cam1/Cam2 UDP ports
    - Checks USB-UART drivers (CP210x / CH340 / FTDI / Native CDC) and guides installation
#>
[CmdletBinding()]
param(
    [switch]$Silent
)

$ErrorActionPreference = "Continue"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$ExePath = Join-Path $ScriptDir "isdc-gcs.exe"

Write-Host "=== ISDC 2027 Windows GCS Prerequisite Setup ===" -ForegroundColor Cyan

# Check Admin privilege for firewall changes
$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator
)

if (-not $isAdmin) {
    Write-Host "[WARN] Run PowerShell as Administrator to add Windows Firewall rules automatically." -ForegroundColor Yellow
} else {
    $rules = @(
        @{ Name = "ISDC 2027 GCS MAVLink UDP 14550"; Port = "14550"; Proto = "UDP" },
        @{ Name = "ISDC 2027 GCS MAVLink UDP 14551"; Port = "14551"; Proto = "UDP" },
        @{ Name = "ISDC 2027 GCS Cam1 UDP 5600";      Port = "5600";  Proto = "UDP" },
        @{ Name = "ISDC 2027 GCS Cam2 UDP 5601";      Port = "5601";  Proto = "UDP" }
    )
    foreach ($r in $rules) {
        $existing = Get-NetFirewallRule -DisplayName $r.Name -ErrorAction SilentlyContinue
        if ($existing) {
            Write-Host "[OK] Firewall rule exists: $($r.Name)" -ForegroundColor Green
        } else {
            New-NetFirewallRule -DisplayName $r.Name -Direction Inbound -Action Allow `
                -Protocol $r.Proto -LocalPort $r.Port -Profile Any -ErrorAction SilentlyContinue | Out-Null
            Write-Host "[ADDED] Firewall rule: $($r.Name)" -ForegroundColor Green
        }
    }
    if (Test-Path $ExePath) {
        $appRule = "ISDC 2027 GCS Executable"
        if (-not (Get-NetFirewallRule -DisplayName $appRule -ErrorAction SilentlyContinue)) {
            New-NetFirewallRule -DisplayName $appRule -Direction Inbound -Action Allow `
                -Program $ExePath -Profile Any -ErrorAction SilentlyContinue | Out-Null
            Write-Host "[ADDED] Program firewall rule: $ExePath" -ForegroundColor Green
        }
    }
}

Write-Host "`n--- Checking USB Serial / Telemetry Adapter Drivers ---" -ForegroundColor Cyan
$pnp = Get-PnpDevice -Class Ports -ErrorAction SilentlyContinue
if ($pnp) {
    foreach ($dev in $pnp) {
        $statusColor = if ($dev.Status -eq "OK") { "Green" } else { "Yellow" }
        Write-Host ("  [{0}] {1}" -f $dev.Status, $dev.FriendlyName) -ForegroundColor $statusColor
    }
} else {
    Write-Host "  (No active COM ports attached right now)" -ForegroundColor Gray
}

Write-Host "`nDriver Reference (if COM port shows yellow triangle in Device Manager):" -ForegroundColor White
Write-Host "  - SiK 433/915 MHz / ESP32 (CP2102/CP210x): https://www.silabs.com/developers/usb-to-uart-bridge-vcp-drivers"
Write-Host "  - CH340 / CH341 USB-UART clones:           https://www.wch-ic.com/downloads/CH341SER_EXE.html"
Write-Host "  - Pixhawk native USB-C & FTDI:             Built into Windows 10/11 via Windows Update"

if (-not $Silent) {
    Read-Host "`nPress Enter to exit"
}
