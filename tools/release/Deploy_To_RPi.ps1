#Requires -Version 5.1
<#
.SYNOPSIS
    1-click Windows deployer for the ISDC 2027 Raspberry Pi Companion release bundle.
    Auto-discovers the RPi on Wi-Fi, hotspot, Ethernet, or USB-C OTG (10.55.0.1),
    uploads the latest rpi-companion.tar.gz from GitHub Releases (or a local tarball),
    preserves evidence_out/, .venv/, and /etc/isdc/companion.env, and runs setup_companion.sh.
#>
[CmdletBinding()]
param(
    [string]$RpiHost = "",
    [string]$User = "pi",
    [string]$Repo = "VedantP-Patel/isdc_2027",
    [string]$TarballPath = "",
    [switch]$LocalSync,
    [string]$RepoRoot = "",
    [switch]$UsbGadget
)

$ErrorActionPreference = "Stop"

function Resolve-RpiHost {
    param([string]$Explicit)
    if ($Explicit) { return $Explicit }
    $candidates = New-Object System.Collections.Generic.List[string]
    $cacheJson = Join-Path $env:USERPROFILE ".isdc_rpi5_display.json"
    if (Test-Path $cacheJson) {
        try {
            $j = Get-Content $cacheJson -Raw | ConvertFrom-Json
            if ($j.host_ip) { $candidates.Add($j.host_ip) }
        } catch {}
    }
    $candidates.Add("raspberrypi.local")
    $candidates.Add("rpi5.local")
    $candidates.Add("10.55.0.1")
    $candidates.Add("10.64.150.97")
    $candidates.Add("10.93.15.97")
    foreach ($c in $candidates | Select-Object -Unique) {
        try {
            $tcp = New-Object System.Net.Sockets.TcpClient
            $iar = $tcp.BeginConnect($c, 22, $null, $null)
            if ($iar.AsyncWaitHandle.WaitOne(700, $false) -and $tcp.Connected) {
                $tcp.Close()
                return $c
            }
            $tcp.Close()
        } catch {}
    }
    throw "Could not find Raspberry Pi SSH:22 automatically. Pass -RpiHost <ip> (e.g. -RpiHost 10.55.0.1)."
}

$targetIp = Resolve-RpiHost -Explicit $RpiHost
Write-Host "[RPi] Target host: $User@$targetIp" -ForegroundColor Cyan

$localPkg = $TarballPath
$cleanupTmp = $false
if ($LocalSync) {
    $srcRoot = if ($RepoRoot) { $RepoRoot } else { Split-Path -Parent (Split-Path -Parent $PSScriptRoot) }
    $stageDir = Join-Path $env:TEMP "isdc_rpi_local_stage"
    if (Test-Path $stageDir) { Remove-Item $stageDir -Recurse -Force }
    New-Item -ItemType Directory -Path "$stageDir\rpi_companion", "$stageDir\pixhawk\scripts" -Force | Out-Null
    Copy-Item "$srcRoot\VERSION" "$stageDir\" -Force
    Copy-Item "$srcRoot\rpi_companion\CMakeLists.txt" "$stageDir\rpi_companion\CMakeLists.txt" -Force
    Copy-Item "$srcRoot\rpi_companion\src" "$stageDir\rpi_companion\src" -Recurse -Force
    if (Test-Path "$srcRoot\rpi_companion\tests") {
        Copy-Item "$srcRoot\rpi_companion\tests" "$stageDir\rpi_companion\tests" -Recurse -Force
    }
    foreach ($f in @("isdc_companion_entry.sh", "install_autostart.sh", "setup_companion.sh")) {
        Copy-Item "$srcRoot\rpi_companion\$f" "$stageDir\rpi_companion\$f" -Force
    }
    Copy-Item "$srcRoot\pixhawk\ardupilot_6c_mini.param" "$stageDir\pixhawk\" -Force
    if (Test-Path "$srcRoot\pixhawk\scripts\rpi_atmo_bridge.lua") {
        Copy-Item "$srcRoot\pixhawk\scripts\rpi_atmo_bridge.lua" "$stageDir\pixhawk\scripts\" -Force
    }
    $localPkg = Join-Path $env:TEMP "isdc-rpi-minimal.tar.gz"
    tar -C $stageDir -czf $localPkg .
    Remove-Item $stageDir -Recurse -Force -ErrorAction SilentlyContinue
    $cleanupTmp = $true
} elseif (-not $localPkg) {
    $headers = @{ "User-Agent" = "ISDC-2027-RPi-Deployer" }
    $rel = Invoke-RestMethod -Uri "https://api.github.com/repos/$Repo/releases/latest" -Headers $headers
    $asset = $rel.assets | Where-Object { $_.name -like "*rpi-companion.tar.gz" } | Select-Object -First 1
    if (-not $asset) { throw "No rpi-companion.tar.gz found in release $($rel.tag_name)" }
    $localPkg = Join-Path $env:TEMP $asset.name
    $cleanupTmp = $true
    Write-Host "[DL] Downloading $($asset.name)..." -ForegroundColor Cyan
    Invoke-WebRequest -Uri $asset.browser_download_url -OutFile $localPkg -Headers $headers
}

if (-not (Test-Path $localPkg)) { throw "Tarball not found: $localPkg" }
$remotePkg = "/tmp/isdc_rpi_companion_deploy.tar.gz"
Write-Host "[SCP] Uploading $localPkg -> $User@${targetIp}:$remotePkg..." -ForegroundColor Cyan
scp -o ConnectTimeout=8 "$localPkg" "${User}@${targetIp}:${remotePkg}"

$gadgetFlag = if ($UsbGadget) { " --usb-gadget" } else { "" }
$remoteCmd = @"
set -e
mkdir -p ~/isdc_2027 /tmp/isdc_stage
rm -rf /tmp/isdc_stage/*
tar -xzf $remotePkg -C /tmp/isdc_stage
SRC=`$(find /tmp/isdc_stage -mindepth 1 -maxdepth 1 -type d | head -n 1)
[ -n "`$SRC" ] || SRC=/tmp/isdc_stage
tar -C "`$SRC" --exclude='evidence_out' --exclude='.venv' --exclude='ros2_ws' --exclude='docs' --exclude='gcs' --exclude='firmware' --exclude='wheels' --exclude='CHANGELOG.md' --exclude='README.md' --exclude='Makefile' --exclude='requirements.txt' --exclude='flash_esp32.sh' --exclude='check_for_updates.sh' --exclude='deploy_to_rpi.sh' --exclude='test_sx1278.py' --exclude='__pycache__' --exclude='*.pyc' -cf - . | tar -C ~/isdc_2027 -xf -
rm -rf /tmp/isdc_stage $remotePkg
cd ~/isdc_2027 && chmod +x rpi_companion/*.sh && ./rpi_companion/setup_companion.sh$gadgetFlag
"@

Write-Host "[SSH] Installing & restarting isdc-companion.service..." -ForegroundColor Cyan
ssh -t -o ConnectTimeout=10 "${User}@${targetIp}" $remoteCmd
if ($cleanupTmp) { Remove-Item $localPkg -Force -ErrorAction SilentlyContinue }
Write-Host "[OK] Deployed Raspberry Pi Companion cleanly to $User@$targetIp." -ForegroundColor Green
