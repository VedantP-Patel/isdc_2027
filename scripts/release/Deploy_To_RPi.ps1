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
if (-not $localPkg) {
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
tar -C "`$SRC" --exclude='evidence_out' --exclude='.venv' --exclude='ros2_ws/build' --exclude='ros2_ws/install' --exclude='ros2_ws/log' -cf - . | tar -C ~/isdc_2027 -xf -
rm -rf /tmp/isdc_stage $remotePkg
cd ~/isdc_2027 && chmod +x *.sh scripts/*.sh && ./setup_companion.sh$gadgetFlag
"@

Write-Host "[SSH] Installing & restarting isdc-companion.service..." -ForegroundColor Cyan
ssh -t -o ConnectTimeout=10 "${User}@${targetIp}" $remoteCmd
if ($cleanupTmp) { Remove-Item $localPkg -Force -ErrorAction SilentlyContinue }
Write-Host "[OK] Deployed Raspberry Pi Companion cleanly to $User@$targetIp." -ForegroundColor Green
