#Requires -Version 5.1
<#
.SYNOPSIS
    Check GitHub Releases for a newer ISDC 2027 Windows GCS bundle and update safely
    while preserving user recordings, map caches, CSV logs, and parameter backups.
#>
[CmdletBinding()]
param(
    [string]$Repo = "VedantP-Patel/isdc_2027",
    [switch]$Apply
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$VersionFile = Join-Path $ScriptDir "VERSION"
$CurrentVer = if (Test-Path $VersionFile) { (Get-Content $VersionFile -Raw).Trim() } else { "0.0.0" }

Write-Host "Current installed version: v$CurrentVer" -ForegroundColor Cyan
$ApiUrl = "https://api.github.com/repos/$Repo/releases/latest"
$Headers = @{ "User-Agent" = "ISDC-2027-GCS-Updater" }
$Release = Invoke-RestMethod -Uri $ApiUrl -Headers $Headers
$LatestTag = $Release.tag_name.TrimStart("v")

Write-Host "Latest GitHub release:     v$LatestTag ($($Release.html_url))" -ForegroundColor Cyan

if ([version]$LatestTag -le [version]$CurrentVer) {
    Write-Host "[OK] You are already on the latest release (v$CurrentVer)." -ForegroundColor Green
    exit 0
}

Write-Host "[UPDATE AVAILABLE] v$CurrentVer -> v$LatestTag" -ForegroundColor Yellow
if (-not $Apply) {
    Write-Host "Run with -Apply to download and update binaries (preserves isdc_recordings/ and isdc_map_cache/)."
    exit 0
}

$Asset = $Release.assets | Where-Object { $_.name -like "*gcs-windows-x64.zip" } | Select-Object -First 1
if (-not $Asset) {
    throw "No Windows x64 GCS asset found in release v$LatestTag"
}

$TmpZip = Join-Path $env:TEMP $Asset.name
$TmpDir = Join-Path $env:TEMP ("isdc_update_" + $LatestTag)
if (Test-Path $TmpDir) { Remove-Item $TmpDir -Recurse -Force }

Write-Host "Downloading $($Asset.name)..." -ForegroundColor Cyan
Invoke-WebRequest -Uri $Asset.browser_download_url -OutFile $TmpZip -Headers $Headers

Write-Host "Extracting to staging directory..." -ForegroundColor Cyan
Expand-Archive -Path $TmpZip -DestinationPath $TmpDir -Force
$PayloadRoot = Get-ChildItem $TmpDir | Select-Object -First 1
$SourceDir = if ($PayloadRoot -and $PayloadRoot.PSIsContainer) { $PayloadRoot.FullName } else { $TmpDir }

$PreserveNames = @("isdc_recordings", "isdc_map_cache", ".env")
Get-ChildItem -Path $SourceDir -Force | ForEach-Object {
    if ($PreserveNames -contains $_.Name) { return }
    $Dest = Join-Path $ScriptDir $_.Name
    if ($_.PSIsContainer) {
        Copy-Item -Path $_.FullName -Destination $Dest -Recurse -Force
    } else {
        Copy-Item -Path $_.FullName -Destination $Dest -Force
    }
}

Remove-Item $TmpZip -Force -ErrorAction SilentlyContinue
Remove-Item $TmpDir -Recurse -Force -ErrorAction SilentlyContinue
Write-Host "[OK] Updated safely to v$LatestTag. User recordings & map cache preserved." -ForegroundColor Green
