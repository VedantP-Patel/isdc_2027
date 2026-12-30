#Requires -Version 5.1
<#
.SYNOPSIS
    Copies all log files from the Raspberry Pi (evidence_out/Logs, evidence_out/Telemetry,
    and isdc-companion systemd journal) into ./rpi_logs/ in the repository root.
#>
[CmdletBinding()]
param(
    [string]$RpiHost = "",
    [string]$User = "pi",
    [string]$OutDir = "",
    [switch]$All
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
if (-not $OutDir) { $OutDir = Join-Path $RepoRoot "rpi_logs" }

$gitignore = Join-Path $RepoRoot ".gitignore"
if (Test-Path $gitignore) {
    $lines = Get-Content $gitignore
    if ($lines -notcontains "rpi_logs/" -and $lines -notcontains "rpi_logs") {
        Add-Content -Path $gitignore -Value "`nrpi_logs/"
    }
}

if (-not $RpiHost) {
    $candidates = New-Object System.Collections.Generic.List[string]
    $cacheJson = Join-Path $env:USERPROFILE ".isdc_rpi5_display.json"
    if (Test-Path $cacheJson) {
        try {
            $j = Get-Content $cacheJson -Raw | ConvertFrom-Json
            if ($j.host_ip) { $candidates.Add($j.host_ip) }
            if ($j.user -and $User -eq "pi") { $User = $j.user }
        } catch {}
    }
    foreach ($c in @("raspberrypi.local", "rpi5.local", "10.55.0.1", "10.64.150.97", "10.93.15.97")) {
        $candidates.Add($c)
    }
    foreach ($c in $candidates | Select-Object -Unique) {
        try {
            $tcp = New-Object System.Net.Sockets.TcpClient
            $iar = $tcp.BeginConnect($c, 22, $null, $null)
            if ($iar.AsyncWaitHandle.WaitOne(700, $false) -and $tcp.Connected) {
                $tcp.Close()
                $RpiHost = $c
                break
            }
            $tcp.Close()
        } catch {}
    }
}
if (-not $RpiHost) { throw "Could not find Raspberry Pi SSH:22. Pass -RpiHost <ip>." }

New-Item -ItemType Directory -Path $OutDir -Force | Out-Null
$remoteTar = "/tmp/isdc_rpi_logs_export.tar.gz"
$localTar = Join-Path $env:TEMP "isdc_rpi_logs_export.tar.gz"
$copyMedia = if ($All) {
    'if [ -d "$EV/Photos" ]; then cp -a "$EV/Photos" "$STAGE/"; fi; if [ -d "$EV/Videos" ]; then cp -a "$EV/Videos" "$STAGE/"; fi;'
} else { "" }

$remoteCmd = "set -e; STAGE=`$(mktemp -d /tmp/isdc_log_export_XXXXXX); trap 'rm -rf `"`$STAGE`"' EXIT; EV=~/isdc_2027/evidence_out; [ -d `"`$EV`" ] || EV=~/evidence_out; if [ -d `"`$EV/Logs`" ]; then cp -a `"`$EV/Logs`" `"`$STAGE/`"; fi; if [ -d `"`$EV/Telemetry`" ]; then cp -a `"`$EV/Telemetry`" `"`$STAGE/`"; fi; $copyMedia if command -v journalctl >/dev/null 2>&1; then journalctl -u isdc-companion.service -n 1000 --no-pager > `"`$STAGE/isdc-companion-service.log`" 2>/dev/null || true; fi; tar -C `"`$STAGE`" -czf $remoteTar ."

Write-Host "[SSH] Packing logs on $User@$RpiHost..." -ForegroundColor Cyan
ssh -t -o ConnectTimeout=10 "${User}@${RpiHost}" $remoteCmd
Write-Host "[SCP] Copying logs -> $OutDir..." -ForegroundColor Cyan
scp -o ConnectTimeout=10 "${User}@${RpiHost}:${remoteTar}" $localTar
ssh -o ConnectTimeout=5 "${User}@${RpiHost}" "rm -f $remoteTar" 2>$null
tar -xzf $localTar -C $OutDir
Remove-Item $localTar -Force -ErrorAction SilentlyContinue
Write-Host "[OK] Copied logs cleanly into $OutDir" -ForegroundColor Green
