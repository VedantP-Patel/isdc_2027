param(
    [string]$User = "pi",
    [string]$HostIp = "",
    [switch]$Rescan,
    [switch]$SshOnly,
    [switch]$DryRun
)

$ErrorActionPreference = "SilentlyContinue"
$CachePath = Join-Path $env:USERPROFILE ".isdc_rpi5_display.json"
$RdpPath   = Join-Path $env:TEMP "isdc_rpi5.rdp"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$SetupSh   = Join-Path $ScriptDir "setup_rpi5_display.sh"
$PiMacOuis = @("B8-27-EB", "DC-A6-32", "E4-5F-01", "2C-CF-67", "D8-3A-DD", "88-A2-9E")

function Test-TcpPort {
    param([string]$Ip, [int]$Port, [int]$TimeoutMs = 150)
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $ar = $client.BeginConnect($Ip, $Port, $null, $null)
        if ($ar.AsyncWaitHandle.WaitOne($TimeoutMs, $false)) {
            $client.EndConnect($ar)
            return $true
        }
        return $false
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

function Get-PiMacSet {
    $map = @{}
    $neighbors = Get-NetNeighbor -AddressFamily IPv4 | Where-Object {
        $_.LinkLayerAddress -and $_.State -in @("Reachable", "Stale", "Delay", "Probe")
    }
    foreach ($n in $neighbors) {
        $mac = ($n.LinkLayerAddress -replace ":", "-").ToUpper()
        foreach ($oui in $PiMacOuis) {
            if ($mac.StartsWith($oui)) {
                $map[$n.IPAddress] = $mac
                break
            }
        }
    }
    return $map
}

function Get-ActiveSubnets {
    $subnets = New-Object System.Collections.Generic.List[string]
    $upIndices = @((Get-NetAdapter | Where-Object { $_.Status -eq "Up" -and $_.InterfaceDescription -notmatch "Hyper-V|WSL|Loopback" }).InterfaceIndex)
    $ifaces = Get-NetIPAddress -AddressFamily IPv4 | Where-Object {
        ($upIndices -contains $_.InterfaceIndex) -and
        $_.IPAddress -notmatch "^127\." -and
        $_.AddressState -eq "Preferred"
    }
    foreach ($iface in $ifaces) {
        # Skip scanning entire /16 APIPA 169.254.x.y block; direct Ethernet uses ARP + mDNS instead
        if ($iface.IPAddress -match "^169\.254\.") { continue }
        $parts = $iface.IPAddress.Split(".")
        if ($parts.Length -eq 4) {
            $prefix = "$($parts[0]).$($parts[1]).$($parts[2])"
            if (-not $subnets.Contains($prefix)) {
                $subnets.Add($prefix)
            }
        }
    }
    return ,@($subnets | Select-Object -Unique), @($ifaces | ForEach-Object { "$($_.InterfaceAlias): $($_.IPAddress)/$($_.PrefixLength)" })
}

function Find-RpiCandidates {
    $piMacs = Get-PiMacSet
    $subnetInfo = Get-ActiveSubnets
    $subnets = $subnetInfo[0]
    $ifaceDesc = $subnetInfo[1]

    $ipsToCheck = New-Object System.Collections.Generic.List[string]

    # 1. USB-C OTG Gadget defaults + active ARP neighbors (incl. direct Ethernet 169.254.x.y & Pi MACs)
    foreach ($usbIp in @("10.55.0.1", "192.168.7.2")) {
        if (-not $ipsToCheck.Contains($usbIp)) { $ipsToCheck.Add($usbIp) }
    }
    foreach ($ip in $piMacs.Keys) {
        if (-not $ipsToCheck.Contains($ip)) { $ipsToCheck.Add($ip) }
    }
    $linkNeighbors = Get-NetNeighbor -AddressFamily IPv4 | Where-Object {
        $_.IPAddress -match "^169\.254\." -and $_.State -in @("Reachable", "Stale", "Delay")
    }
    foreach ($ln in $linkNeighbors) {
        if (-not $ipsToCheck.Contains($ln.IPAddress)) { $ipsToCheck.Add($ln.IPAddress) }
    }

    # 2. Async mDNS with hard 400ms timeout (works for direct Ethernet & USB without blocking Wi-Fi)
    $mdnsTasks = @()
    foreach ($mdns in @("raspberrypi.local", "rpi5.local")) {
        $mdnsTasks += [System.Net.Dns]::GetHostAddressesAsync($mdns)
    }
    $swM = [System.Diagnostics.Stopwatch]::StartNew()
    while ($swM.ElapsedMilliseconds -lt 400 -and ($mdnsTasks | Where-Object { -not $_.IsCompleted })) {
        Start-Sleep -Milliseconds 30
    }
    foreach ($t in $mdnsTasks) {
        if ($t.IsCompletedSuccessfully) {
            foreach ($a in ($t.Result | Where-Object { $_.AddressFamily -eq "InterNetwork" })) {
                if (-not $ipsToCheck.Contains($a.IPAddressToString)) { $ipsToCheck.Add($a.IPAddressToString) }
            }
        }
    }

    # 3. Full /24 sweep across every active hotspot / Wi-Fi / Ethernet adapter
    foreach ($sub in $subnets) {
        for ($i = 1; $i -le 254; $i++) {
            $cand = "$sub.$i"
            if (-not $ipsToCheck.Contains($cand)) { $ipsToCheck.Add($cand) }
        }
    }

    $localIps = (Get-NetIPAddress -AddressFamily IPv4).IPAddress
    $targets = $ipsToCheck | Where-Object { $localIps -notcontains $_ }

    # Async parallel connect scan across all targets (ports 3389 & 22)
    $probes = New-Object System.Collections.Generic.List[object]
    foreach ($ip in $targets) {
        foreach ($port in @(3389, 22)) {
            $c = New-Object System.Net.Sockets.TcpClient
            try {
                $ar = $c.BeginConnect($ip, $port, $null, $null)
                $probes.Add([PSCustomObject]@{ Ip = $ip; Port = $port; Client = $c; Ar = $ar })
            } catch {
                $c.Close()
            }
        }
    }

    Start-Sleep -Milliseconds 400

    $byIp = @{}
    foreach ($p in $probes) {
        $open = $false
        try {
            if ($p.Ar.IsCompleted) {
                $p.Client.EndConnect($p.Ar)
                $open = $p.Client.Connected
            }
        } catch {
            $open = $false
        } finally {
            $p.Client.Close()
        }
        if ($open) {
            if (-not $byIp.ContainsKey($p.Ip)) {
                $byIp[$p.Ip] = [PSCustomObject]@{
                    Ip    = $p.Ip
                    Rdp   = $false
                    Ssh   = $false
                    IsPi  = $piMacs.ContainsKey($p.Ip)
                    Mac   = $piMacs[$p.Ip]
                }
            }
            if ($p.Port -eq 3389) { $byIp[$p.Ip].Rdp = $true }
            if ($p.Port -eq 22)   { $byIp[$p.Ip].Ssh = $true }
        }
    }

    # Refresh neighbor MACs after TCP probes touched the subnet
    $piMacsAfter = Get-PiMacSet
    foreach ($k in $byIp.Keys) {
        if ($piMacsAfter.ContainsKey($k)) {
            $byIp[$k].IsPi = $true
            $byIp[$k].Mac  = $piMacsAfter[$k]
        }
    }

    $sorted = $byIp.Values | Sort-Object -Property @{Expression = "IsPi"; Descending = $true}, @{Expression = "Rdp"; Descending = $true}, @{Expression = "Ssh"; Descending = $true}
    return [PSCustomObject]@{
        Ifaces     = $ifaceDesc
        Candidates = @($sorted)
    }
}

function Save-Cache {
    param([string]$Ip, [string]$Usr)
    @{ host_ip = $Ip; user = $Usr } | ConvertTo-Json | Set-Content -Path $CachePath -Encoding UTF8
}

function Ensure-SavedRdpCredential {
    param([string]$Ip, [string]$Usr)
    $target = "TERMSRV/$Ip"
    $existing = & cmdkey.exe /list:$target 2>$null
    if ($LASTEXITCODE -eq 0 -and ($existing -match $target)) {
        return $true
    }
    $saveChoice = Read-Host "Save '$Usr' password in Windows Vault for 1-click auto-login on ${Ip}? [Y/n]"
    if ($saveChoice -and $saveChoice.Trim().ToLower() -eq "n") {
        return $false
    }
    $sec = Read-Host "Enter '$Usr' password once (hidden while typing, stored encrypted by Windows)" -AsSecureString
    $bstr = [System.Runtime.InteropServices.Marshal]::SecureStringToBSTR($sec)
    try {
        $plain = [System.Runtime.InteropServices.Marshal]::PtrToStringAuto($bstr)
        if ($plain) {
            & cmdkey.exe /generic:$target /user:$Usr /pass:$plain | Out-Null
            return ($LASTEXITCODE -eq 0)
        }
        return $false
    } finally {
        [System.Runtime.InteropServices.Marshal]::ZeroFreeBSTR($bstr)
    }
}

function Launch-RdpWindow {
    param([string]$Ip, [string]$Usr)
    $hasCred = Ensure-SavedRdpCredential -Ip $Ip -Usr $Usr
    $promptFlag = if ($hasCred) { 0 } else { 1 }
    $rdpContent = @"
screen mode id:i:1
use multimon:i:0
desktopwidth:i:1366
desktopheight:i:768
dynamic resolution:i:1
session bpp:i:24
compression:i:1
keyboardhook:i:2
audiomode:i:2
redirectclipboard:i:1
displayconnectionbar:i:1
autoreconnection enabled:i:1
authentication level:i:0
enablecredsspsupport:i:1
prompt for credentials:i:${promptFlag}
negotiate security layer:i:1
smart sizing:i:1
full address:s:${Ip}:3389
username:s:${Usr}
"@
    Set-Content -Path $RdpPath -Value $rdpContent -Encoding ASCII
    Write-Host "[OK] Opening RPi 5 Desktop ($Usr@$Ip:3389)..." -ForegroundColor Green
    Start-Process "mstsc.exe" -ArgumentList "`"$RdpPath`""
}

function Bootstrap-RdpViaSsh {
    param([string]$Ip, [string]$Usr)
    if (-not (Test-Path $SetupSh)) {
        Write-Host "[ERR] Missing setup script: $SetupSh" -ForegroundColor Red
        return $false
    }
    Write-Host ""
    Write-Host "[INFO] Port 3389 (RDP) is not open yet on $Ip, but SSH (port 22) IS open!" -ForegroundColor Yellow
    $ans = Read-Host "Auto-install & enable RPi 5 desktop RDP over SSH now as $($Usr)@$($Ip)? [Y/n]"
    if ($ans -and $ans.Trim().ToLower() -eq "n") {
        return $false
    }
    Write-Host "[SSH] Connecting to $Usr@$Ip (type your password below; characters stay hidden)..." -ForegroundColor Cyan
    $cmdText = (Get-Content -Raw -Path $SetupSh) -replace "`r`n", "`n"
    $b64 = [Convert]::ToBase64String([System.Text.Encoding]::UTF8.GetBytes($cmdText))
    $remoteCmd = "echo $b64 | base64 -d > /tmp/setup_rpi5_display.sh && bash /tmp/setup_rpi5_display.sh --rpi-setup && rm -f /tmp/setup_rpi5_display.sh"
    $sshArgs = "-t -o ConnectTimeout=8 -o ServerAliveInterval=5 -o StrictHostKeyChecking=accept-new $Usr@$Ip `"$remoteCmd`""
    $proc = Start-Process -FilePath "ssh.exe" -ArgumentList $sshArgs -NoNewWindow -Wait -PassThru
    Write-Host "[SSH] Finished with exit code $($proc.ExitCode). Checking port 3389..." -ForegroundColor DarkGray
    Start-Sleep -Seconds 1
    if (Test-TcpPort -Ip $Ip -Port 3389 -TimeoutMs 1500) {
        return $true
    }
    Write-Host "[WARN] Port 3389 (RDP) is still closed on $Ip after SSH exited ($($proc.ExitCode))." -ForegroundColor Yellow
    return $false
}

Write-Host "=== ISDC RPi 5 Desktop Launcher (User: $User) ===" -ForegroundColor Cyan

# Check cached host first for instant startup unless -Rescan or explicit -HostIp
$cached = $null
if (-not $Rescan -and -not $HostIp -and (Test-Path $CachePath)) {
    try {
        $cached = Get-Content -Raw -Path $CachePath | ConvertFrom-Json
    } catch {}
}

if (-not $DryRun -and $HostIp) {
    Save-Cache -Ip $HostIp -Usr $User
    if ($SshOnly) {
        & ssh.exe -o StrictHostKeyChecking=accept-new "$User@$HostIp"
        exit 0
    }
    if (Test-TcpPort -Ip $HostIp -Port 3389 -TimeoutMs 500) {
        Launch-RdpWindow -Ip $HostIp -Usr $User
        exit 0
    } elseif (Test-TcpPort -Ip $HostIp -Port 22 -TimeoutMs 500) {
        if (Bootstrap-RdpViaSsh -Ip $HostIp -Usr $User) {
            Launch-RdpWindow -Ip $HostIp -Usr $User
        }
        exit 0
    }
}

if (-not $DryRun -and $cached -and $cached.host_ip) {
    $cIp = $cached.host_ip
    $cUsr = if ($cached.user) { $cached.user } else { $User }
    Write-Host "[FAST] Checking last RPi 5 IP ($cIp)..." -ForegroundColor DarkGray
    if (Test-TcpPort -Ip $cIp -Port 3389 -TimeoutMs 180) {
        if ($SshOnly) { & ssh.exe "$cUsr@$cIp"; exit 0 }
        Launch-RdpWindow -Ip $cIp -Usr $cUsr
        exit 0
    }
}

Write-Host "[SCAN] Discovering RPi 5 across active Wi-Fi / Hotspot / Ethernet networks..." -ForegroundColor Cyan
$scan = Find-RpiCandidates
Write-Host ("       Active interfaces: " + ($scan.Ifaces -join " | ")) -ForegroundColor DarkGray

if ($DryRun) {
    Write-Host "[DRYRUN] Found $($scan.Candidates.Count) host(s) with RDP/SSH:" -ForegroundColor Green
    $scan.Candidates | Format-Table Ip, IsPi, Mac, Rdp, Ssh -AutoSize
    exit 0
}

$chosen = $null
if ($scan.Candidates.Count -eq 1) {
    $chosen = $scan.Candidates[0]
} elseif ($scan.Candidates.Count -gt 1) {
    Write-Host ""
    Write-Host "Multiple hosts found:" -ForegroundColor Yellow
    for ($i = 0; $i -lt $scan.Candidates.Count; $i++) {
        $c = $scan.Candidates[$i]
        $tag = if ($c.IsPi) { "[RPi MAC $($c.Mac)]" } else { "[LAN Host]" }
        $ports = @()
        if ($c.Rdp) { $ports += "RDP:3389" }
        if ($c.Ssh) { $ports += "SSH:22" }
        Write-Host ("  [{0}] {1,-16} {2,-26} ({3})" -f ($i + 1), $c.Ip, $tag, ($ports -join ", "))
    }
    $pick = Read-Host "Select number [1]"
    $idx = 0
    if ($pick -match "^\d+$") { $idx = [int]$pick - 1 }
    if ($idx -lt 0 -or $idx -ge $scan.Candidates.Count) { $idx = 0 }
    $chosen = $scan.Candidates[$idx]
}

if (-not $chosen) {
    Write-Host ""
    Write-Host "[NONE] No RPi 5 (port 3389 or 22) found on current network yet." -ForegroundColor Yellow
    Write-Host "  Tips: Make sure RPi 5 is booted on the same phone hotspot/Wi-Fi, or SSH is enabled." -ForegroundColor DarkGray
    $manual = Read-Host "Enter RPi IP manually (or press Enter to exit, 'R' to rescan)"
    if ($manual.Trim().ToUpper() -eq "R") {
        & $MyInvocation.MyCommand.Path -User $User -Rescan
        exit 0
    } elseif ($manual.Trim()) {
        & $MyInvocation.MyCommand.Path -User $User -HostIp $manual.Trim()
        exit 0
    }
    exit 1
}

Save-Cache -Ip $chosen.Ip -Usr $User
if ($SshOnly) {
    & ssh.exe -o StrictHostKeyChecking=accept-new "$User@$($chosen.Ip)"
    exit 0
}

if ($chosen.Rdp) {
    Launch-RdpWindow -Ip $chosen.Ip -Usr $User
} elseif ($chosen.Ssh) {
    if (Bootstrap-RdpViaSsh -Ip $chosen.Ip -Usr $User) {
        Launch-RdpWindow -Ip $chosen.Ip -Usr $User
    } else {
        Write-Host "[INFO] Opening SSH session instead..." -ForegroundColor Cyan
        & ssh.exe -o StrictHostKeyChecking=accept-new "$User@$($chosen.Ip)"
    }
}
