param(
    [string]$PreferredHost = "",
    [string]$PreferredUser = "",
    [int]$TimeoutMs = 900,
    [switch]$Json,
    [switch]$Quiet,
    [switch]$SaveTarget
)

$ErrorActionPreference = "Stop"
$envFile     = Join-Path $PSScriptRoot "rpi_target.env"
$defaultHost = "192.168.0.100"
$defaultUser = "agv"

$savedHost = ""
$savedUser = $defaultUser
if (Test-Path $envFile) {
    Get-Content $envFile | ForEach-Object {
        $line = $_.TrimStart([char]0xFEFF)
        if ($line -match '^([^#=]+)=(.*)$') {
            $k = $matches[1].Trim()
            $v = $matches[2].Trim()
            if ($k -eq 'RPI_HOST' -and $v) { $savedHost = $v }
            if ($k -eq 'RPI_USER' -and $v) { $savedUser = $v }
        }
    }
}

# Suporta formato user@host em PreferredHost caso informado
if ($PreferredHost -and $PreferredHost.Contains('@')) {
    $parts = $PreferredHost.Split('@', 2)
    if ($parts[0].Trim() -and -not $PreferredUser) { $PreferredUser = $parts[0].Trim() }
    $PreferredHost = $parts[1].Trim()
}

$targetUser = if ($PreferredUser) { $PreferredUser } else { $savedUser }
$fallbackHost = if ($savedHost) { $savedHost } else { $defaultHost }

function Test-TcpPortFast([string]$TargetHost, [int]$Port = 22, [int]$WaitMs = 450) {
    $tcp = $null
    try {
        $tcp = New-Object System.Net.Sockets.TcpClient
        $iar = $tcp.BeginConnect($TargetHost, $Port, $null, $null)
        if ($iar.AsyncWaitHandle.WaitOne($WaitMs, $false) -and $tcp.Connected) {
            return $true
        }
    } catch {}
    finally {
        if ($tcp) { $tcp.Close() }
    }
    return $false
}

function Save-DiscoveredTarget([string]$FoundHost, [string]$FoundUser) {
    $lines = @(
        "RPI_HOST=$FoundHost"
        "RPI_USER=$FoundUser"
        "RPI_DIR=/home/$FoundUser/AGV"
    )
    $content = ($lines -join "`n") + "`n"
    [System.IO.File]::WriteAllText($envFile, $content, [System.Text.UTF8Encoding]::new($false))
}

function Find-ViaUdpBeacon([int]$WaitMs) {
    $payload = [System.Text.Encoding]::UTF8.GetBytes("AGV_DISCOVER_V1")
    $broadcastTargets = New-Object System.Collections.Generic.HashSet[string]
    [void]$broadcastTargets.Add("255.255.255.255")

    # Calcula broadcast dirigido de cada sub-rede IPv4 ativa (funciona mesmo com multiplas placas de rede)
    try {
        $ifaces = [System.Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces() |
            Where-Object { $_.OperationalStatus -eq 'Up' -and $_.NetworkInterfaceType -ne 'Loopback' }
        foreach ($nic in $ifaces) {
            foreach ($uni in $nic.GetIPProperties().UnicastAddresses) {
                if ($uni.Address.AddressFamily -eq [System.Net.Sockets.AddressFamily]::InterNetwork) {
                    $ipBytes = $uni.Address.GetAddressBytes()
                    $maskBytes = $uni.IPv4Mask.GetAddressBytes()
                    if ($maskBytes -and $maskBytes.Length -eq 4) {
                        $bcast = [byte[]](
                            ($ipBytes[0] -bor ($maskBytes[0] -bxor 255)),
                            ($ipBytes[1] -bor ($maskBytes[1] -bxor 255)),
                            ($ipBytes[2] -bor ($maskBytes[2] -bxor 255)),
                            ($ipBytes[3] -bor ($maskBytes[3] -bxor 255))
                        )
                        [void]$broadcastTargets.Add(([System.Net.IPAddress]::new($bcast)).ToString())
                    }
                }
            }
        }
    } catch {}

    # Tambem tenta unicast direto no IP salvo / padrao caso broadcast seja filtrado
    if ($savedHost)    { [void]$broadcastTargets.Add($savedHost) }
    if ($defaultHost)  { [void]$broadcastTargets.Add($defaultHost) }

    $udp = $null
    try {
        $udp = New-Object System.Net.Sockets.UdpClient(0)
        $udp.EnableBroadcast = $true
        $udp.Client.ReceiveTimeout = $WaitMs

        foreach ($dest in $broadcastTargets) {
            try {
                [void]$udp.Send($payload, $payload.Length, $dest, 5800)
            } catch {}
        }

        $deadline = [DateTime]::UtcNow.AddMilliseconds($WaitMs)
        while ([DateTime]::UtcNow -lt $deadline) {
            $remMs = [int]([Math]::Max(50, ($deadline - [DateTime]::UtcNow).TotalMilliseconds))
            $udp.Client.ReceiveTimeout = $remMs
            $remoteEP = New-Object System.Net.IPEndPoint([System.Net.IPAddress]::Any, 0)
            try {
                $respBytes = $udp.Receive([ref]$remoteEP)
                $respText = [System.Text.Encoding]::UTF8.GetString($respBytes)
                $parsed = $respText | ConvertFrom-Json
                if ($parsed -and $parsed.robot -eq 'ELETRON-AGV') {
                    return [pscustomobject]@{
                        Host        = $remoteEP.Address.ToString()
                        User        = if ($PreferredUser) { $PreferredUser } elseif ($parsed.ssh_user) { $parsed.ssh_user } else { $targetUser }
                        Hostname    = $parsed.hostname
                        WebPort     = if ($parsed.web_port) { [int]$parsed.web_port } else { 8080 }
                        Method      = 'UDP_BEACON_5800'
                        UptimeSec   = $parsed.uptime_s
                        DeployInfo  = $parsed.deploy_info
                    }
                }
            } catch [System.Net.Sockets.SocketException] {
                break
            } catch {}
        }
    } finally {
        if ($udp) { $udp.Close() }
    }
    return $null
}

$found = $null

# 1. Host explicito: testa somente o IP/host informado (1500 ms) e NAO cai silenciosamente para outro IP
if ($PreferredHost) {
    if (Test-TcpPortFast -TargetHost $PreferredHost -Port 22 -WaitMs 1500) {
        $found = [pscustomobject]@{
            Host       = $PreferredHost
            User       = $targetUser
            Hostname   = $PreferredHost
            WebPort    = 8080
            Method     = 'EXPLICIT_HOST'
            UptimeSec  = $null
            DeployInfo = $null
        }
    } else {
        if (-not $Quiet) {
            Write-Host "[DISCOVERY] Nao foi possivel conectar via SSH (porta 22) no IP informado: $PreferredHost" -ForegroundColor Red
            Write-Host "            Verifique cabo/Wi-Fi, ping $PreferredHost ou se a Raspberry Pi esta ligada." -ForegroundColor Yellow
        }
        exit 1
    }
}

# 2. Modo automatico: Beacon UDP porta 5800 (padrao FRC — acha o robo automaticamente na rede Eletron-AGV)
if (-not $found) {
    $found = Find-ViaUdpBeacon -WaitMs $TimeoutMs
}

# 3. Fallback deterministico (IP salvo / padrao 192.168.0.100 -> mDNS) caso container ainda esteja parado
if (-not $found) {
    $candidates = @()
    $seenHosts = New-Object System.Collections.Generic.HashSet[string]

    if ($fallbackHost -and $seenHosts.Add($fallbackHost)) {
        $candMethod = if ($savedHost) { 'CACHED_ENV' } else { 'DEFAULT_IP' }
        $candidates += @{ Host = $fallbackHost; Method = $candMethod }
    }
    if ($defaultHost -and $seenHosts.Add($defaultHost)) {
        $candidates += @{ Host = $defaultHost; Method = 'DEFAULT_IP' }
    }
    $candidates += @{ Host = 'agv-raspberry.local'; Method = 'MDNS_LOCAL' }
    $candidates += @{ Host = 'agv-eletron.local';   Method = 'MDNS_LOCAL' }

    foreach ($cand in $candidates) {
        if (Test-TcpPortFast -TargetHost $cand.Host -Port 22 -WaitMs 600) {
            $resolvedIp = $cand.Host
            try {
                $addrs = [System.Net.Dns]::GetHostAddresses($cand.Host) |
                    Where-Object { $_.AddressFamily -eq [System.Net.Sockets.AddressFamily]::InterNetwork }
                if ($addrs -and $addrs.Count -gt 0) { $resolvedIp = $addrs[0].ToString() }
            } catch {}
            $found = [pscustomobject]@{
                Host       = $resolvedIp
                User       = $targetUser
                Hostname   = $cand.Host
                WebPort    = 8080
                Method     = $cand.Method
                UptimeSec  = $null
                DeployInfo = $null
            }
            break
        }
    }
}

if (-not $found) {
    if (-not $Quiet) {
        Write-Host "[DISCOVERY] Nenhum robo ELETRON-AGV encontrado na rede." -ForegroundColor Red
        Write-Host "            Verifique se seu PC esta conectado no Wi-Fi/cabo do roteador Eletron-AGV (padrao: $defaultHost)." -ForegroundColor Yellow
    }
    exit 1
}

# Preserva rpi_target.env quando PreferredHost for explicito (a menos que -SaveTarget seja passado)
if ($found.Host) {
    if ($SaveTarget) {
        Save-DiscoveredTarget -FoundHost $found.Host -FoundUser $found.User
    } elseif (-not $PreferredHost -and $found.Host -ne $savedHost) {
        Save-DiscoveredTarget -FoundHost $found.Host -FoundUser $found.User
    }
}

if ($Json) {
    $found | ConvertTo-Json -Depth 4
} elseif (-not $Quiet) {
    $depStr = ""
    if ($found.DeployInfo -and $found.DeployInfo.commit) {
        $depStr = " | Deploy: $($found.DeployInfo.commit) ($($found.DeployInfo.deployed_at))"
    }
    Write-Host "[DISCOVERY] Robo encontrado: $($found.User)@$($found.Host) via $($found.Method) | Dashboard: http://$($found.Host):$($found.WebPort)$depStr" -ForegroundColor Green
}
