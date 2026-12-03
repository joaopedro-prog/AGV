param(
    [string]$RpiHost = "",
    [string]$RpiUser = "",
    [int]$Tail = 50,
    [switch]$NonInteractive
)

$ErrorActionPreference = "Stop"
$envFile     = Join-Path $PSScriptRoot "rpi_target.env"
$defaultHost = "192.168.0.100"
$defaultUser = "agv"

if (Test-Path $envFile) {
    Get-Content $envFile | ForEach-Object {
        $line = $_.TrimStart([char]0xFEFF)
        if ($line -match '^([^#=]+)=(.*)$') {
            $k = $matches[1].Trim()
            $v = $matches[2].Trim()
            if ($k -eq 'RPI_HOST' -and $v) { $defaultHost = $v }
            if ($k -eq 'RPI_USER' -and $v) { $defaultUser = $v }
        }
    }
}

$useAutoDiscovery = $false
if ($RpiHost -and $RpiHost.Contains('@')) {
    $parts = $RpiHost.Split('@', 2)
    if ($parts[0].Trim() -and -not $RpiUser) { $RpiUser = $parts[0].Trim() }
    $RpiHost = $parts[1].Trim()
}

if (-not $RpiHost) {
    if (-not $NonInteractive) {
        $rawInput = Read-Host "IP da Raspberry Pi [Enter = $defaultHost | outro IP ou user@ip | 'auto' = descoberta]"
        $trimmed = if ($null -eq $rawInput) { "" } else { $rawInput.Trim() }
        if (-not $trimmed) {
            $RpiHost = $defaultHost
        } elseif ($trimmed -ieq "auto") {
            $useAutoDiscovery = $true
        } elseif ($trimmed.Contains('@')) {
            $parts = $trimmed.Split('@', 2)
            if ($parts[0].Trim()) { $RpiUser = $parts[0].Trim() }
            $RpiHost = $parts[1].Trim()
            if (-not $RpiHost) { $RpiHost = $defaultHost }
        } else {
            $RpiHost = $trimmed
        }
    } else {
        $RpiHost = $defaultHost
    }
}
if (-not $RpiUser) { $RpiUser = $defaultUser }

$discScript = Join-Path $PSScriptRoot "agv_discover.ps1"
$discParams = @{ Json = $true; Quiet = $true }
if (-not $useAutoDiscovery -and $RpiHost) { $discParams["PreferredHost"] = $RpiHost }
if ($RpiUser) { $discParams["PreferredUser"] = $RpiUser }

$discOut = & $discScript @discParams
if ($LASTEXITCODE -ne 0 -or -not $discOut) {
    if (-not $useAutoDiscovery -and $RpiHost) {
        Write-Host "[AGVLog] Nao foi possivel conectar via SSH em $RpiHost (porta 22)." -ForegroundColor Red
        Write-Host "         Teste 'ping $RpiHost' ou tente novamente digitando 'auto'." -ForegroundColor Yellow
    } else {
        Write-Host "[AGVLog] Robo nao encontrado na rede Eletron-AGV." -ForegroundColor Red
    }
    exit 1
}
$target = $discOut | ConvertFrom-Json
Write-Host "======================================================================" -ForegroundColor Cyan
Write-Host "  AGVLog (estilo RioLog) — $($target.User)@$($target.Host) (Ctrl+C para sair)" -ForegroundColor Cyan
Write-Host "======================================================================" -ForegroundColor Cyan
ssh -t -o ConnectTimeout=8 -o ServerAliveInterval=30 "$($target.User)@$($target.Host)" "docker logs -f --tail $Tail agv_eletron_real"
