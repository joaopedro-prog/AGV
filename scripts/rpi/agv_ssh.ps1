param(
    [string]$RpiHost = "",
    [string]$RpiUser = "",
    [switch]$DiagnoseEsp32
)

$ErrorActionPreference = "Stop"
$envFile     = Join-Path $PSScriptRoot "rpi_target.env"
$rulesLocal  = Join-Path $PSScriptRoot "99-agv-devices.rules"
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

function Test-TcpPortFast([string]$TargetHost, [int]$Port = 22, [int]$WaitMs = 1800) {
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

if ($DiagnoseEsp32) {
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host "  ELETRON AGV — DIAGNOSTICO & RECONHECIMENTO ESP32 NA RASPBERRY PI" -ForegroundColor Cyan
    Write-Host "======================================================================" -ForegroundColor Cyan
} else {
    Write-Host "======================================================================" -ForegroundColor Cyan
    Write-Host "  ELETRON AGV — TERMINAL SSH NA RASPBERRY PI" -ForegroundColor Cyan
    Write-Host "======================================================================" -ForegroundColor Cyan
}

if ($RpiHost -and $RpiHost.Contains('@')) {
    $parts = $RpiHost.Split('@', 2)
    if ($parts[0].Trim() -and -not $RpiUser) { $RpiUser = $parts[0].Trim() }
    $RpiHost = $parts[1].Trim()
}

if (-not $RpiHost) {
    Write-Host ""
    $rawInput = Read-Host "IP da Raspberry Pi [Enter = $defaultHost | outro IP ou user@ip]"
    $trimmed = if ($null -eq $rawInput) { "" } else { $rawInput.Trim() }

    if (-not $trimmed) {
        $RpiHost = $defaultHost
    } elseif ($trimmed.Contains('@')) {
        $parts = $trimmed.Split('@', 2)
        if ($parts[0].Trim()) { $RpiUser = $parts[0].Trim() }
        $RpiHost = $parts[1].Trim()
        if (-not $RpiHost) { $RpiHost = $defaultHost }
    } else {
        $RpiHost = $trimmed
    }
}

$targetHost = $RpiHost
$targetUser = if ($RpiUser) { $RpiUser } else { $defaultUser }

Write-Host "`n[SSH] Testando porta 22 em ${targetHost}..." -ForegroundColor Yellow
if (-not (Test-TcpPortFast -TargetHost $targetHost -Port 22 -WaitMs 1800)) {
    Write-Host "`n[ERRO] Nao foi possivel conectar em ${targetHost}:22 (timeout 1.8s)." -ForegroundColor Red
    Write-Host "Dicas de diagnostico:" -ForegroundColor Yellow
    Write-Host "  1. Verifique se o PC esta no mesmo cabo Ethernet ou Wi-Fi (roteador Eletron-AGV)." -ForegroundColor Yellow
    Write-Host "  2. Teste no terminal: ping $targetHost" -ForegroundColor Yellow
    Write-Host "  3. Confirme se o IP fixo da Raspberry Pi no roteador e realmente $targetHost." -ForegroundColor Yellow
    Write-Host "  4. Verifique se a Raspberry Pi terminou o boot e se o servico SSH esta ativo." -ForegroundColor Yellow
    exit 1
}

if (-not $DiagnoseEsp32) {
    Write-Host "[SSH] Conectando em ${targetUser}@${targetHost} (digite 'exit' para voltar ao menu)..." -ForegroundColor Green
    Write-Host ""
    ssh -o ServerAliveInterval=30 -o ConnectTimeout=8 "${targetUser}@${targetHost}"
    exit $LASTEXITCODE
}

# ------------------------------------------------------------------------------
# MODO DIAGNOSTICO ESP32 (-DiagnoseEsp32)
# ------------------------------------------------------------------------------
$diagBash = @'
#!/bin/bash
echo "======================================================================"
echo "  DIAGNOSTICO ESP32 (USB / SERIAL / UDEV / TELEMETRIA) — $(hostname)"
echo "======================================================================"

echo ""
echo "[1/6] Dispositivos USB (lsusb), Portas Seriais e Interfaces CAN:"
echo "----------------------------------------------------------------------"
if command -v lsusb >/dev/null 2>&1; then
  lsusb | grep -iE 'cp210|silicon|ch34|ch910|wch|qinheng|ftdi|serial|uart|esp|jtag|0483:a30e|0483:5740|stmicroelectronics|rev' || lsusb
else
  echo "  (lsusb nao instalado)"
fi
echo ""
echo "  Portas seriais encontradas:"
ls -la /dev/ttyUSB* /dev/ttyACM* /dev/agv_esp32* /dev/serial* /dev/serial/by-id/* 2>/dev/null || echo "  (Nenhuma porta /dev/ttyUSB*, /dev/ttyACM* ou /dev/agv_esp32 encontrada)"
echo ""
echo "  Interfaces CAN (SocketCAN / gs_usb):"
if command -v ip >/dev/null 2>&1; then
  CAN_LINKS=$(ip -br link show type can 2>/dev/null || true)
  if [ -n "$CAN_LINKS" ]; then
    echo "$CAN_LINKS"
  else
    echo "  (Nenhuma interface CAN detectada via ip link)"
  fi
elif ls -d /sys/class/net/can* >/dev/null 2>&1; then
  ls -d /sys/class/net/can*
else
  echo "  (Nenhuma interface /sys/class/net/can* encontrada)"
fi

echo ""
echo "[2/6] Logs do Kernel (dmesg — USB-Serial / gs_usb / brltty):"
echo "----------------------------------------------------------------------"
DMESG_OUT=""
if dmesg >/dev/null 2>&1; then
  DMESG_OUT=$(dmesg | grep -iE 'cp210|ch34|ch910|ftdi|ttyUSB|ttyACM|gs_usb|can0|can1|brltty' | tail -n 15 || true)
elif sudo -n dmesg >/dev/null 2>&1; then
  DMESG_OUT=$(sudo -n dmesg | grep -iE 'cp210|ch34|ch910|ftdi|ttyUSB|ttyACM|gs_usb|can0|can1|brltty' | tail -n 15 || true)
elif command -v journalctl >/dev/null 2>&1; then
  DMESG_OUT=$(journalctl -k --no-pager 2>/dev/null | grep -iE 'cp210|ch34|ch910|ftdi|ttyUSB|ttyACM|gs_usb|can0|can1|brltty' | tail -n 15 || true)
else
  DMESG_OUT="[AVISO] dmesg exige permissao sudo nesta distro."
fi
if [ -n "$DMESG_OUT" ]; then
  echo "$DMESG_OUT"
else
  echo "  (Nenhuma mensagem recente de CP2102/CH340/CH9102/FTDI/ttyUSB no dmesg)"
fi

echo ""
echo "[3/6] Verificando conflito 'brltty' e permissao do grupo 'dialout':"
echo "----------------------------------------------------------------------"
BRLTTY_FOUND=0
if dpkg -l brltty 2>/dev/null | grep -q '^ii'; then
  echo "  [ALERTA] Pacote 'brltty' esta INSTALADO! No Ubuntu ele costuma sequestrar ESP32 (CH340/CP2102)!"
  BRLTTY_FOUND=1
fi
if systemctl is-active --quiet brltty 2>/dev/null || systemctl is-active --quiet brltty-udev 2>/dev/null || pgrep -x brltty >/dev/null 2>&1; then
  echo "  [ALERTA] Servico 'brltty' esta ATIVO!"
  BRLTTY_FOUND=1
fi
if [ "$BRLTTY_FOUND" = "0" ]; then
  echo "  [OK] Nenhum conflito de 'brltty' detectado."
fi

NEED_DIALOUT=0
if id -nG "$USER" | grep -qw dialout; then
  echo "  [OK] Usuario '$USER' ja pertence ao grupo 'dialout'."
else
  echo "  [ALERTA] Usuario '$USER' NAO pertence ao grupo 'dialout'."
  NEED_DIALOUT=1
fi

echo ""
echo "[4/6] Verificando regra udev (/etc/udev/rules.d/99-agv-devices.rules):"
echo "----------------------------------------------------------------------"
NEED_UDEV=0
if [ -f /tmp/99-agv-devices.rules ]; then
  if [ ! -f /etc/udev/rules.d/99-agv-devices.rules ]; then
    echo "  [ALERTA] /etc/udev/rules.d/99-agv-devices.rules NAO esta instalado."
    NEED_UDEV=1
  elif cmp -s /tmp/99-agv-devices.rules /etc/udev/rules.d/99-agv-devices.rules; then
    echo "  [OK] /etc/udev/rules.d/99-agv-devices.rules ja esta instalado e atualizado."
  else
    echo "  [ALERTA] /etc/udev/rules.d/99-agv-devices.rules esta DESATUALIZADO em relacao ao projeto!"
    NEED_UDEV=1
  fi
else
  if [ -f /etc/udev/rules.d/99-agv-devices.rules ]; then
    echo "  [OK] /etc/udev/rules.d/99-agv-devices.rules existe na Raspberry Pi."
  else
    echo "  [ALERTA] /etc/udev/rules.d/99-agv-devices.rules ausente e arquivo local nao enviado."
  fi
fi

echo ""
echo "[5/6] Correcao Automatica (udev + dialout + brltty + container):"
echo "----------------------------------------------------------------------"
if [ "$NEED_UDEV" = "1" ] || [ "$NEED_DIALOUT" = "1" ] || [ "$BRLTTY_FOUND" = "1" ]; then
  echo "  Foram detectados itens que podem ser corrigidos automaticamente agora."
else
  echo "  Configuracoes basicas ja parecem OK, mas voce ainda pode reaplicar/recarregar udev."
fi
read -r -p "Deseja aplicar a correcao automatica agora? [s/N]: " ANS
case "$ANS" in
  s|S|y|Y)
    echo "  Aplicando correcoes (pode pedir senha sudo)..."
    if [ -f /tmp/99-agv-devices.rules ]; then
      sudo cp /tmp/99-agv-devices.rules /etc/udev/rules.d/99-agv-devices.rules
      if [ -d "$HOME/AGV/scripts/rpi" ]; then
        cp /tmp/99-agv-devices.rules "$HOME/AGV/scripts/rpi/99-agv-devices.rules" 2>/dev/null || true
      fi
      echo "  [OK] Regra copiada para /etc/udev/rules.d/99-agv-devices.rules"
    fi
    if [ "$BRLTTY_FOUND" = "1" ]; then
      sudo systemctl stop brltty brltty-udev 2>/dev/null || true
      sudo systemctl disable brltty brltty-udev 2>/dev/null || true
      sudo systemctl mask brltty-udev.service 2>/dev/null || true
      echo "  [OK] Servicos brltty/brltty-udev parados e desabilitados."
    fi
    if [ "$NEED_DIALOUT" = "1" ]; then
      sudo usermod -aG dialout "$USER"
      echo "  [OK] Usuario '$USER' adicionado ao grupo 'dialout' (valera no proximo login)."
    fi
    if [ -f /etc/modules ] && grep -q '^gs_usb$' /etc/modules 2>/dev/null; then
      sudo sed -i '/^gs_usb$/d' /etc/modules 2>/dev/null || true
    fi
    if [ -d /sys/bus/usb/drivers/gs_usb ]; then
      sudo modprobe -r gs_usb 2>/dev/null || true
    fi
    sudo udevadm control --reload-rules
    sudo udevadm trigger --action=add
    sleep 1
    echo "  [OK] Regras udev recarregadas (SPARK MAX via libusb-1.0). Portas atuais:"
    ls -la /dev/agv_esp32* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "  (Nenhuma porta USB serial detectada — verifique o cabo USB da ESP32)"

    if command -v docker >/dev/null 2>&1; then
      if docker ps --format '{{.Names}}' 2>/dev/null | grep -qx 'agv_eletron_real'; then
        echo "  Reiniciando container agv_eletron_real..."
        docker restart agv_eletron_real >/dev/null && echo "  [OK] Container agv_eletron_real reiniciado."
      elif sudo docker ps --format '{{.Names}}' 2>/dev/null | grep -qx 'agv_eletron_real'; then
        echo "  Reiniciando container agv_eletron_real (via sudo)..."
        sudo docker restart agv_eletron_real >/dev/null && echo "  [OK] Container agv_eletron_real reiniciado."
      fi
    fi
    ;;
  *)
    echo "  Correcao automatica pulada pelo usuario."
    ;;
esac

echo ""
echo "[6/6] Teste de Leitura Serial (3 segundos @ 115200 bps — buscando \$TELEM,...*CRC):"
echo "----------------------------------------------------------------------"
DEV=""
if [ -e /dev/agv_esp32 ]; then
  DEV="/dev/agv_esp32"
else
  for cand in /dev/ttyUSB0 /dev/ttyUSB1 /dev/ttyACM0 /dev/ttyACM1 /dev/agv_esp32_uart; do
    if [ -e "$cand" ]; then
      DEV="$cand"
      break
    fi
  done
fi

if [ -z "$DEV" ]; then
  echo "  [ERRO] Nenhuma porta serial da ESP32 encontrada (/dev/agv_esp32, /dev/ttyUSB*, /dev/ttyACM*)."
  echo "  Verifique:"
  echo "    - Cabo USB da ESP32 (use cabo DE DADOS, muitos cabos micro-USB sao apenas de energia)."
  echo "    - LED de alimentacao da ESP32 ligado."
  echo "    - Tente desconectar e reconectar o cabo USB na Raspberry Pi."
  exit 0
fi

echo "  Testando porta: $DEV ($(readlink -f "$DEV" 2>/dev/null || echo "$DEV"))"
if command -v docker >/dev/null 2>&1; then
  if docker ps --format '{{.Names}}' 2>/dev/null | grep -qx 'agv_eletron_real'; then
    echo "  [NOTA] Container 'agv_eletron_real' esta rodando e pode estar lendo a mesma porta serial."
  fi
fi

if command -v python3 >/dev/null 2>&1; then
  python3 - "$DEV" << 'PYEOF'
import os, sys, time, select, termios

dev = sys.argv[1]
try:
    fd = os.open(dev, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
except Exception as e:
    print(f"  [ERRO] Nao foi possivel abrir {dev}: {e}")
    sys.exit(0)

try:
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

    buf = b""
    end_time = time.time() + 3.0
    while time.time() < end_time:
        rem = max(0.05, end_time - time.time())
        r, _, _ = select.select([fd], [], [], rem)
        if r:
            chunk = os.read(fd, 1024)
            if chunk:
                buf += chunk
finally:
    os.close(fd)

text = buf.decode("utf-8", errors="replace")
lines = [ln.strip() for ln in text.splitlines() if ln.strip()]
if not lines:
    print("  [AVISO] Nenhum dado recebido em 3s @ 115200 bps.")
    print("          (Se o container agv_eletron_real estiver rodando, ele pode ter consumido os bytes,")
    print("           ou o firmware da ESP32 ainda nao foi gravado / esta em modo bootloader.)")
else:
    print(f"  Recebidas {len(lines)} linha(s). Amostra:")
    for ln in lines[:8]:
        print(f"    {ln}")
    telem_lines = [ln for ln in lines if "$TELEM," in ln and "*" in ln]
    if telem_lines:
        print(f"  [OK] TELEMETRIA ESP32 CONFIRMADA ({len(telem_lines)} quadro(s) $TELEM,...*CRC)!")
    else:
        print("  [AVISO] Dados seriais recebidos, mas nenhum quadro '$TELEM,...*CRC' detectado ainda.")
PYEOF
else
  if stty -F "$DEV" 115200 raw -echo 2>/dev/null; then
    SAMPLE=$(timeout 3 cat "$DEV" 2>/dev/null | tr -cd '\11\12\15\40-\176' || true)
    if [ -n "$SAMPLE" ]; then
      echo "$SAMPLE" | head -n 8
      if echo "$SAMPLE" | grep -q '\$TELEM,.*\*'; then
        echo "  [OK] TELEMETRIA ESP32 CONFIRMADA (\$TELEM,...*CRC)!"
      else
        echo "  [AVISO] Dados recebidos, mas sem quadro '\$TELEM,...*CRC'."
      fi
    else
      echo "  [AVISO] Nenhum dado recebido em 3s @ 115200 bps."
    fi
  else
    echo "  [ERRO] Falha ao configurar $DEV com stty."
  fi
fi

echo ""
echo "======================================================================"
echo "  DIAGNOSTICO FINALIZADO"
echo "======================================================================"
'@ -replace "`r", ""

$tmpDiagScript = Join-Path $env:TEMP "agv_diagnose_esp32.sh"
[System.IO.File]::WriteAllText($tmpDiagScript, $diagBash, [System.Text.UTF8Encoding]::new($false))

try {
    Write-Host "[SSH] Enviando utilitario de diagnostico para ${targetUser}@${targetHost}..." -ForegroundColor Yellow
    $filesToSend = @($tmpDiagScript)
    if (Test-Path $rulesLocal) {
        $filesToSend += $rulesLocal
    }
    scp -q -o ConnectTimeout=8 @filesToSend "${targetUser}@${targetHost}:/tmp/"
    if ($LASTEXITCODE -ne 0) {
        Write-Host "[ERRO] Falha ao enviar arquivos de diagnostico via SCP." -ForegroundColor Red
        exit 1
    }

    Write-Host "[SSH] Executando diagnostico interativo na Raspberry Pi...`n" -ForegroundColor Green
    $remoteCmd = "sed -i 's/\r$//' /tmp/agv_diagnose_esp32.sh /tmp/99-agv-devices.rules 2>/dev/null || true; bash /tmp/agv_diagnose_esp32.sh; RC=`$?; rm -f /tmp/agv_diagnose_esp32.sh /tmp/99-agv-devices.rules; exit `$RC"
    ssh -t -o ConnectTimeout=8 -o ServerAliveInterval=30 "${targetUser}@${targetHost}" $remoteCmd
    exit $LASTEXITCODE
} finally {
    Remove-Item $tmpDiagScript -Force -ErrorAction SilentlyContinue
}
