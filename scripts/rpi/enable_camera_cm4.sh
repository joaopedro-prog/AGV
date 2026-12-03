#!/bin/bash
# ==============================================================================
# enable_camera_cm4.sh â€” Habilita Pi Camera v1.3 (OV5647) / v2 (IMX219) na CM4
# ==============================================================================
# Aplica a configuracao V4L2 legada (bcm2835-v4l2 -> /dev/video0) na CM4 com
# placa adaptadora CM4-to-Pi3-Adapter rodando Ubuntu 22.04 ARM64 + ROS 2 Humble.
# Uso: sudo bash ~/enable_camera_cm4.sh
# ==============================================================================
set -e

if [ "$EUID" -ne 0 ]; then
  echo "[ERRO] Execute com sudo: sudo bash $0"
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BOOT_DIR="/boot/firmware"
[ -f "/boot/firmware/config.txt" ] || BOOT_DIR="/boot"
BOOT_CFG="${BOOT_DIR}/config.txt"

BLOB_SRC=""
for cand in "${SCRIPT_DIR}/cm4_dt-blob.bin" "${HOME}/cm4_dt-blob.bin" "/home/agv/cm4_dt-blob.bin" "/home/agv/AGV/scripts/rpi/cm4_dt-blob.bin"; do
  if [ -f "${cand}" ]; then
    BLOB_SRC="${cand}"
    break
  fi
done

if [ -z "${BLOB_SRC}" ]; then
  echo "[ERRO] Arquivo cm4_dt-blob.bin nao encontrado!"
  exit 1
fi

echo "1/4 - Fazendo backup de ${BOOT_CFG}..."
cp "${BOOT_CFG}" "${BOOT_CFG}.bak.$(date +%Y%m%d_%H%M%S)"

echo "2/4 - Instalando ${BLOB_SRC} em ${BOOT_DIR}/dt-blob.bin..."
cp "${BLOB_SRC}" "${BOOT_DIR}/dt-blob.bin"
chmod 755 "${BOOT_DIR}/dt-blob.bin"

echo "3/4 - Configurando start_x=1 e gpu_mem=128 em ${BOOT_CFG}..."
# Desativa camera_auto_detect=1 (libcamera conflita com stack legado start_x=1)
sed -i 's/^[[:space:]]*camera_auto_detect=1/#camera_auto_detect=1/' "${BOOT_CFG}"

# Garante bloco de camera legado no final de [all]
if ! grep -q "^start_x=1" "${BOOT_CFG}"; then
  cat >> "${BOOT_CFG}" <<'EOF'

# Pi Camera v1.3 (OV5647) / v2 (IMX219) via V4L2 legado (bcm2835-v4l2 -> /dev/video0)
start_x=1
EOF
fi

if ! grep -q "^gpu_mem=" "${BOOT_CFG}"; then
  echo "gpu_mem=128" >> "${BOOT_CFG}"
fi

echo "4/4 - Garantindo modulo bcm2835-v4l2 em /etc/modules..."
grep -q "^bcm2835-v4l2" /etc/modules || echo "bcm2835-v4l2" >> /etc/modules

sync
echo ""
echo "[OK] Configuracao da Pi Camera v1.3 aplicada em ${BOOT_DIR}!"
echo "     Reiniciando a Raspberry Pi em 3 segundos..."
sleep 3
reboot
