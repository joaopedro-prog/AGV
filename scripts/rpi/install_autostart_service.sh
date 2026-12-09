#!/usr/bin/env bash
set -euo pipefail

# Instala e habilita o servico systemd agv-rpi.service para garantir que o
# container agv_eletron_real (e o Dashboard na porta 8080) suba em todo boot.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="${1:-$(cd "${SCRIPT_DIR}/../.." && pwd)}"
TARGET_USER="${2:-${SUDO_USER:-agv}}"
SERVICE_FILE="/etc/systemd/system/agv-rpi.service"

cat <<EOF > "${SERVICE_FILE}"
[Unit]
Description=AGV Eletron Embedded Stack (Docker Compose)
After=docker.service network-online.target
Requires=docker.service
Wants=network-online.target

[Service]
Type=oneshot
RemainAfterExit=yes
User=${TARGET_USER}
WorkingDirectory=${REPO_DIR}
ExecStart=/usr/bin/docker compose -f ${REPO_DIR}/docker-compose.rpi.yml up -d --no-build

[Install]
WantedBy=multi-user.target
EOF

chmod 644 "${SERVICE_FILE}"
systemctl daemon-reload
systemctl enable agv-rpi.service
