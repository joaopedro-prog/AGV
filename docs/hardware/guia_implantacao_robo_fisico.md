# 🚀 Guia Completo de Implantação no Robô Físico — ELETRON AGV (Raspberry Pi CM4 / 3B / 4B + ESP32)

> **Arquitetura Oficial:** Hardware KiCad Rev 2.0 + Container Docker ARM64 Headless (`Dockerfile.rpi`, zero simulação/Gazebo) + Roteador Dedicado `Eletron-AGV` + Deploy estilo FRC (`Ctrl+Shift+B` / `deploy_rpi.bat`).

---

## 1. Mapa Oficial de Ligações (Arquitetura v2.0 — SPARK MAX USB Direto + Brushless NEO v1.1)

### 1.1 Raspberry Pi CM4 (`CM4-to-Pi3-Adapter`) / 3B / 4B (`src/agv_hardware/`)

| Porta / Pino RPi | Dispositivo Conectado | Nó ROS 2 | Observação Técnica |
| :--- | :--- | :--- | :--- |
| **USB-A #1 $\rightarrow$ USB-C** | **REV SPARK MAX Esquerdo (`CAN ID = 1`)** | `sparkmax_driver` | `/dev/ttyACM*` (`0483:5740`) • Protocolo binário 12 bytes @ 50 Hz • Aciona **REV NEO v1.1** (redução 20:1) |
| **USB-A #2 $\rightarrow$ USB-C** | **REV SPARK MAX Direito (`CAN ID = 2`)** | `sparkmax_driver` | `/dev/ttyACM*` (`0483:5740`) • Auto-identificado pelo `CAN ID` (independe da ordem das portas USB!) |
| **Pinos 8 / 10 (UART0) ou USB** | **ESP32 DevKit V1 (`GPIO 16/17`)** | `serial_bridge` | `115200 bps` • Recebe `$SENS` (E-Stop + 2x HC-SR04 + IMU MPU6050) com `CRC16-CCITT` |
| **BCM 17 (Pino 11)** | Relé `K1` (BC547) $\rightarrow$ Ventoinhas 12V | `rpi_sensors` | Botão ON/OFF no Dashboard Web |
| **BCM 27 (Pino 13)** | Relé `K2` (BC547) $\rightarrow$ Fita LED 5050 12V | `rpi_sensors` | ON/OFF no Dashboard; pisca em E-Stop/alerta quando ligado |
| **Porta `J_CSI` / USB** | Pi Camera v1.3 (`OV5647`) / USB V4L2 | `v4l2_camera` | `/dev/video0` (`320×240 @ 15fps`) |

### 1.2 ESP32 DevKit V1 — Hub de Sensores & Segurança (`firmware/agv_mcu_firmware/agv_mcu_firmware.ino`)

| Pino ESP32 | Net / Função | Dispositivo Conectado | Observação Técnica |
| :--- | :--- | :--- | :--- |
| **GPIO 33** | `E_STOP_D33` | Botão Emergência `BTN_E_STOP` | `INPUT_PULLUP` ao GND • Corte imediato + exige `$RESET` |
| **GPIO 27** | `TRIG_SHARED` | Trigger `HC-SR04 #1` e `#2` | Pulso 10 µs não-bloqueante a 10 Hz |
| **GPIO 26 / 25** | `ECHO1_3V3 / ECHO2_3V3` | Eco Frontal Esq. (`US1`) e Dir. (`US2`) | Divisor resistivo **1k / 2k** ($5\text{V} \rightarrow 3{,}3\text{V}$) |
| **GPIO 21 / 22** | `I2C SDA / SCL` | **IMU 6-DOF MPU6050 (`0x68`)** | Fast-Mode `400 kHz` c/ timeout de 5 ms • Publicado em `/imu/data_raw` |
| **GPIO 16 / 17** | `RX2 / TX2` | RPi UART (`Pinos 8 e 10`) | Espelhado em paralelo na USB Serial (`115200 bps`) |

---

## 2. Configuração Obrigatória dos 2x REV SPARK MAX (REV Hardware Client) e ESP32

### 2.1 Preparação dos REV SPARK MAX (Downgrade para `Firmware 24.0.x` + PID Interno)
> [!WARNING]
> **Mantenha os dois SPARK MAX no Firmware `24.0.x`!** Versões `25.0+` / `27.0.x` (REVLib 2025+) alteram o protocolo interno e bloqueiam o controle Linux direto fora da roboRIO.

Conecte **um SPARK MAX por vez** ao seu PC Windows usando cabo USB-C e abra o **REV Hardware Client**:
1. **Instalar Firmware `24.0.x`:** na aba *Firmware*, clique em *Load Firmware From File* / selecione a versão **`24.0.x`** oficial da REV (`.bin` / `.dfu`) e aguarde concluir.
2. **Configurar Parâmetros Básicos (*Basic*):**
   - **CAN ID:** defina **`1`** para o **Motor Esquerdo** e **`2`** para o **Motor Direito** *(isso permite que a Raspberry Pi saiba automaticamente qual cabo USB é cada roda!)*.
   - **Motor Type:** **`Brushless`** *(obrigatório para o REV NEO v1.1 — conecte as 3 fases A/B/C e o cabo flat de 6 pinos do sensor Hall do NEO na porta Encoder do SPARK MAX)*.
   - **Idle Mode:** **`Brake`**.
   - **Smart Current Limit:** **`40 A`** (protege bateria, fiação e redutor contra travamento).
3. **Configurar Malha PID de Velocidade (*PIDF Slot 0*):**
   - **Feedback Sensor:** `Hall Sensor`
   - **`F` (Velocity Feedforward `kFF`):** **`0.000175`** ($\approx 1 / 5676\text{ RPM}$ nominal do REV NEO v1.1 em 12V)
   - **`P` (`kP`):** **`0.00020`** a **`0.00035`**
   - **`I` (`kI`):** `0.0` (ou `0.0000005` com `IZone = 150` se desejar erro estacionário zero sob rampa)
   - **`D` (`kD`):** `0.0`
   - **Output Range:** `-1.0` a `+1.0`
4. **Gravar na Memória Permanente:** clique obrigatoriamente em **🔥 Burn Flash** antes de desconectar cada controlador!

### 2.2 Gravação do Firmware v2.0 no ESP32 (Sensores + E-Stop + MPU6050)
1. Abra [`firmware/agv_mcu_firmware/agv_mcu_firmware.ino`](../../firmware/agv_mcu_firmware/agv_mcu_firmware.ino) na **Arduino IDE** (ESP32 Arduino Core 3.x).
2. Selecione **ESP32 Dev Module** e faça o upload.
3. Pelo Serial Monitor (`115200 bps`), confirme o recebimento das linhas `$SENS,...*CRC` a 30 Hz contendo o estado do E-Stop, distâncias dos 2x HC-SR04 e leituras da MPU6050 (`imu_ok=1`).

---

## 3. Gravação do Sistema Operacional na Raspberry Pi

### Sistema Recomendado
- **Ubuntu Server 22.04 LTS (64-bit ARM64)** via **Raspberry Pi Imager** com personalização:
  - **Hostname:** `agv-raspberry`
  - **Usuário / Senha:** `agv` / `agv1234` (ou padrão da sua equipe)
  - **Localização:** `America/Sao_Paulo`, teclado `br`
  - **Serviços:** **Enable SSH** (*Use password authentication*)

### Caso Especial — Compute Module 4 (CM4) com eMMC + `CM4-to-Pi3-Adapter`
> [!IMPORTANT]
> **Módulos CM4 com memória eMMC interna ignoram fisicamente o slot de cartão microSD do `CM4-to-Pi3-Adapter`.** A imagem precisa ser gravada diretamente no eMMC via USB:

1. Instale o utilitário oficial `rpiboot` no Windows (`https://github.com/raspberrypi/usbboot/raw/master/win32/rpiboot_setup.exe`).
2. Retire qualquer cartão microSD, mude a chavinha **`BOOT`** do adaptador para **`ON`** e conecte um cabo USB de dados da porta USB traseira do PC até a micro-USB do adaptador.
3. No PowerShell do Windows, exponha o eMMC como disco:
   ```powershell
   & "C:\Program Files (x86)\Raspberry Pi\rpiboot.exe" -d "C:\Program Files (x86)\Raspberry Pi\msd"
   ```
4. No **Raspberry Pi Imager**, selecione **Dispositivo: `Raspberry Pi 4`**, **SO: `Ubuntu Server 22.04.5 LTS (64-bit)`**, e **Armazenamento: `RPi-MSD` (eMMC)**.
5. Após gravar, confira se `system-boot\config.txt` contém em `[cm4]`:
   ```ini
   [cm4]
   dtoverlay=dwc2,dr_mode=host
   ```
   *(Essa linha ativa as portas USB e Ethernet do `CM4-to-Pi3-Adapter`).*
6. Desconecte o cabo USB, **volte a chavinha `BOOT` para `OFF`** e energize a placa normalmente. Aguarde ~2 minutos no primeiro boot.

---

## 4. Provisionamento Inicial da Raspberry Pi (100% Offline — Sem Internet na RPi)

Como o roteador dedicado **`Eletron-AGV`** não precisa ter acesso à internet, toda a instalação (incluindo o próprio **Docker Engine ARM64**) é feita pelo seu PC Windows:

1. Conecte o seu PC à rede **`Eletron-AGV`** (mesmo roteador da Raspberry Pi).
2. Informe o IP inicial da Raspberry em [`scripts/rpi/rpi_target.env`](../../scripts/rpi/rpi_target.env) (ex.: `RPI_HOST=192.168.0.101`, `RPI_USER=agv`).
3. *(Recomendado — 1 única vez)* Instale a chave SSH do seu PC na Raspberry para deploys sem senha:
   ```powershell
   if (-not (Test-Path "$env:USERPROFILE\.ssh\id_ed25519")) { ssh-keygen -t ed25519 -f "$env:USERPROFILE\.ssh\id_ed25519" -N '""' }
   Get-Content "$env:USERPROFILE\.ssh\id_ed25519.pub" | ssh agv@192.168.0.101 "mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys"
   ```
4. Execute **[`instalar_rpi_offline.bat`](../../instalar_rpi_offline.bat)** (duplo clique no Windows):
   - Baixa os 5 `.deb` oficiais ARM64 do Docker Engine (`containerd.io`, `docker-ce`, `docker-ce-cli`, `docker-buildx-plugin`, `docker-compose-plugin`) no PC;
   - Compila `Dockerfile.rpi` para `linux/arm64` (zero Gazebo/RViz/mundos);
   - Envia código + `.deb` + imagem `.tar.gz` via SSH/SCP para a Raspberry;
   - Instala Docker offline (`dpkg -i`), configura I2C/UART/udev, carrega a imagem (`docker load`), apaga o `.tar.gz` para liberar eMMC e inicia o container **`agv_eletron_real`** com `restart: unless-stopped`.
   - *(Para uma segunda placa quando a imagem já estiver compilada no PC: `.\scripts\rpi\setup_offline_rpi.ps1 -SkipBuild`).*

### Alternativa Online (se a Raspberry Pi tiver acesso à internet)
```bash
git clone -b develop https://github.com/joaopedro-prog/AGV.git
cd AGV
sudo bash scripts/rpi/setup_rpi.sh
sudo reboot
```

---

## 5. Atualização de Código no Dia a Dia (Deploy Estilo FRC)

Após o provisionamento inicial, **nunca mais é preciso editar código por SSH nem recompilar a imagem Docker**:

1. Edite e teste normalmente no seu PC Windows (VS Code + Gazebo).
2. Conectado à rede **`Eletron-AGV`**, aperte **`Ctrl + Shift + B`** no VS Code (ou dê duplo clique em **[`deploy_rpi.bat`](../../deploy_rpi.bat)**).
3. O script [`scripts/rpi/agv_deploy.ps1`](../../scripts/rpi/agv_deploy.ps1):
   - Valida sintaxe Python/JS localmente (fail-fast);
   - Descobre a Raspberry automaticamente via Beacon UDP `:5800` (`agv_discover.ps1`);
   - Envia apenas os arquivos de produção (~`70 KB`) + `deploy_info.json`;
   - Reinicia em modo `FAST_SYMLINK` (~20s) ou recompila automaticamente no boot (`FULL_COLCON`) se houver arquivos novos ou alterações de estrutura;
   - Valida `http://<IP>:8080/api/status` online com a nova versão confirmada.

---

## 6. Checklist Obrigatório de Comissionamento em Bancada (Rodas no Ar!)

Antes de colocar o robô no piso pela primeira vez, execute esta sequência com o **chassi apoiado em cavalete**:

1. **Sonda Direta USB-C dos 2x SPARK MAX (`sparkmax_usb_probe.py`):**
   - Com o container parado (ou antes de subir), valide a detecção dos dois controladores `0483:5740` (`CAN ID 1` e `CAN ID 2`) e a leitura de telemetria:
     ```bash
     docker exec -it agv_eletron_real python3 /workspace/scripts/rpi/sparkmax_usb_probe.py --scan
     ```
2. **Driver Station, Aba `⚡ Motores & SPARK MAX` & AGVLog (`http://<IP_DA_RPI>:8080`):**
   - Confirme os LEDs **COMMS**, **ROBOT CODE** e **ESP32 / HW** verdes.
   - Abra a aba **`⚡ Motores & SPARK MAX`**: use os botões **`🔦 Piscar LED Esq (ID 1)`** e **`🔦 Piscar LED Dir (ID 2)`** para confirmar visualmente que cada SPARK MAX corresponde ao lado correto do chassi, e verifique Tensão $V_{\text{bus}}$ (~12V), Temperatura (°C) e Corrente (A) ao vivo.
3. **Teste de Emergência Física & Atalho `ESPAÇO` + Rearme:**
   - Pressione `BTN_E_STOP` (`GPIO 33` na ESP32) ou a tecla **`ESPAÇO`** no Dashboard: estado deve ir para `HARDWARE_ESTOP_ACTIVE`, LED K2 pisca e os dois SPARK MAX cortam imediatamente o Heartbeat/velocidade (`Brake`).
   - Solte o botão $\rightarrow$ `RECOVERY_PENDING` $\rightarrow$ clique em **🔄 REARMAR** $\rightarrow$ `IDLE`.
4. **Teste de Relés 12V (`K1` Ventoinha / `K2` LED) e IMU MPU6050:**
   - Alterne os botões de **Ventoinha (GPIO 17)** e **Fita LED 12V (GPIO 27)** no Cockpit e movimente levemente o chassi conferindo a leitura da **IMU MPU6050** vinda da ESP32.
5. **Conferência de Polaridade, PID Interno e Curva de Aceleração:**
   - Comande avanço suave no joystick: ambas as rodas devem girar para frente e o **RPM Real** acompanhar o **RPM Comandado** nos gráficos da aba **`⚡ Motores & SPARK MAX`**. Se alguma roda girar invertida, ajuste `invert_left_motor` / `invert_right_motor` em [`src/agv_hardware/config/hardware_params.yaml`](../../src/agv_hardware/config/hardware_params.yaml) e dê `Ctrl+Shift+B`.
6. **Calibração no Piso:**
   - Meça `1,00 m` no chão e valide `/odom` $\approx 1.00\text{ m}$ (ajuste `gear_ratio` ou `wheel_radius` em `hardware_params.yaml` caso a redução real divirja de `20:1`).
   - Ajuste `dark_threshold` ou `hsv_lower/hsv_upper` em [`src/agv_brain/config/brain_params.yaml`](../../src/agv_brain/config/brain_params.yaml) conforme a iluminação real do piso.
