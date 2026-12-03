# Contrato de Interface: Protocolo Serial ESP32 (Sensor & Safety Hub) <-> Raspberry Pi
**Versão:** 2.0 (Pós-Migração de Tração para REV SPARK MAX USB Direto)  
**Status:** Mandatório  

---

## 1. Papel do ESP32 na Arquitetura v2.0
Com a migração do controle dos motores Brushless REV NEO v1.1 diretamente para as portas USB-C da Raspberry Pi (`sparkmax_driver_node`), o **ESP32 DevKit V1** atua exclusivamente como **Hub Determinístico de Sensores e Segurança Física**, responsável por:
1. Monitoramento por hardware do botão físico **E-Stop (`GPIO 33`)** e lógica de rearme consciente (`$RESET`).
2. Disparo e medição por interrupção não-bloqueante dos **2x Sensores Ultrassônicos Frontais HC-SR04** (`TRIG = GPIO 27`, `ECHO_LEFT = GPIO 26`, `ECHO_RIGHT = GPIO 25`).
3. Leitura I2C a 400 kHz do **IMU 6-DOF MPU6050** (`SDA = GPIO 21`, `SCL = GPIO 22`, endereço `0x68`).

---

## 2. Framing e CRC16-CCITT
* **Barramento:** UART `115200 bps`, `8N1`, espelhado em `Serial` (USB) e `Serial2` (`GPIO 16/17`).
* **Framing:** `$<TIPO>,<SEQ>,<CAMPOS...>*<CRC16>\r\n`
* **CRC16:** `CRC-16/CCITT-FALSE` (`poly=0x1021`, `init=0xFFFF`, `xorout=0x0000`) sobre os bytes ASCII entre `$` e `*`.

---

## 3. Catálogo de Mensagens v2.0

### 3.1 ESP32 -> Raspberry Pi (30 Hz)

#### `$SENS` — Telemetria de Segurança, Ultrassônicos e IMU MPU6050
```text
$SENS,<seq>,<safety_state>,<us_left_cm>,<us_right_cm>,<imu_ok>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*<CRC16>\r\n
```
* `<seq>`: `uint16` (`0..65535`)
* `<safety_state>`:
  * `0` = `OK`
  * `1` = `HARDWARE_ESTOP_ACTIVE` (botão físico E-Stop acionado)
  * `4` = `ESTOP_CLEARED_PENDING_RESET` (botão físico solto ou `$ESTOP` remoto recebido, aguardando `$RESET`)
* `<us_left_cm>`, `<us_right_cm>`: distância em cm (`999` = livre / sem eco válido)
* `<imu_ok>`: `1` se leitura MPU6050 válida, `0` se sensor desconectado/falha I2C
* `<ax>,<ay>,<az>`: aceleração linear em $\text{m/s}^2$ (`float`, 2 casas)
* `<gx>,<gy>,<gz>`: velocidade angular em $\text{rad/s}$ (`float`, 3 casas)

#### `$ACK_STOP` e `$ACK_RESET`
* `$ACK_STOP,<seq>,1*<CRC16>\r\n`
* `$ACK_RESET,<seq>,<1|0>*<CRC16>\r\n`

### 3.2 Raspberry Pi -> ESP32
* `$HB,<seq>*<CRC16>\r\n` — Heartbeat opcional de supervisão.
* `$ESTOP,<seq>,<reason>*<CRC16>\r\n` — Força estado `ESTOP_CLEARED_PENDING_RESET` no ESP32.
* `$RESET,<seq>*<CRC16>\r\n` — Solicita rearme para `STATE_OK` (aceito somente se `GPIO 33` estiver seguro).
