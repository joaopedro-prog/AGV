# Contrato de Interface: Protocolo Direto USB-Serial REV SPARK MAX (Dual Brushless NEO v1.1)
**Versão:** 1.0  
**Status:** Mandatório / Homologado  
**Controladores:** 2x REV SPARK MAX (`Firmware 24.0.x`) via 2 Cabos USB-C (`/dev/ttyACM0`, `/dev/ttyACM1`)  
**Motores:** 2x REV NEO Brushless v1.1 ($K_v = 473\text{ RPM/V}$, $K_t \approx 0.0181\text{ N}\cdot\text{m/A}$, Sensor Hall 42 cpr, Redução 20:1)

---

## 1. Camada Física e Identificação USB no Linux
* **Interface:** USB CDC-ACM Virtual Serial (`115200 bps`, modo binário bruto, Little-Endian).
* **Identificadores USB:** `idVendor = 0x0483` (STMicroelectronics), `idProduct = 0x5740`.
* **Proteção contra `ModemManager`:** Regra udev obrigatória `ENV{ID_MM_DEVICE_IGNORE}="1"`.
* **Auto-Identificação das Rodas:** Ao abrir cada porta `/dev/ttyACM*` com `0483:5740`, o driver consulta o `CAN ID` gravado na Flash do controlador:
  * **`CAN ID = 1`** $\rightarrow$ **Motor de Tração Esquerdo**
  * **`CAN ID = 2`** $\rightarrow$ **Motor de Tração Direito**

---

## 2. Estrutura Binária Fixa de 12 Bytes (Little-Endian)

Toda escrita e leitura na porta USB-Serial utiliza **quadros fixos de 12 bytes**:
* **Bytes `0..3` (`uint32` Little-Endian):** Header de Arbitragem Estendido:
  ```text
  header_u32 = ((cmd_type & 0x07) << 29)
             | ((device_type & 0x1F) << 24)
             | ((manufacturer & 0xFF) << 16)
             | ((api_class & 0x3F) << 10)
             | ((api_index & 0x0F) << 6)
             | (device_id & 0x3F)
  ```
  Onde `device_type = 0x02` (Motor Controller), `manufacturer = 0x05` (REV Robotics), e `api_10bit = (api_class << 4) | api_index`.
* **Bytes `4..11` (`8 bytes`):** Payload de dados em Little-Endian.

---

## 3. Quadros de Comando (Raspberry Pi -> SPARK MAX @ 50 Hz)

1. **USB Heartbeat (`API = 0x09A` / `APIClass=9, APIIndex=10`) & Non-RIO Heartbeat (`API = 0x0B2` / `APIClass=11, APIIndex=2`):**
   * Mantém a etapa de potência habilitada (timeout interno de segurança do SPARK MAX $\approx 100\text{ ms}$).
   * Em `E-STOP` (físico via ESP32 ou remoto via `/cmd_vel_emergency`), o envio de Heartbeat habilitador é suspenso imediatamente e o setpoint de velocidade é forçado a `0.0 RPM`.
2. **Velocity Setpoint (`API = 0x012` / `APIClass=1, APIIndex=2`):**
   * `Bytes 0..3`: `float32` = $\text{RPM}_{\text{motor}}$ alvo.
   * `Bytes 4..5`: `int16` = `0` (ArbFF em mV).
   * `Byte 6`: `uint8` = `0` (PID Slot 0 interno do SPARK MAX).
   * `Byte 7`: `0x00`.
3. **Clear Sticky Faults (`API = 0x06E` / `APIClass=6, APIIndex=14`):** payload `8x 0x00`.
4. **Identify LED Blink (`API = 0x076` / `APIClass=7, APIIndex=6`):** payload `8x 0x00`.

---

## 4. Quadros Periódicos de Telemetria (SPARK MAX -> Raspberry Pi)

* **Periodic Status 0 (`API = 0x060`):**
  * `applied_output` (Duty Cycle `[-1.0..+1.0]`): `int16(d[0:2]) / 32768.0`
  * `faults_mask`: `uint16(d[2:4])`
  * `sticky_faults_mask`: `uint16(d[4:6])`
  * `inverted`: `bool((d[6] >> 1) & 1)` | `idle_mode`: `'BRAKE'` se `((d[7] >> 1) & 1)` senão `'COAST'`
* **Periodic Status 1 (`API = 0x061`):**
  * `actual_rpm`: `float32(d[0:4])`
  * `temperature_c`: `uint8(d[4])` (°C sensor NTC interno do REV NEO)
  * `bus_voltage_v`: `(uint16(d[5:7]) & 0x0FFF) / 128.0` (V)
  * `current_a`: `(uint16(d[6:8]) >> 4) / 32.0` (A)
* **Periodic Status 2 (`API = 0x062`):**
  * `position_rot`: `float32(d[0:4])` (rotações acumuladas do rotor)
  * `i_accum`: `int32(d[4:8]) / 1000.0`

### Bitmask Oficial de Falhas (`uint16` Faults / Sticky Faults)
| Bit | Nome | Bit | Nome |
| :--- | :--- | :--- | :--- |
| `0` | `Brownout` | `8` | `CANTX` |
| `1` | `Overcurrent` | `9` | `CANRX` |
| `2` | `IWDTReset` | `10` | `HasReset` |
| `3` | `MotorFault` | `11` | `DRVFault` |
| `4` | `SensorFault` | `12` | `OtherFault` |
| `5` | `Stall` | `13` | `SoftLimitFwd` |
| `6` | `EEPROMCRC` | `14` | `SoftLimitRev` |
| `7` | `Reserved7` | `15` | `HardLimit` |
