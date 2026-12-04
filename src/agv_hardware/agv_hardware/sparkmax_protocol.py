#!/usr/bin/env python3
"""
Protocolo Binário USB-Serial REV Robotics SPARK MAX (Firmware 24.0.x) + REV NEO v1.1.

Implementação pura (sem dependência de rclpy) aderente ao contrato formal:
  docs/contracts/protocolo_usb_sparkmax.md

Estrutura fixa de quadro (12 bytes Little-Endian: `<I8s`):
  - Bytes 0..3 (`uint32`): Header estendido de arbitragem CAN/USB
      header_u32 = ((cmd_type & 0x07) << 29)
                 | ((dev_type & 0x1F) << 24)
                 | ((mfr & 0xFF) << 16)
                 | ((api_class & 0x3F) << 10)
                 | ((api_index & 0x0F) << 6)
                 | (dev_id & 0x3F)
  - Bytes 4..11 (`8 bytes`): Payload binário Little-Endian.
"""

from dataclasses import dataclass
import math
import struct
from typing import Any, Dict, List, Optional, Tuple

# ==============================================================================
# Constantes USB e Identificadores Oficiais REV Robotics SPARK MAX
# ==============================================================================
SPARKMAX_VID: int = 0x0483          # STMicroelectronics CDC-ACM / gs_usb
SPARKMAX_PID: int = 0x5740          # Virtual COM Port (SPARK MAX USB-C)
SPARKMAX_PID_CAN: int = 0xA30E      # SocketCAN gs_usb (SPARK MAX FW 24.0.1+)
SPARKMAX_PIDS: Tuple[int, ...] = (SPARKMAX_PID_CAN, SPARKMAX_PID)
FRAME_SIZE: int = 12                # 4 bytes header + 8 bytes payload
SOCKETCAN_FRAME_SIZE: int = 16      # struct can_frame (4B can_id + 1B dlc + 3B pad + 8B data)
CAN_EFF_FLAG: int = 0x80000000      # Extended Frame Format (29 bits)
CAN_RTR_FLAG: int = 0x40000000      # Remote Transmission Request
CAN_ERR_FLAG: int = 0x20000000      # CAN Error Frame
CAN_EFF_MASK: int = 0x1FFFFFFF      # Máscara dos 29 bits estendidos
DEVICE_TYPE: int = 0x02             # FRC Motor Controller
MANUFACTURER: int = 0x05            # REV Robotics

# Constantes Físicas do Motor Brushless REV NEO v1.1
NEO_KT_NM_PER_A: float = 0.0181     # Constante de torque nominal (N.m / A)
NEO_KV_RPM_PER_V: float = 473.0     # Constante de velocidade nominal (RPM / V)

# ==============================================================================
# Identificadores de API 10-bit: api_10bit = (api_class << 4) | api_index
# ==============================================================================
API_DUTY_CYCLE: int = 0x002         # api_class=0,  api_index=2
API_VELOCITY: int = 0x012           # api_class=1,  api_index=2
API_PERIODIC_STATUS_0: int = 0x060  # api_class=6,  api_index=0
API_PERIODIC_STATUS_1: int = 0x061  # api_class=6,  api_index=1
API_PERIODIC_STATUS_2: int = 0x062  # api_class=6,  api_index=2
API_PERIODIC_STATUS_3: int = 0x063  # api_class=6,  api_index=3
API_PERIODIC_STATUS_4: int = 0x064  # api_class=6,  api_index=4
API_CLEAR_FAULTS: int = 0x06E       # api_class=6,  api_index=14
API_SET_PARAM_LEGACY: int = 0x070   # api_class=7,  api_index=0
API_GET_PARAM_LEGACY: int = 0x071   # api_class=7,  api_index=1
API_IDENTIFY: int = 0x076           # api_class=7,  api_index=6
API_FIRMWARE_QUERY: int = 0x098     # api_class=9,  api_index=8
API_USB_HEARTBEAT: int = 0x09A      # api_class=9,  api_index=10
API_NONRIO_HEARTBEAT: int = 0x0B2   # api_class=11, api_index=2

# Bitmask Oficial de Falhas (uint16 Faults / Sticky Faults)
FAULT_BIT_MAP: Dict[int, str] = {
    0: 'Brownout',
    1: 'Overcurrent',
    2: 'IWDTReset',
    3: 'MotorFault',
    4: 'SensorFault',
    5: 'Stall',
    6: 'EEPROMCRC',
    8: 'CANTX',
    9: 'CANRX',
    10: 'HasReset',
    11: 'DRVFault',
    12: 'OtherFault',
    13: 'SoftLimitFwd',
    14: 'SoftLimitRev',
    15: 'HardLimit',
}

_FRAME_STRUCT = struct.Struct('<I8s')
_SOCKETCAN_STRUCT = struct.Struct('=IB3x8s')


@dataclass(frozen=True)
class SparkMaxFrame:
    """Representação desempacotada de um quadro binário de 12 bytes do SPARK MAX."""

    header_u32: int
    cmd_type: int
    dev_type: int
    mfr: int
    api_class: int
    api_index: int
    api_10bit: int
    device_id: int
    payload: bytes


# ==============================================================================
# Helpers de Empacotamento e Desempacotamento (12 bytes Little-Endian)
# ==============================================================================
def make_api_10bit(api_class: int, api_index: int) -> int:
    """Combina api_class (6 bits) e api_index (4 bits) em identificador de 10 bits."""
    return ((api_class & 0x3F) << 4) | (api_index & 0x0F)


def split_api_10bit(api_10bit: int) -> Tuple[int, int]:
    """Separa identificador de API de 10 bits em (api_class, api_index)."""
    return ((api_10bit >> 4) & 0x3F, api_10bit & 0x0F)


def pack_header(
    api_class: int,
    api_index: int,
    dev_id: int = 0,
    dev_type: int = DEVICE_TYPE,
    mfr: int = MANUFACTURER,
    cmd_type: int = 0,
) -> int:
    """Constrói o header estendido uint32 de arbitragem do REV SPARK MAX."""
    return (
        ((cmd_type & 0x07) << 29)
        | ((dev_type & 0x1F) << 24)
        | ((mfr & 0xFF) << 16)
        | ((api_class & 0x3F) << 10)
        | ((api_index & 0x0F) << 6)
        | (dev_id & 0x3F)
    )


def unpack_header(header_u32: int) -> Tuple[int, int, int, int, int, int, int]:
    """
    Extrai campos do header uint32.
    Retorna: (cmd_type, dev_type, mfr, api_class, api_index, api_10bit, dev_id).
    """
    cmd_type = (header_u32 >> 29) & 0x07
    dev_type = (header_u32 >> 24) & 0x1F
    mfr = (header_u32 >> 16) & 0xFF
    api_class = (header_u32 >> 10) & 0x3F
    api_index = (header_u32 >> 6) & 0x0F
    api_10bit = make_api_10bit(api_class, api_index)
    dev_id = header_u32 & 0x3F
    return (cmd_type, dev_type, mfr, api_class, api_index, api_10bit, dev_id)


decode_header = unpack_header


def pack_frame(
    api_class: int,
    api_index: int,
    payload: bytes = b'\x00' * 8,
    device_id: int = 0,
    dev_type: int = DEVICE_TYPE,
    mfr: int = MANUFACTURER,
    cmd_type: int = 0,
) -> bytes:
    """Empacota um quadro binário completo de 12 bytes (`<I8s`)."""
    header_u32 = pack_header(
        api_class=api_class,
        api_index=api_index,
        dev_id=device_id,
        dev_type=dev_type,
        mfr=mfr,
        cmd_type=cmd_type,
    )
    payload_8 = (bytes(payload) + b'\x00' * 8)[:8]
    return _FRAME_STRUCT.pack(header_u32, payload_8)


def pack_frame_api(
    api_10bit: int,
    payload: bytes = b'\x00' * 8,
    device_id: int = 0,
    dev_type: int = DEVICE_TYPE,
    mfr: int = MANUFACTURER,
    cmd_type: int = 0,
) -> bytes:
    """Empacota quadro de 12 bytes a partir do código `api_10bit` combinado."""
    api_class, api_index = split_api_10bit(api_10bit)
    return pack_frame(
        api_class=api_class,
        api_index=api_index,
        payload=payload,
        device_id=device_id,
        dev_type=dev_type,
        mfr=mfr,
        cmd_type=cmd_type,
    )


def unpack_frame(frame: bytes) -> SparkMaxFrame:
    """Desempacota um quadro binário de 12 bytes em `SparkMaxFrame`."""
    if len(frame) != FRAME_SIZE:
        raise ValueError(f'Quadro SPARK MAX deve ter {FRAME_SIZE} bytes, recebido {len(frame)}.')
    header_u32, payload = _FRAME_STRUCT.unpack(frame)
    cmd_type, dev_type, mfr, api_class, api_index, api_10bit, dev_id = unpack_header(header_u32)
    return SparkMaxFrame(
        header_u32=header_u32,
        cmd_type=cmd_type,
        dev_type=dev_type,
        mfr=mfr,
        api_class=api_class,
        api_index=api_index,
        api_10bit=api_10bit,
        device_id=dev_id,
        payload=payload,
    )


def is_plausible_header_bytes(b0_to_b3: bytes) -> bool:
    """
    Verifica assinatura de bytes 2..3 do header Little-Endian para alinhamento de stream.
    Quadros REV SPARK MAX trazem mfr=0x05 e dev_type=0x02 (ou broadcast 0x00/0x00).
    """
    if len(b0_to_b3) < 4:
        return False
    mfr = b0_to_b3[2]
    dev_type = b0_to_b3[3] & 0x1F
    if mfr == MANUFACTURER and dev_type == DEVICE_TYPE:
        return True
    if mfr == 0x00 and dev_type == 0x00:
        return True
    return False


def extract_frames_from_buffer(rx_buffer: bytearray) -> Tuple[List[SparkMaxFrame], int]:
    """
    Extrai múltiplos quadros alinhados de 12 bytes a partir de `rx_buffer`,
    realinhando automaticamente caso haja bytes residuais/desalinhados no início.
    Retorna `(frames_decodificados, bytes_descartados)`.
    """
    frames: List[SparkMaxFrame] = []
    dropped = 0

    while len(rx_buffer) >= FRAME_SIZE:
        if is_plausible_header_bytes(rx_buffer[:4]):
            raw = bytes(rx_buffer[:FRAME_SIZE])
            del rx_buffer[:FRAME_SIZE]
            frames.append(unpack_frame(raw))
        else:
            # Procura próximo possível início de quadro válido
            realigned = False
            max_scan = len(rx_buffer) - 3
            for idx in range(1, max_scan):
                if rx_buffer[idx + 2] == MANUFACTURER and (rx_buffer[idx + 3] & 0x1F) == DEVICE_TYPE:
                    del rx_buffer[:idx]
                    dropped += idx
                    realigned = True
                    break
            if not realigned:
                keep = min(len(rx_buffer), 3)
                discard_count = len(rx_buffer) - keep
                if discard_count > 0:
                    del rx_buffer[:discard_count]
                    dropped += discard_count
                break

    return frames, dropped


# ==============================================================================
# Helpers SocketCAN (struct can_frame de 16 bytes: `=IB3x8s`)
# ==============================================================================
def pack_socketcan_frame(header_u32: int, payload: bytes) -> bytes:
    """
    Empacota um quadro SocketCAN estendido (29 bits) de 16 bytes (`=IB3x8s`).
    Aplica `CAN_EFF_FLAG` sobre `(header_u32 & CAN_EFF_MASK)` e preenche payload até 8 bytes.
    """
    raw_payload = bytes(payload)
    dlc = min(len(raw_payload), 8)
    payload_padded_to_8 = (raw_payload[:dlc] + (b'\x00' * 8))[:8]
    can_id = (int(header_u32) & CAN_EFF_MASK) | CAN_EFF_FLAG
    return _SOCKETCAN_STRUCT.pack(can_id, dlc, payload_padded_to_8)


def unpack_socketcan_frame(raw_16b: bytes) -> Optional[SparkMaxFrame]:
    """
    Desempacota um quadro SocketCAN de 16 bytes (`=IB3x8s`) em `SparkMaxFrame`.
    Ignora frames de erro (`CAN_ERR_FLAG`), RTR (`CAN_RTR_FLAG`), frames padrão 11-bit
    (`<= 0x7FF` sem `CAN_EFF_FLAG`) ou quadros que não sejam `DEV_TYPE=0x02 / MFR=0x05`.
    """
    if len(raw_16b) != SOCKETCAN_FRAME_SIZE:
        return None
    can_id, can_dlc, data = _SOCKETCAN_STRUCT.unpack(raw_16b)
    if (can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG)) != 0:
        return None
    if (can_id & CAN_EFF_FLAG) == 0 and can_id <= 0x7FF:
        return None
    header_u32 = can_id & CAN_EFF_MASK
    dlc = min(int(can_dlc), 8)
    cmd_type, dev_type, mfr, api_class, api_index, api_10bit, dev_id = decode_header(header_u32)
    if dev_type != DEVICE_TYPE or mfr != MANUFACTURER:
        return None
    return SparkMaxFrame(
        header_u32=header_u32,
        cmd_type=cmd_type,
        dev_type=dev_type,
        mfr=mfr,
        api_class=api_class,
        api_index=api_index,
        api_10bit=api_10bit,
        device_id=dev_id,
        payload=data[:dlc],
    )


def convert_serial_burst_to_socketcan(burst_bytes: bytes) -> List[bytes]:
    """
    Divide um burst serial concatenado (múltiplo de 12 bytes) em uma lista de
    quadros SocketCAN de 16 bytes prontos para envio em `AF_CAN`/`SOCK_RAW`.
    """
    raw = bytes(burst_bytes)
    if len(raw) % FRAME_SIZE != 0:
        raise ValueError(
            f'Burst serial SPARK MAX deve ser múltiplo de {FRAME_SIZE} bytes, recebido {len(raw)}.'
        )
    frames: List[bytes] = []
    for offset in range(0, len(raw), FRAME_SIZE):
        header_u32, payload = _FRAME_STRUCT.unpack_from(raw, offset)
        frames.append(pack_socketcan_frame(header_u32, payload))
    return frames


# ==============================================================================
# Construtores de Quadros de Comando (Raspberry Pi -> SPARK MAX)
# ==============================================================================
def build_usb_heartbeat_frame(enable: bool = True, device_id: int = 0) -> bytes:
    """
    USB Heartbeat (`API = 0x09A` / `api_class=9, api_index=10`).
    `data[0] = 1` habilita estágio de potência; `0` desabilita imediatamente.
    """
    payload = bytes([1 if enable else 0]) + (b'\x00' * 7)
    return pack_frame(api_class=9, api_index=10, payload=payload, device_id=device_id)


def build_nonrio_heartbeat_frame(enabled_mask: int = 0xFF) -> bytes:
    """
    Non-RIO Standalone Heartbeat (`API = 0x0B2` / `api_class=11, api_index=2`).
    Quando habilitado (`enabled_mask=0xFF`), envia `b'\\xff' * 8`;
    quando desabilitado (`enabled_mask=0`), envia `b'\\x00' * 8`.
    """
    if enabled_mask is False or enabled_mask == 0:
        payload = b'\x00' * 8
    elif enabled_mask is True or enabled_mask == 0xFF:
        payload = b'\xff' * 8
    else:
        payload = struct.pack('<Q', int(enabled_mask) & 0xFFFFFFFFFFFFFFFF)
    return pack_frame(
        api_class=11,
        api_index=2,
        payload=payload,
        device_id=0,
        dev_type=DEVICE_TYPE,
        mfr=MANUFACTURER,
    )


def build_velocity_frame(
    rpm: float,
    device_id: int = 0,
    pid_slot: int = 0,
    arb_ff_mv: int = 0,
) -> bytes:
    """
    Setpoint de velocidade em malha fechada interna (`API = 0x012` / `api_class=1, api_index=2`).
    Payload `<fhBB`: float32 RPM, int16 arb_ff_mv, uint8 pid_slot, uint8 reservado (0).
    """
    safe_rpm = float(rpm) if math.isfinite(rpm) else 0.0
    ff_clamped = max(-32768, min(32767, int(arb_ff_mv)))
    payload = struct.pack('<fhBB', safe_rpm, ff_clamped, int(pid_slot) & 0xFF, 0)
    return pack_frame(api_class=1, api_index=2, payload=payload, device_id=device_id)


def build_duty_cycle_frame(duty: float, device_id: int = 0) -> bytes:
    """
    Setpoint de Duty Cycle em malha aberta (`API = 0x002` / `api_class=0, api_index=2`).
    `duty` limitado a `[-1.0, +1.0]` em `float32` nos bytes `0..3`.
    """
    safe_duty = float(duty) if math.isfinite(duty) else 0.0
    safe_duty = max(-1.0, min(1.0, safe_duty))
    payload = struct.pack('<f4x', safe_duty)
    return pack_frame(api_class=0, api_index=2, payload=payload, device_id=device_id)


def build_clear_faults_frame(device_id: int = 0) -> bytes:
    """Limpa Sticky Faults nos controladores (`API = 0x06E` / `api_class=6, api_index=14`)."""
    return pack_frame(api_class=6, api_index=14, payload=b'\x00' * 8, device_id=device_id)


def build_identify_frame(device_id: int = 0) -> bytes:
    """Faz piscar o LED de identificação do SPARK MAX (`API = 0x076` / `api_class=7, api_index=6`)."""
    return pack_frame(api_class=7, api_index=6, payload=b'\x00' * 8, device_id=device_id)


def build_status_period_frame(status_idx: int, period_ms: int, device_id: int = 0) -> bytes:
    """
    Configura taxa de envio do `Periodic Status <status_idx>` (`api_class=6, api_index=status_idx`).
    `period_ms` (`uint16`) empacotado em `data[0:2]`.
    """
    clamped_ms = max(1, min(65535, int(period_ms)))
    payload = struct.pack('<H6x', clamped_ms)
    return pack_frame(
        api_class=6,
        api_index=int(status_idx) & 0x0F,
        payload=payload,
        device_id=device_id,
    )


def build_get_param_legacy_frame(param_id: int = 0, device_id: int = 0) -> bytes:
    """Consulta parâmetro de configuração (`API = 0x071` / `api_class=7, api_index=1`)."""
    payload = bytes([int(param_id) & 0xFF]) + (b'\x00' * 7)
    return pack_frame(api_class=7, api_index=1, payload=payload, device_id=device_id)


def build_firmware_query_frame(device_id: int = 0) -> bytes:
    """Consulta versão de firmware do SPARK MAX (`API = 0x098` / `api_class=9, api_index=8`)."""
    return pack_frame(api_class=9, api_index=8, payload=b'\x00' * 8, device_id=device_id)


# ==============================================================================
# Decodificadores de Periodic Status e Diagnóstico (SPARK MAX -> Raspberry Pi)
# ==============================================================================
def decode_fault_flags(mask: int) -> List[str]:
    """Decodifica bitmask uint16 de falhas em lista ordenada de nomes legíveis."""
    m = int(mask) & 0xFFFF
    return [name for bit, name in FAULT_BIT_MAP.items() if (m >> bit) & 1]


def decode_periodic_status_0(payload: bytes) -> Dict[str, Any]:
    """
    Decodifica `Periodic Status 0` (`API = 0x060`):
      - `duty_cycle`: `int16(d[0:2]) / 32768.0`
      - `faults_mask`: `uint16(d[2:4])`
      - `sticky_faults_mask`: `uint16(d[4:6])`
      - `inverted`: `bool((d[6] >> 1) & 1)`
      - `idle_mode`: `'BRAKE'` se `((d[7] >> 1) & 1)` senão `'COAST'`
    """
    if len(payload) < 8:
        raise ValueError('Payload Periodic Status 0 requer 8 bytes.')
    applied_raw, faults_mask, sticky_faults_mask = struct.unpack_from('<hHH', payload, 0)
    duty_cycle = applied_raw / 32768.0
    inverted = bool((payload[6] >> 1) & 1)
    idle_mode = 'BRAKE' if ((payload[7] >> 1) & 1) else 'COAST'
    return {
        'duty_cycle': duty_cycle,
        'faults_mask': faults_mask,
        'sticky_faults_mask': sticky_faults_mask,
        'inverted': inverted,
        'idle_mode': idle_mode,
        'active_faults': decode_fault_flags(faults_mask),
        'sticky_faults': decode_fault_flags(sticky_faults_mask),
    }


def decode_periodic_status_1(payload: bytes) -> Dict[str, Any]:
    """
    Decodifica `Periodic Status 1` (`API = 0x061`):
      - `actual_rpm`: `float32(d[0:4])`
      - `temperature_c`: `float(d[4])`
      - `bus_voltage_v`: `(uint16(d[5:7]) & 0x0FFF) / 128.0`
      - `current_a`: `(uint16(d[6:8]) >> 4) / 32.0`
    """
    if len(payload) < 8:
        raise ValueError('Payload Periodic Status 1 requer 8 bytes.')
    raw_rpm = struct.unpack_from('<f', payload, 0)[0]
    actual_rpm = float(raw_rpm) if math.isfinite(raw_rpm) else 0.0
    temperature_c = float(payload[4])
    vbus_u16 = struct.unpack_from('<H', payload, 5)[0]
    curr_u16 = struct.unpack_from('<H', payload, 6)[0]
    bus_voltage_v = (vbus_u16 & 0x0FFF) / 128.0
    current_a = (curr_u16 >> 4) / 32.0
    return {
        'actual_rpm': actual_rpm,
        'temperature_c': temperature_c,
        'bus_voltage_v': bus_voltage_v,
        'current_a': current_a,
    }


def decode_periodic_status_2(payload: bytes) -> Dict[str, Any]:
    """
    Decodifica `Periodic Status 2` (`API = 0x062`):
      - `position_rot`: `float32(d[0:4])`
      - `i_accum`: `int32(d[4:8]) / 1000.0`
    """
    if len(payload) < 8:
        raise ValueError('Payload Periodic Status 2 requer 8 bytes.')
    raw_pos, raw_iaccum = struct.unpack_from('<fi', payload, 0)
    position_rot = float(raw_pos) if math.isfinite(raw_pos) else 0.0
    i_accum = raw_iaccum / 1000.0
    return {
        'position_rot': position_rot,
        'i_accum': i_accum,
    }


def decode_firmware_payload(payload: bytes) -> Optional[str]:
    """Decodifica resposta de versão de firmware (`API = 0x098`) se válida."""
    if len(payload) < 5 or payload[0] == 0:
        return None
    major = payload[0]
    minor = payload[1]
    build = (payload[2] << 8) | payload[3]
    return f'{major}.{minor}.{build}'


def decode_frame(frame: SparkMaxFrame) -> Optional[Dict[str, Any]]:
    """Decodifica automaticamente quadros conhecidos de telemetria/diagnóstico."""
    if frame.api_10bit == API_PERIODIC_STATUS_0:
        res = decode_periodic_status_0(frame.payload)
        res['type'] = 'status_0'
        res['device_id'] = frame.device_id
        return res
    if frame.api_10bit == API_PERIODIC_STATUS_1:
        res = decode_periodic_status_1(frame.payload)
        res['type'] = 'status_1'
        res['device_id'] = frame.device_id
        return res
    if frame.api_10bit == API_PERIODIC_STATUS_2:
        res = decode_periodic_status_2(frame.payload)
        res['type'] = 'status_2'
        res['device_id'] = frame.device_id
        return res
    if frame.api_10bit == API_FIRMWARE_QUERY:
        fw = decode_firmware_payload(frame.payload)
        return {
            'type': 'firmware',
            'device_id': frame.device_id,
            'firmware': fw,
        }
    if frame.api_10bit == API_GET_PARAM_LEGACY:
        val_u32 = struct.unpack_from('<I', frame.payload, 0)[0]
        return {
            'type': 'param_legacy',
            'device_id': frame.device_id,
            'value_u32': val_u32,
        }
    return None


# ==============================================================================
# Cinemática Pura REV NEO v1.1 + Caixa de Redução
# ==============================================================================
def wheel_rad_s_to_motor_rpm(rad_s: float, gear_ratio: float) -> float:
    """Converte velocidade angular da roda (rad/s) em rotação do rotor NEO (RPM)."""
    return (float(rad_s) * 60.0 / (2.0 * math.pi)) * float(gear_ratio)


def motor_rpm_to_wheel_rad_s(rpm: float, gear_ratio: float) -> float:
    """Converte rotação do rotor NEO (RPM) em velocidade angular da roda (rad/s)."""
    gr = float(gear_ratio)
    if abs(gr) < 1e-9:
        return 0.0
    return (float(rpm) / gr) * (2.0 * math.pi / 60.0)


def motor_rot_to_wheel_rad(rot: float, gear_ratio: float) -> float:
    """Converte rotações acumuladas do rotor NEO em deslocamento angular da roda (rad)."""
    gr = float(gear_ratio)
    if abs(gr) < 1e-9:
        return 0.0
    return (float(rot) / gr) * (2.0 * math.pi)
