#!/usr/bin/env python3
"""
Sonda de Bancada libusb-1.0 / USB-Serial para Controladores REV Robotics SPARK MAX (FW 24.0.x).

Permite testar diretamente na Raspberry Pi (com rodas suspensas no cavalete!):
  1) --scan: Detecta interfaces USB nativas via libusb-1.0 (VID=0483 PID=a30e -> usb:<bus>:<addr>)
     e portas /dev/ttyACM* (VID=0483 PID=5740), descobre o CAN ID de cada
     controlador e exibe telemetria ao vivo (Vbus, Temp, Corrente, RPM, Pos, Faults).
  2) --spin-rpm <RPM> --seconds <S> --can-id <ID>: Envia Heartbeat + Setpoint RPM com
     parada garantida no bloco finally.
"""

import argparse
import os
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

# Permite importar agv_hardware diretamente do repositorio sem depender de colcon
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
_HW_PKG_DIR = os.path.join(_REPO_ROOT, 'src', 'agv_hardware')
if _HW_PKG_DIR not in sys.path:
    sys.path.insert(0, _HW_PKG_DIR)

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None  # type: ignore[assignment]

from agv_hardware.sparkmax_libusb import (  # noqa: E402
    HAS_LIBUSB,
    LibUsbSparkMaxTransport,
    enumerate_sparkmax_usb_devices,
)
from agv_hardware.sparkmax_protocol import (  # noqa: E402
    API_PERIODIC_STATUS_0,
    API_PERIODIC_STATUS_1,
    API_PERIODIC_STATUS_2,
    SPARKMAX_PID,
    SPARKMAX_VID,
    SparkMaxFrame,
    build_nonrio_heartbeat_frame,
    build_usb_heartbeat_frame,
    build_velocity_frame,
    decode_periodic_status_0,
    decode_periodic_status_1,
    decode_periodic_status_2,
    extract_frames_from_buffer,
)

SPARKMAX_LIBUSB_PID: int = 0xA30E
SPARKMAX_SERIAL_PIDS = (SPARKMAX_PID, SPARKMAX_LIBUSB_PID)


def find_sparkmax_libusb_devices() -> List[str]:
    """Lista controladores REV SPARK MAX (0483:a30e) acessiveis via libusb-1.0."""
    if not HAS_LIBUSB:
        return []
    return enumerate_sparkmax_usb_devices(vid=SPARKMAX_VID, pid=SPARKMAX_LIBUSB_PID)


def find_sparkmax_ports() -> List[str]:
    """Lista portas /dev/ttyACM* compativeis com REV SPARK MAX legado (0483:5740)."""
    if serial is None:
        return []
    ports: List[str] = []
    for info in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
        if info.vid == SPARKMAX_VID and info.pid in SPARKMAX_SERIAL_PIDS:
            ports.append(info.device)
    return ports


def _new_telemetry_bucket(transport_name: str, can_id: Optional[int] = None) -> Dict[str, Any]:
    return {
        'port': transport_name,
        'can_id': can_id,
        'p0': {},
        'p1': {},
        'p2': {},
        'frames': 0,
    }


def _update_telemetry(bucket: Dict[str, Any], fr: SparkMaxFrame) -> None:
    bucket['frames'] += 1
    if bucket['can_id'] is None and fr.device_id > 0:
        bucket['can_id'] = fr.device_id
    if fr.api_10bit == API_PERIODIC_STATUS_0:
        bucket['p0'] = decode_periodic_status_0(fr.payload)
    elif fr.api_10bit == API_PERIODIC_STATUS_1:
        bucket['p1'] = decode_periodic_status_1(fr.payload)
    elif fr.api_10bit == API_PERIODIC_STATUS_2:
        bucket['p2'] = decode_periodic_status_2(fr.payload)


def probe_libusb_device(port_name: str, duration_s: float = 0.6) -> List[Dict[str, Any]]:
    """Sonda um dispositivo USB SPARK MAX (0483:a30e) via libusb-1.0."""
    if not HAS_LIBUSB:
        raise RuntimeError('libusb-1.0 nao disponivel no sistema.')

    buckets: Dict[int, Dict[str, Any]] = {}
    transport = LibUsbSparkMaxTransport(port_name, vid=SPARKMAX_VID, pid=SPARKMAX_LIBUSB_PID)
    try:
        transport.write_12b_burst(build_usb_heartbeat_frame(enable=False, device_id=0))
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            frames = transport.drain_frames()
            if frames:
                for fr in frames:
                    if fr.device_id <= 0:
                        continue
                    bucket = buckets.setdefault(
                        fr.device_id,
                        _new_telemetry_bucket(port_name, can_id=fr.device_id),
                    )
                    _update_telemetry(bucket, fr)
            else:
                time.sleep(0.01)
    finally:
        transport.close()

    if not buckets:
        return [_new_telemetry_bucket(port_name)]
    return [buckets[cid] for cid in sorted(buckets)]


def probe_port(port: str, duration_s: float = 0.6) -> Dict[str, Any]:
    """Sonda uma porta serial USB-CDC (/dev/ttyACM*) do SPARK MAX."""
    if serial is None:
        raise RuntimeError('pyserial nao instalado! Instale com: pip3 install pyserial')
    state = _new_telemetry_bucket(port)
    rx = bytearray()
    with serial.Serial(port, baudrate=115200, timeout=0.02) as ser:
        ser.reset_input_buffer()
        # Envia heartbeat desabilitado apenas para despertar frames/identificacao sem girar motor
        ser.write(build_usb_heartbeat_frame(enable=False, device_id=0))
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            waiting = ser.in_waiting
            if waiting > 0:
                rx.extend(ser.read(waiting))
                frames, _ = extract_frames_from_buffer(rx)
                for fr in frames:
                    _update_telemetry(state, fr)
            else:
                time.sleep(0.01)
    return state


def _print_telemetry_bucket(info: Dict[str, Any]) -> None:
    p0, p1, p2 = info['p0'], info['p1'], info['p2']
    cid = info['can_id'] if info['can_id'] is not None else '?'
    print(f'--- Interface/Porta: {info["port"]} | CAN ID: {cid} | Quadros recebidos: {info["frames"]} ---')
    print(
        f'  Vbus: {p1.get("bus_voltage_v", 0.0):.2f} V | '
        f'Corrente: {p1.get("current_a", 0.0):.2f} A | '
        f'Temp: {p1.get("temperature_c", 0.0):.1f} C'
    )
    print(
        f'  RPM: {p1.get("actual_rpm", 0.0):.1f} | '
        f'Pos: {p2.get("position_rot", 0.0):.3f} rot | '
        f'Duty: {p0.get("duty_cycle", 0.0) * 100.0:.1f}% | '
        f'Idle: {p0.get("idle_mode", "?")}'
    )
    print(
        f'  Faults: {p0.get("active_faults", [])} | '
        f'Sticky: {p0.get("sticky_faults", [])}\n'
    )


def run_scan() -> int:
    usb_devices = find_sparkmax_libusb_devices()
    serial_ports = find_sparkmax_ports()

    if not usb_devices and not serial_ports:
        print('[AVISO] Nenhum REV SPARK MAX encontrado via libusb-1.0 (0483:a30e) ou /dev/ttyACM* (0483:5740).')
        if not HAS_LIBUSB:
            print('        Biblioteca libusb-1.0 nao encontrada (instale libusb-1.0-0).')
        print('        Verifique os cabos USB-C, alimentacao 12V e regra 99-agv-devices.rules.')
        return 1

    detected_desc: List[str] = []
    if usb_devices:
        detected_desc.append(f'libusb={", ".join(usb_devices)}')
    if serial_ports:
        detected_desc.append(f'Serial={", ".join(serial_ports)}')
    print(f'[OK] Interfaces SPARK MAX detectadas: {" | ".join(detected_desc)}\n')

    for dev_name in usb_devices:
        try:
            for info in probe_libusb_device(dev_name):
                _print_telemetry_bucket(info)
        except Exception as exc:
            print(f'--- Interface/Porta: {dev_name} | ERRO ao sondar libusb: {exc} ---\n')

    for port in serial_ports:
        try:
            _print_telemetry_bucket(probe_port(port))
        except Exception as exc:
            print(f'--- Interface/Porta: {port} | ERRO ao sondar Serial: {exc} ---\n')

    return 0


class _LibUsbTransport:
    def __init__(self, port_name: str) -> None:
        if not HAS_LIBUSB:
            raise RuntimeError('libusb-1.0 nao disponivel no sistema.')
        self.port_name = port_name
        self._dev: Optional[LibUsbSparkMaxTransport] = None

    def __enter__(self) -> '_LibUsbTransport':
        self._dev = LibUsbSparkMaxTransport(self.port_name, vid=SPARKMAX_VID, pid=SPARKMAX_LIBUSB_PID)
        return self

    def __exit__(self, *args: Any) -> None:
        if self._dev is not None:
            try:
                self._dev.close()
            finally:
                self._dev = None

    def send_frame(self, frame_12b: bytes) -> None:
        assert self._dev is not None
        self._dev.write_12b_burst(frame_12b)

    def drain_frames(self) -> List[SparkMaxFrame]:
        assert self._dev is not None
        return self._dev.drain_frames()


class _SerialTransport:
    def __init__(self, port: str) -> None:
        if serial is None:
            raise RuntimeError('pyserial nao instalado! Instale com: pip3 install pyserial')
        self.port = port
        self._ser: Any = None
        self._rx = bytearray()

    def __enter__(self) -> '_SerialTransport':
        self._ser = serial.Serial(self.port, baudrate=115200, timeout=0.01)
        return self

    def __exit__(self, *args: Any) -> None:
        if self._ser is not None:
            self._ser.close()
            self._ser = None

    def send_frame(self, frame_12b: bytes) -> None:
        self._ser.write(frame_12b)

    def drain_frames(self) -> List[SparkMaxFrame]:
        if self._ser.in_waiting <= 0:
            return []
        self._rx.extend(self._ser.read(self._ser.in_waiting))
        frames, _ = extract_frames_from_buffer(self._rx)
        return frames


def _resolve_spin_target(
    target_can_id: Optional[int],
    target_port: Optional[str],
) -> Optional[Tuple[str, str, int]]:
    """Retorna (kind['libusb'|'serial'], dev_name, can_id) ou None."""
    if target_port:
        if target_port.startswith('usb:'):
            for info in probe_libusb_device(target_port, duration_s=0.4):
                cid = info['can_id'] or 0
                if target_can_id is None or cid == target_can_id:
                    return ('libusb', target_port, target_can_id if target_can_id is not None else cid)
            if target_can_id is not None:
                return ('libusb', target_port, target_can_id)
            return None

        info = probe_port(target_port, duration_s=0.4)
        cid = info['can_id'] or 0
        if target_can_id is None or cid == target_can_id:
            return ('serial', target_port, cid)
        return None

    for dev_name in find_sparkmax_libusb_devices():
        for info in probe_libusb_device(dev_name, duration_s=0.4):
            cid = info['can_id'] or 0
            if cid > 0 and (target_can_id is None or cid == target_can_id):
                return ('libusb', dev_name, cid)

    for port in find_sparkmax_ports():
        info = probe_port(port, duration_s=0.4)
        cid = info['can_id'] or 0
        if target_can_id is None or cid == target_can_id:
            return ('serial', port, cid)

    return None


def run_spin(rpm: float, seconds: float, target_can_id: Optional[int], target_port: Optional[str]) -> int:
    usb_devices = find_sparkmax_libusb_devices()
    serial_ports = find_sparkmax_ports()

    if not target_port and not usb_devices and not serial_ports:
        print('[ERRO] Nenhum dispositivo libusb-1.0 (0483:a30e) ou porta serial SPARK MAX (0483:5740) encontrado.')
        return 1

    resolved = _resolve_spin_target(target_can_id, target_port)
    if resolved is None:
        print(
            f'[ERRO] Nenhum SPARK MAX com CAN ID={target_can_id} encontrado '
            f'(libusb={usb_devices}, Serial={serial_ports}, alvo={target_port}).'
        )
        return 1

    kind, dev_name, chosen_cid = resolved
    print(f'[TESTE] Girando {dev_name} [{kind.upper()}] (CAN ID={chosen_cid}) a {rpm:.1f} RPM por {seconds:.1f}s...')

    transport: Any = _LibUsbTransport(dev_name) if kind == 'libusb' else _SerialTransport(dev_name)
    with transport as link:
        try:
            t_end = time.monotonic() + seconds
            last_print = 0.0
            p1: Dict[str, Any] = {}
            while time.monotonic() < t_end:
                link.send_frame(build_usb_heartbeat_frame(enable=True, device_id=chosen_cid))
                link.send_frame(build_nonrio_heartbeat_frame(enabled_mask=0xFF))
                link.send_frame(build_velocity_frame(rpm=rpm, device_id=chosen_cid, pid_slot=0))

                for fr in link.drain_frames():
                    if (chosen_cid == 0 or fr.device_id == chosen_cid) and fr.api_10bit == API_PERIODIC_STATUS_1:
                        p1 = decode_periodic_status_1(fr.payload)

                now = time.monotonic()
                if now - last_print >= 0.25 and p1:
                    last_print = now
                    print(
                        f'  RPM={p1.get("actual_rpm", 0.0):7.1f} | '
                        f'I={p1.get("current_a", 0.0):5.2f}A | '
                        f'Vbus={p1.get("bus_voltage_v", 0.0):5.2f}V | '
                        f'Temp={p1.get("temperature_c", 0.0):4.1f}C'
                    )
                time.sleep(0.02)
        finally:
            # Parada segura garantida mesmo com Ctrl+C
            for _ in range(3):
                try:
                    link.send_frame(build_velocity_frame(rpm=0.0, device_id=chosen_cid, pid_slot=0))
                    link.send_frame(build_usb_heartbeat_frame(enable=False, device_id=chosen_cid))
                    link.send_frame(build_nonrio_heartbeat_frame(enabled_mask=0))
                except Exception:
                    pass
                time.sleep(0.02)
            print('[OK] Motor parado e Heartbeat desabilitado com seguranca.')
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='Sonda libusb-1.0 / USB-Serial REV SPARK MAX (AGV Eletron)')
    parser.add_argument('--scan', action='store_true', help='Escaneia libusb-1.0 (0483:a30e) e portas 0483:5740')
    parser.add_argument('--spin-rpm', type=float, default=None, help='Velocidade de teste em RPM do motor')
    parser.add_argument('--seconds', type=float, default=2.0, help='Duracao do teste --spin-rpm (padrao 2.0s)')
    parser.add_argument('--can-id', type=int, default=None, help='CAN ID alvo (1=Esquerdo, 2=Direito)')
    parser.add_argument('--port', type=str, default=None, help='Porta libusb (ex: usb:1:4) ou serial (ex: /dev/ttyACM0)')
    args = parser.parse_args()

    if args.spin_rpm is not None:
        return run_spin(args.spin_rpm, max(0.2, min(10.0, args.seconds)), args.can_id, args.port)
    return run_scan()


if __name__ == '__main__':
    sys.exit(main())
