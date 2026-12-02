#!/usr/bin/env python3
"""
Sonda de Bancada USB-Serial para Controladores REV Robotics SPARK MAX (Firmware 24.0.x).

Permite testar diretamente na Raspberry Pi (com rodas suspensas no cavalete!):
  1) --scan: Lista todas as portas /dev/ttyACM* (VID 0483 : PID 5740), descobre o CAN ID
     de cada controlador e exibe telemetria ao vivo (Vbus, Temp, Corrente, RPM, Pos, Faults).
  2) --spin-rpm <RPM> --seconds <S> --can-id <ID>: Envia Heartbeat + Setpoint RPM com
     parada garantida no bloco finally.
"""

import argparse
import os
import sys
import time
from typing import Any, Dict, List, Optional

# Permite importar sparkmax_protocol diretamente do repositorio sem depender de colcon
_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
_HW_PKG_DIR = os.path.join(_REPO_ROOT, 'src', 'agv_hardware')
if _HW_PKG_DIR not in sys.path:
    sys.path.insert(0, _HW_PKG_DIR)

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print('[ERRO] pyserial nao encontrado! Instale com: pip3 install pyserial')
    sys.exit(1)

from agv_hardware.sparkmax_protocol import (  # noqa: E402
    API_PERIODIC_STATUS_0,
    API_PERIODIC_STATUS_1,
    API_PERIODIC_STATUS_2,
    SPARKMAX_PID,
    SPARKMAX_VID,
    build_nonrio_heartbeat_frame,
    build_usb_heartbeat_frame,
    build_velocity_frame,
    decode_periodic_status_0,
    decode_periodic_status_1,
    decode_periodic_status_2,
    extract_frames_from_buffer,
)


def find_sparkmax_ports() -> List[str]:
    ports: List[str] = []
    for info in sorted(serial.tools.list_ports.comports(), key=lambda p: p.device):
        if info.vid == SPARKMAX_VID and info.pid == SPARKMAX_PID:
            ports.append(info.device)
    return ports


def probe_port(port: str, duration_s: float = 0.6) -> Dict[str, Any]:
    state: Dict[str, Any] = {
        'port': port,
        'can_id': None,
        'p0': {},
        'p1': {},
        'p2': {},
        'frames': 0,
    }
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
                    state['frames'] += 1
                    if state['can_id'] is None and fr.device_id > 0:
                        state['can_id'] = fr.device_id
                    if fr.api_10bit == API_PERIODIC_STATUS_0:
                        state['p0'] = decode_periodic_status_0(fr.payload)
                    elif fr.api_10bit == API_PERIODIC_STATUS_1:
                        state['p1'] = decode_periodic_status_1(fr.payload)
                    elif fr.api_10bit == API_PERIODIC_STATUS_2:
                        state['p2'] = decode_periodic_status_2(fr.payload)
            else:
                time.sleep(0.01)
    return state


def run_scan() -> int:
    ports = find_sparkmax_ports()
    if not ports:
        print('[AVISO] Nenhum REV SPARK MAX (VID=0483, PID=5740) encontrado em /dev/ttyACM*.')
        print('        Verifique os cabos USB-C, alimentacao 12V e regra 99-agv-devices.rules.')
        return 1

    print(f'[OK] {len(ports)} controlador(es) SPARK MAX detectado(s): {", ".join(ports)}\n')
    for port in ports:
        info = probe_port(port)
        p0, p1, p2 = info['p0'], info['p1'], info['p2']
        cid = info['can_id'] if info['can_id'] is not None else '?'
        print(f'--- Porta: {port} | CAN ID: {cid} | Quadros recebidos: {info["frames"]} ---')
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
    return 0


def run_spin(rpm: float, seconds: float, target_can_id: Optional[int], target_port: Optional[str]) -> int:
    ports = [target_port] if target_port else find_sparkmax_ports()
    if not ports:
        print('[ERRO] Nenhuma porta SPARK MAX encontrada.')
        return 1

    chosen_port: Optional[str] = None
    chosen_cid: int = 0
    for p in ports:
        info = probe_port(p, duration_s=0.4)
        cid = info['can_id'] or 0
        if target_can_id is None or cid == target_can_id:
            chosen_port = p
            chosen_cid = cid
            break

    if not chosen_port:
        print(f'[ERRO] Nenhum SPARK MAX com CAN ID={target_can_id} encontrado nas portas {ports}.')
        return 1

    print(f'[TESTE] Girando {chosen_port} (CAN ID={chosen_cid}) a {rpm:.1f} RPM por {seconds:.1f}s...')
    rx = bytearray()
    with serial.Serial(chosen_port, baudrate=115200, timeout=0.01) as ser:
        try:
            t_end = time.monotonic() + seconds
            last_print = 0.0
            p1: Dict[str, Any] = {}
            while time.monotonic() < t_end:
                ser.write(build_usb_heartbeat_frame(enable=True, device_id=chosen_cid))
                ser.write(build_nonrio_heartbeat_frame(enabled_mask=0xFF))
                ser.write(build_velocity_frame(rpm=rpm, device_id=chosen_cid, pid_slot=0))

                if ser.in_waiting > 0:
                    rx.extend(ser.read(ser.in_waiting))
                    frames, _ = extract_frames_from_buffer(rx)
                    for fr in frames:
                        if fr.api_10bit == API_PERIODIC_STATUS_1:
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
                ser.write(build_velocity_frame(rpm=0.0, device_id=chosen_cid, pid_slot=0))
                ser.write(build_usb_heartbeat_frame(enable=False, device_id=chosen_cid))
                ser.write(build_nonrio_heartbeat_frame(enabled_mask=0))
                time.sleep(0.02)
            print('[OK] Motor parado e Heartbeat desabilitado com seguranca.')
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='Sonda USB-Serial REV SPARK MAX (AGV Eletron)')
    parser.add_argument('--scan', action='store_true', help='Escaneia portas 0483:5740 e mostra telemetria')
    parser.add_argument('--spin-rpm', type=float, default=None, help='Velocidade de teste em RPM do motor')
    parser.add_argument('--seconds', type=float, default=2.0, help='Duracao do teste --spin-rpm (padrao 2.0s)')
    parser.add_argument('--can-id', type=int, default=None, help='CAN ID alvo (1=Esquerdo, 2=Direito)')
    parser.add_argument('--port', type=str, default=None, help='Porta serial especifica (ex: /dev/ttyACM0)')
    args = parser.parse_args()

    if args.spin_rpm is not None:
        return run_spin(args.spin_rpm, max(0.2, min(10.0, args.seconds)), args.can_id, args.port)
    return run_scan()


if __name__ == '__main__':
    sys.exit(main())
