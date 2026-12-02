#!/usr/bin/env python3
"""
Nó Driver Direto Dual REV SPARK MAX USB-C (`sparkmax_driver`) para Raspberry Pi.

Responsabilidades:
  1. Gerencia 2 conexões USB-C simultâneas (`0483:5740`, ex: `/dev/ttyACM0` e `/dev/ttyACM1`)
     para controle em malha fechada de velocidade de 2 motores Brushless REV NEO v1.1.
  2. Auto-associa cada porta ao motor correto (`left_can_id: 1`, `right_can_id: 2`) lendo o
     campo `device_id` dos quadros `Periodic Status 0/1/2`, com fallback determinístico ordenado
     em caso de IDs duplicados ou zerados.
  3. Reconexão automática não-bloqueante em thread dedicada a cada 1.0 s em caso de queda USB.
  4. Loop determinístico a 50 Hz (20 ms) com bloqueio imediato de segurança (0.0 RPM + suspensão
     do Heartbeat habilitador) em E-Stop da ESP32, `/cmd_vel_emergency` ou falha térmica.
  5. Calcula `/odom` + TF `odom -> base_link` + `/joint_states` a partir de `position_rot`
     (com fallback suave sem dupla contagem para `actual_rpm`), JAMAIS publicando odometria
     falsa quando desconectado ou sem telemetria > 250 ms.
  6. Publica `/agv/motors_telemetry` (20 Hz), `/agv/battery_voltage` (10 Hz) e
     `/agv/hardware_status` (5 Hz), além dos serviços `/agv/reset_emergency`,
     `/agv/clear_motor_faults`, `/agv/identify_left_motor` e `/agv/identify_right_motor`.
"""

from dataclasses import dataclass, field
import json
import math
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

try:
    import serial
    import serial.tools.list_ports
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False

try:
    from agv_hardware.sparkmax_protocol import (
        API_PERIODIC_STATUS_0,
        API_PERIODIC_STATUS_1,
        API_PERIODIC_STATUS_2,
        NEO_KT_NM_PER_A,
        SPARKMAX_PID,
        SPARKMAX_VID,
        SparkMaxFrame,
        build_clear_faults_frame,
        build_firmware_query_frame,
        build_get_param_legacy_frame,
        build_identify_frame,
        build_nonrio_heartbeat_frame,
        build_status_period_frame,
        build_usb_heartbeat_frame,
        build_velocity_frame,
        decode_frame,
        extract_frames_from_buffer,
        motor_rot_to_wheel_rad,
        motor_rpm_to_wheel_rad_s,
        wheel_rad_s_to_motor_rpm,
    )
except ImportError:
    from .sparkmax_protocol import (  # type: ignore
        API_PERIODIC_STATUS_0,
        API_PERIODIC_STATUS_1,
        API_PERIODIC_STATUS_2,
        NEO_KT_NM_PER_A,
        SPARKMAX_PID,
        SPARKMAX_VID,
        SparkMaxFrame,
        build_clear_faults_frame,
        build_firmware_query_frame,
        build_get_param_legacy_frame,
        build_identify_frame,
        build_nonrio_heartbeat_frame,
        build_status_period_frame,
        build_usb_heartbeat_frame,
        build_velocity_frame,
        decode_frame,
        extract_frames_from_buffer,
        motor_rot_to_wheel_rad,
        motor_rpm_to_wheel_rad_s,
        wheel_rad_s_to_motor_rpm,
    )


def _safe_float(val: float, digits: int = 4) -> float:
    if not math.isfinite(val):
        return 0.0
    return round(float(val), digits)


def _euler_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    half_yaw = yaw * 0.5
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


@dataclass
class MotorChannel:
    """Estado completo e telemetria individual de um controlador REV SPARK MAX."""

    side: str
    expected_can_id: int
    detected_can_id: int
    port: str = ''
    ser: Optional[Any] = None
    rx_buffer: bytearray = field(default_factory=bytearray)
    connected: bool = False
    firmware: str = '24.0.x'

    # Comandos e cinemática
    target_rpm: float = 0.0
    actual_rpm: float = 0.0
    target_wheel_rad_s: float = 0.0
    actual_wheel_rad_s: float = 0.0
    wheel_speed_m_s: float = 0.0

    # Posição acumulada e odometria
    position_rot: float = 0.0
    prev_position_rot: Optional[float] = None
    has_position_rx: bool = False
    position_updated_cycle: bool = False
    wheel_pos_rad: float = 0.0
    wheel_distance_m: float = 0.0

    # Elétrica, térmica e PID interno
    duty_cycle: float = 0.0
    bus_voltage_v: float = 0.0
    applied_voltage_v: float = 0.0
    current_a: float = 0.0
    power_w: float = 0.0
    temperature_c: float = 0.0
    torque_nm: float = 0.0
    i_accum: float = 0.0
    inverted: bool = False
    idle_mode: str = 'BRAKE'

    # Falhas
    faults_mask: int = 0
    sticky_faults_mask: int = 0
    active_faults: List[str] = field(default_factory=list)
    sticky_faults: List[str] = field(default_factory=list)

    # Timestamps monotônicos
    last_rx_mono: float = 0.0
    last_status2_mono: float = 0.0
    last_warn_mono: float = 0.0

    def mark_disconnected(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.connected = False
        self.port = ''
        self.rx_buffer.clear()
        self.prev_position_rot = None
        self.position_updated_cycle = False
        self.actual_rpm = 0.0
        self.actual_wheel_rad_s = 0.0
        self.wheel_speed_m_s = 0.0
        self.duty_cycle = 0.0
        self.applied_voltage_v = 0.0
        self.current_a = 0.0
        self.power_w = 0.0
        self.torque_nm = 0.0


@dataclass
class _ProbedPort:
    port_name: str
    ser: Any
    rx_buffer: bytearray
    discovered_can_id: Optional[int]
    firmware: Optional[str]
    frames: List[SparkMaxFrame]


class SparkMaxDriverNode(Node):
    """Nó ROS 2 de controle direto USB-C dos 2x REV SPARK MAX + REV NEO v1.1."""

    def __init__(self) -> None:
        super().__init__('sparkmax_driver')

        # Declaração de parâmetros
        self.declare_parameter('left_can_id', 1)
        self.declare_parameter('right_can_id', 2)
        self.declare_parameter('left_serial_port', 'auto')
        self.declare_parameter('right_serial_port', 'auto')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('serial_timeout', 0.005)
        self.declare_parameter('auto_reconnect', True)
        self.declare_parameter('require_both_motors', True)

        self.declare_parameter('wheel_radius', 0.0762)
        self.declare_parameter('wheel_separation', 0.468)
        self.declare_parameter('gear_ratio', 20.0)
        self.declare_parameter('max_wheel_speed_rad_s', 15.0)
        self.declare_parameter('invert_left_motor', False)
        self.declare_parameter('invert_right_motor', False)
        self.declare_parameter('pid_slot', 0)

        self.declare_parameter('current_limit_a', 40.0)
        self.declare_parameter('warn_temp_c', 55.0)
        self.declare_parameter('max_temp_c', 80.0)

        self.declare_parameter('cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('telemetry_timeout_sec', 0.25)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_link')

        self.left_can_id: int = int(self.get_parameter('left_can_id').value)
        self.right_can_id: int = int(self.get_parameter('right_can_id').value)
        self.left_serial_port: str = str(self.get_parameter('left_serial_port').value).strip()
        self.right_serial_port: str = str(self.get_parameter('right_serial_port').value).strip()
        self.baud_rate: int = int(self.get_parameter('baud_rate').value)
        self.serial_timeout: float = float(self.get_parameter('serial_timeout').value)
        self.auto_reconnect: bool = bool(self.get_parameter('auto_reconnect').value)
        self.require_both_motors: bool = bool(self.get_parameter('require_both_motors').value)

        self.wheel_radius: float = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation: float = float(self.get_parameter('wheel_separation').value)
        self.gear_ratio: float = float(self.get_parameter('gear_ratio').value)
        self.max_wheel_rad_s: float = float(self.get_parameter('max_wheel_speed_rad_s').value)
        self.invert_left_motor: bool = bool(self.get_parameter('invert_left_motor').value)
        self.invert_right_motor: bool = bool(self.get_parameter('invert_right_motor').value)
        self.pid_slot: int = int(self.get_parameter('pid_slot').value)

        self.current_limit_a: float = float(self.get_parameter('current_limit_a').value)
        self.warn_temp_c: float = float(self.get_parameter('warn_temp_c').value)
        self.max_temp_c: float = float(self.get_parameter('max_temp_c').value)

        self.cmd_vel_timeout: float = float(self.get_parameter('cmd_vel_timeout_sec').value)
        self.telemetry_timeout: float = float(self.get_parameter('telemetry_timeout_sec').value)
        self.publish_odom_tf: bool = bool(self.get_parameter('publish_odom_tf').value)
        self.odom_frame_id: str = str(self.get_parameter('odom_frame_id').value)
        self.base_frame_id: str = str(self.get_parameter('base_frame_id').value)

        # Lock reentrante para acesso thread-safe às portas seriais e estados
        self._lock = threading.RLock()
        self._stop_event = threading.Event()

        self.left = MotorChannel(
            side='left',
            expected_can_id=self.left_can_id,
            detected_can_id=self.left_can_id,
        )
        self.right = MotorChannel(
            side='right',
            expected_can_id=self.right_can_id,
            detected_can_id=self.right_can_id,
        )

        # Estado cinemático, energético e de segurança
        self.x: float = 0.0
        self.y: float = 0.0
        self.yaw: float = 0.0
        self.energy_wh: float = 0.0
        self.odometry_valid: bool = False
        self.estop_blocked: bool = False
        self.estop_latched: bool = False
        self.overtemp_latched: bool = False

        now_mono = time.monotonic()
        self.last_loop_mono: float = now_mono
        self.last_odom_mono: float = now_mono
        self.last_mux_cmd_mono: float = 0.0
        self.last_cmd_mono: float = 0.0
        self.target_lin_x: float = 0.0
        self.target_ang_z: float = 0.0

        # Integração com segurança ESP32 e /cmd_vel_emergency
        self.esp32_connected: bool = False
        self.esp32_safety_state: str = 'DISCONNECTED'
        self.esp32_crc_errors: int = 0
        self.last_esp32_status_mono: float = 0.0

        self.last_ext_emergency_mono: float = 0.0
        self._self_emerg_pending: int = 0
        self._last_self_emerg_pub_mono: float = 0.0

        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.battery_pub = self.create_publisher(Float32, '/agv/battery_voltage', 10)
        self.hw_status_pub = self.create_publisher(String, '/agv/hardware_status', 10)
        self.motors_telem_pub = self.create_publisher(String, '/agv/motors_telemetry', 10)
        self.emergency_pub = self.create_publisher(Twist, '/cmd_vel_emergency', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscribers
        self.sub_mux = self.create_subscription(
            Twist, '/diff_cont/cmd_vel_unstamped', self._mux_cmd_vel_cb, 10
        )
        self.sub_cmd = self.create_subscription(
            Twist, '/cmd_vel', self._fallback_cmd_vel_cb, 10
        )
        self.sub_esp32_safety = self.create_subscription(
            String, '/agv/esp32_safety_status', self._esp32_safety_cb, 10
        )
        self.sub_emergency = self.create_subscription(
            Twist, '/cmd_vel_emergency', self._emergency_cmd_cb, 10
        )

        # Serviços ROS 2 e Cliente assíncrono para rearme coordenado na ESP32
        self.esp32_reset_client = self.create_client(Trigger, '/agv/esp32_reset')
        self.srv_reset = self.create_service(
            Trigger, '/agv/reset_emergency', self._reset_emergency_cb
        )
        self.srv_clear_faults = self.create_service(
            Trigger, '/agv/clear_motor_faults', self._clear_motor_faults_cb
        )
        self.srv_id_left = self.create_service(
            Trigger, '/agv/identify_left_motor', self._identify_left_cb
        )
        self.srv_id_right = self.create_service(
            Trigger, '/agv/identify_right_motor', self._identify_right_cb
        )

        if not HAS_PYSERIAL:
            self.get_logger().error(
                'pyserial não instalado! Driver USB SPARK MAX não poderá abrir /dev/ttyACM*.'
            )
        else:
            # Descoberta inicial imediata
            self._discover_and_connect_ports()

        # Thread dedicada de reconexão USB não-bloqueante (a cada 1.0 s quando desconectado)
        self._reconnect_thread = threading.Thread(
            target=self._reconnect_worker,
            name='sparkmax_usb_reconnect',
            daemon=True,
        )
        self._reconnect_thread.start()

        # Timers determinísticos: 50 Hz controle, 20 Hz telemetria motores, 10 Hz bateria, 5 Hz status
        self.control_timer = self.create_timer(1.0 / 50.0, self._control_loop)
        self.motors_telem_timer = self.create_timer(1.0 / 20.0, self._publish_motors_telemetry)
        self.battery_timer = self.create_timer(1.0 / 10.0, self._publish_battery_voltage)
        self.hw_status_timer = self.create_timer(1.0 / 5.0, self._publish_hardware_status)

        self.get_logger().info(
            f'SparkMaxDriver v1.0 ativo | Target FW 24.0.x | '
            f'CAN IDs Esperados: Left={self.left_can_id}, Right={self.right_can_id} | '
            f'Redução {self.gear_ratio}:1 | Raio {self.wheel_radius}m | Sep {self.wheel_separation}m'
        )

    # ==========================================================================
    # Descoberta USB-C (`0483:5740`), Sonda de CAN ID e Reconexão Hotplug
    # ==========================================================================
    def _reconnect_worker(self) -> None:
        last_attempt = time.monotonic()
        while not self._stop_event.wait(0.2):
            if not self.auto_reconnect or not HAS_PYSERIAL:
                continue
            with self._lock:
                both_ok = self.left.connected and self.right.connected
            if both_ok:
                continue
            now = time.monotonic()
            if (now - last_attempt) >= 1.0:
                last_attempt = now
                try:
                    self._discover_and_connect_ports()
                except Exception as exc:
                    self.get_logger().warn(f'Erro na tentativa de reconexão SPARK MAX: {exc}')

    def _list_candidate_ports(self, already_open: set) -> List[str]:
        candidates: List[str] = []

        # Portas explícitas configuradas via YAML (diferentes de "auto")
        for cfg_port in (self.left_serial_port, self.right_serial_port):
            if cfg_port and cfg_port.lower() != 'auto' and cfg_port not in already_open:
                if cfg_port not in candidates:
                    candidates.append(cfg_port)

        # Descoberta automática por VID:PID oficial STMicroelectronics CDC-ACM (0483:5740)
        try:
            usb_ports = sorted(
                serial.tools.list_ports.comports(),
                key=lambda p: str(p.device),
            )
            for p in usb_ports:
                if p.vid == SPARKMAX_VID and p.pid == SPARKMAX_PID:
                    if p.device not in already_open and p.device not in candidates:
                        candidates.append(p.device)
        except Exception as exc:
            self.get_logger().warn(f'Falha ao enumerar portas USB: {exc}')

        return candidates

    def _probe_single_port(self, port_name: str) -> Optional[_ProbedPort]:
        """
        Abre `port_name` e escuta por até ~150 ms os quadros Periodic Status
        para extrair o `CAN ID` (`header_u32 & 0x3F`) e versão de firmware (`0x098`).
        Não envia Heartbeat habilitador durante a sonda (motor permanece seguro).
        """
        try:
            ser = serial.Serial(
                port=port_name,
                baudrate=self.baud_rate,
                timeout=self.serial_timeout,
                write_timeout=0.05,
            )
        except Exception:
            return None

        rx_buf = bytearray()
        collected_frames: List[SparkMaxFrame] = []
        discovered_can_id: Optional[int] = None
        discovered_fw: Optional[str] = None

        try:
            ser.reset_input_buffer()
            probe_burst = (
                build_status_period_frame(0, 10, 0)
                + build_status_period_frame(1, 20, 0)
                + build_status_period_frame(2, 20, 0)
                + build_firmware_query_frame(0)
                + build_get_param_legacy_frame(0, 0)
            )
            ser.write(probe_burst)

            deadline = time.monotonic() + 0.150
            while time.monotonic() < deadline:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 12)
                if chunk:
                    rx_buf.extend(chunk)
                    frames, _ = extract_frames_from_buffer(rx_buf)
                    for frm in frames:
                        collected_frames.append(frm)
                        # Método primário ultra-confiável: device_id de qualquer Periodic Status
                        if API_PERIODIC_STATUS_0 <= frm.api_10bit <= 0x067:
                            discovered_can_id = frm.device_id
                        decoded = decode_frame(frm)
                        if decoded is not None:
                            if decoded['type'] == 'firmware' and decoded.get('firmware'):
                                discovered_fw = str(decoded['firmware'])
                                if discovered_can_id is None and frm.device_id > 0:
                                    discovered_can_id = frm.device_id
                            elif decoded['type'] == 'param_legacy' and discovered_can_id is None:
                                cand_id = int(decoded['value_u32']) & 0x3F
                                discovered_can_id = cand_id
                    if discovered_can_id is not None and discovered_fw is not None:
                        break
                else:
                    time.sleep(0.005)
        except Exception:
            try:
                ser.close()
            except Exception:
                pass
            return None

        return _ProbedPort(
            port_name=port_name,
            ser=ser,
            rx_buffer=rx_buf,
            discovered_can_id=discovered_can_id,
            firmware=discovered_fw,
            frames=collected_frames,
        )

    def _attach_probed_port(self, channel: MotorChannel, probed: _ProbedPort, fallback_used: bool) -> None:
        cid = probed.discovered_can_id if probed.discovered_can_id is not None else channel.expected_can_id
        channel.ser = probed.ser
        channel.port = probed.port_name
        channel.rx_buffer = probed.rx_buffer
        channel.detected_can_id = cid
        channel.connected = True
        if probed.firmware:
            channel.firmware = probed.firmware
        channel.prev_position_rot = None
        channel.has_position_rx = False
        channel.last_rx_mono = time.monotonic()

        # Aplica quadros iniciais coletados durante a sonda
        for frm in probed.frames:
            self._apply_frame_to_channel(channel, frm, channel.last_rx_mono)
        if channel.has_position_rx:
            channel.prev_position_rot = channel.position_rot

        # Garante taxas nominais de telemetria direcionadas ao CAN ID descoberto
        try:
            cfg_burst = (
                build_status_period_frame(0, 10, device_id=cid)
                + build_status_period_frame(1, 20, device_id=cid)
                + build_status_period_frame(2, 20, device_id=cid)
                + build_firmware_query_frame(device_id=cid)
            )
            channel.ser.write(cfg_burst)
        except Exception:
            pass

        if fallback_used:
            self.get_logger().warn(
                f'SPARK MAX em {probed.port_name} reportou CAN ID={probed.discovered_can_id} '
                f'(esperado Left={self.left_can_id}, Right={self.right_can_id}). '
                f'Fallback determinístico ordenado -> {channel.side.upper()}. '
                f'Recomenda-se gravar CAN IDs 1 e 2 distintos via REV Hardware Client!'
            )
        else:
            self.get_logger().info(
                f'SPARK MAX {channel.side.upper()} conectado em {probed.port_name} '
                f'| CAN ID={cid} | FW={channel.firmware}'
            )

    def _discover_and_connect_ports(self) -> None:
        with self._lock:
            need_left = not self.left.connected
            need_right = not self.right.connected
            if not need_left and not need_right:
                return
            already_open = {
                ch.port for ch in (self.left, self.right) if ch.connected and ch.port
            }

        candidates = self._list_candidate_ports(already_open)
        if not candidates:
            return

        probed_list: List[_ProbedPort] = []
        for port_name in candidates:
            probed = self._probe_single_port(port_name)
            if probed is not None:
                probed_list.append(probed)

        if not probed_list:
            return

        with self._lock:
            unmatched: List[_ProbedPort] = []

            # 1) Associação por porta explícita (quando configurada diferente de "auto")
            for p in probed_list:
                if (
                    not self.left.connected
                    and self.left_serial_port.lower() not in ('', 'auto')
                    and p.port_name == self.left_serial_port
                ):
                    self._attach_probed_port(self.left, p, fallback_used=False)
                elif (
                    not self.right.connected
                    and self.right_serial_port.lower() not in ('', 'auto')
                    and p.port_name == self.right_serial_port
                ):
                    self._attach_probed_port(self.right, p, fallback_used=False)
                else:
                    unmatched.append(p)

            # 2) Associação primária exata por CAN ID (1 -> Left, 2 -> Right)
            still_unmatched: List[_ProbedPort] = []
            used_ids_in_batch: set = set()
            # Verifica se há IDs duplicados entre os recém-sondados
            id_counts: Dict[Optional[int], int] = {}
            for p in unmatched:
                id_counts[p.discovered_can_id] = id_counts.get(p.discovered_can_id, 0) + 1

            for p in unmatched:
                cid = p.discovered_can_id
                is_duplicate = (cid is not None and id_counts.get(cid, 0) > 1)
                if (
                    not is_duplicate
                    and cid == self.left_can_id
                    and not self.left.connected
                    and cid not in used_ids_in_batch
                ):
                    used_ids_in_batch.add(cid)
                    self._attach_probed_port(self.left, p, fallback_used=False)
                elif (
                    not is_duplicate
                    and cid == self.right_can_id
                    and not self.right.connected
                    and cid not in used_ids_in_batch
                ):
                    used_ids_in_batch.add(cid)
                    self._attach_probed_port(self.right, p, fallback_used=False)
                else:
                    still_unmatched.append(p)

            # 3) Fallback ordenado determinístico para IDs iguais, 0 ou não configurados
            still_unmatched.sort(key=lambda item: item.port_name)
            for p in still_unmatched:
                if not self.left.connected and self.left_serial_port.lower() in ('', 'auto'):
                    self._attach_probed_port(self.left, p, fallback_used=True)
                elif not self.right.connected and self.right_serial_port.lower() in ('', 'auto'):
                    self._attach_probed_port(self.right, p, fallback_used=True)
                else:
                    try:
                        p.ser.close()
                    except Exception:
                        pass

    # ==========================================================================
    # Callbacks de Comandos, Segurança ESP32 e Serviços ROS 2
    # ==========================================================================
    def _mux_cmd_vel_cb(self, msg: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            self.target_lin_x = float(msg.linear.x)
            self.target_ang_z = float(msg.angular.z)
            self.last_mux_cmd_mono = now
            self.last_cmd_mono = now

    def _fallback_cmd_vel_cb(self, msg: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            # Prioriza /diff_cont/cmd_vel_unstamped quando o twist_mux estiver ativo
            if (now - self.last_mux_cmd_mono) < 0.6:
                return
            self.target_lin_x = float(msg.linear.x)
            self.target_ang_z = float(msg.angular.z)
            self.last_cmd_mono = now

    def _esp32_safety_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            self.last_esp32_status_mono = time.monotonic()
            self.esp32_connected = bool(data.get('esp32_connected', False))
            self.esp32_safety_state = str(data.get('safety_state', 'UNKNOWN')).upper()
            self.esp32_crc_errors = int(data.get('crc_errors', 0))
            if self.esp32_connected and self.esp32_safety_state == 'HARDWARE_ESTOP_ACTIVE':
                if not self.estop_latched:
                    self.get_logger().error(
                        'E-STOP FÍSICO ATIVO na ESP32! Bloqueando imediatamente os 2 SPARK MAX!'
                    )
                self.estop_latched = True

    def _emergency_cmd_cb(self, _msg: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            if self._self_emerg_pending > 0 and (now - self._last_self_emerg_pub_mono) < 0.05:
                self._self_emerg_pending -= 1
                return
            self.last_ext_emergency_mono = now

    def _publish_self_emergency(self) -> None:
        self._self_emerg_pending = min(self._self_emerg_pending + 1, 5)
        self._last_self_emerg_pub_mono = time.monotonic()
        self.emergency_pub.publish(Twist())

    def _send_one_shot_to_channel(self, channel: MotorChannel, frame: bytes) -> bool:
        if not channel.connected or channel.ser is None:
            return False
        try:
            channel.ser.write(frame)
            return True
        except Exception as exc:
            self.get_logger().error(
                f'Falha de escrita USB no motor {channel.side.upper()} ({channel.port}): {exc}'
            )
            channel.mark_disconnected()
            return False

    def _reset_emergency_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            if self.esp32_connected and self.esp32_safety_state == 'HARDWARE_ESTOP_ACTIVE':
                response.success = False
                response.message = (
                    'Rearme recusado: botão cogumelo E-Stop físico ainda está pressionado na ESP32!'
                )
                return response

            self.estop_latched = False
            self.overtemp_latched = False
            self.last_ext_emergency_mono = 0.0
            self.target_lin_x = 0.0
            self.target_ang_z = 0.0

            ok_l = self._send_one_shot_to_channel(
                self.left, build_clear_faults_frame(device_id=self.left.detected_can_id)
            )
            ok_r = self._send_one_shot_to_channel(
                self.right, build_clear_faults_frame(device_id=self.right.detected_can_id)
            )

        # Aciona assincronamente o rearme da ESP32 no serial_bridge se disponível
        esp32_req_sent = False
        if self.esp32_reset_client.service_is_ready():
            fut = self.esp32_reset_client.call_async(Trigger.Request())
            fut.add_done_callback(self._on_esp32_reset_done)
            esp32_req_sent = True

        self.get_logger().info(
            f'Rearme /agv/reset_emergency executado (ClearFaults L={ok_l}, R={ok_r}, '
            f'ESP32_async={esp32_req_sent}).'
        )
        response.success = True
        response.message = (
            f'Emergência rearmada nos SPARK MAX (L={ok_l}, R={ok_r})'
            + (' e comando enviado à ESP32.' if esp32_req_sent else '.')
        )
        return response

    def _on_esp32_reset_done(self, future: Any) -> None:
        try:
            res = future.result()
            self.get_logger().info(
                f'Resposta assíncrona de /agv/esp32_reset: success={res.success} ({res.message})'
            )
        except Exception as exc:
            self.get_logger().warn(f'Falha na chamada assíncrona /agv/esp32_reset: {exc}')

    def _clear_motor_faults_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            ok_l = self._send_one_shot_to_channel(
                self.left, build_clear_faults_frame(device_id=self.left.detected_can_id)
            )
            ok_r = self._send_one_shot_to_channel(
                self.right, build_clear_faults_frame(device_id=self.right.detected_can_id)
            )
        response.success = bool(ok_l or ok_r)
        response.message = f'Clear Sticky Faults enviado (Left={ok_l}, Right={ok_r}).'
        return response

    def _identify_left_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            ok = self._send_one_shot_to_channel(
                self.left, build_identify_frame(device_id=self.left.detected_can_id)
            )
            port_info = self.left.port or 'desconectado'
            cid = self.left.detected_can_id
        response.success = ok
        response.message = (
            f'Identify LED piscando no SPARK MAX Esquerdo (CAN ID={cid}, porta={port_info}).'
            if ok else 'Falha: SPARK MAX Esquerdo desconectado.'
        )
        return response

    def _identify_right_cb(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            ok = self._send_one_shot_to_channel(
                self.right, build_identify_frame(device_id=self.right.detected_can_id)
            )
            port_info = self.right.port or 'desconectado'
            cid = self.right.detected_can_id
        response.success = ok
        response.message = (
            f'Identify LED piscando no SPARK MAX Direito (CAN ID={cid}, porta={port_info}).'
            if ok else 'Falha: SPARK MAX Direito desconectado.'
        )
        return response

    # ==========================================================================
    # Leitura Serial Binária de 12 Bytes e Decodificação de Telemetria
    # ==========================================================================
    def _apply_frame_to_channel(self, channel: MotorChannel, frm: SparkMaxFrame, now_mono: float) -> None:
        decoded = decode_frame(frm)
        if decoded is None:
            return

        dtype = decoded['type']
        if dtype in ('status_0', 'status_1', 'status_2'):
            channel.last_rx_mono = now_mono
            if frm.device_id > 0:
                channel.detected_can_id = frm.device_id

        if dtype == 'status_0':
            channel.duty_cycle = float(decoded['duty_cycle'])
            channel.faults_mask = int(decoded['faults_mask'])
            channel.sticky_faults_mask = int(decoded['sticky_faults_mask'])
            channel.inverted = bool(decoded['inverted'])
            channel.idle_mode = str(decoded['idle_mode'])
            channel.active_faults = list(decoded['active_faults'])
            channel.sticky_faults = list(decoded['sticky_faults'])
            channel.applied_voltage_v = channel.bus_voltage_v * channel.duty_cycle
            channel.power_w = abs(channel.applied_voltage_v * channel.current_a)

        elif dtype == 'status_1':
            channel.actual_rpm = float(decoded['actual_rpm'])
            channel.temperature_c = float(decoded['temperature_c'])
            channel.bus_voltage_v = float(decoded['bus_voltage_v'])
            channel.current_a = float(decoded['current_a'])

            sign = -1.0 if (
                self.invert_left_motor if channel.side == 'left' else self.invert_right_motor
            ) else 1.0
            channel.actual_wheel_rad_s = sign * motor_rpm_to_wheel_rad_s(
                channel.actual_rpm, self.gear_ratio
            )
            channel.wheel_speed_m_s = channel.actual_wheel_rad_s * self.wheel_radius
            channel.applied_voltage_v = channel.bus_voltage_v * channel.duty_cycle
            channel.power_w = abs(channel.applied_voltage_v * channel.current_a)
            channel.torque_nm = NEO_KT_NM_PER_A * channel.current_a * self.gear_ratio

            # Supervisão térmica e de corrente do REV NEO v1.1
            if channel.temperature_c >= self.max_temp_c:
                if not self.overtemp_latched:
                    self.get_logger().error(
                        f'CORTE TÉRMICO! Motor {channel.side.upper()} atingiu '
                        f'{channel.temperature_c:.1f}°C >= {self.max_temp_c:.1f}°C!'
                    )
                self.overtemp_latched = True
                self.estop_latched = True
            elif channel.temperature_c >= self.warn_temp_c and (now_mono - channel.last_warn_mono) > 5.0:
                channel.last_warn_mono = now_mono
                self.get_logger().warn(
                    f'Alerta térmico no motor {channel.side.upper()}: {channel.temperature_c:.1f}°C '
                    f'(limite warn={self.warn_temp_c:.1f}°C).'
                )
            elif channel.current_a > self.current_limit_a and (now_mono - channel.last_warn_mono) > 2.0:
                channel.last_warn_mono = now_mono
                self.get_logger().warn(
                    f'Corrente elevada no motor {channel.side.upper()}: '
                    f'{channel.current_a:.1f}A > {self.current_limit_a:.1f}A.'
                )

        elif dtype == 'status_2':
            channel.position_rot = float(decoded['position_rot'])
            channel.i_accum = float(decoded['i_accum'])
            channel.has_position_rx = True
            channel.position_updated_cycle = True
            channel.last_status2_mono = now_mono

        elif dtype == 'firmware' and decoded.get('firmware'):
            channel.firmware = str(decoded['firmware'])

    def _poll_channel_rx(self, channel: MotorChannel, now_mono: float) -> None:
        channel.position_updated_cycle = False
        if not channel.connected or channel.ser is None:
            return
        try:
            waiting = channel.ser.in_waiting
            if waiting > 0:
                data = channel.ser.read(waiting)
                if data:
                    channel.rx_buffer.extend(data)
            frames, dropped = extract_frames_from_buffer(channel.rx_buffer)
            if dropped > 0 and (now_mono - channel.last_warn_mono) > 2.0:
                channel.last_warn_mono = now_mono
                self.get_logger().warn(
                    f'Realinhamento de stream USB em {channel.side.upper()} ({channel.port}): '
                    f'{dropped} bytes descartados.'
                )
            for frm in frames:
                self._apply_frame_to_channel(channel, frm, now_mono)
        except Exception as exc:
            self.get_logger().error(
                f'Perda de conexão USB no SPARK MAX {channel.side.upper()} ({channel.port}): {exc}'
            )
            channel.mark_disconnected()

    # ==========================================================================
    # Loop Principal de Controle e Odometria (50 Hz / 20 ms)
    # ==========================================================================
    def _control_loop(self) -> None:
        now_ros = self.get_clock().now()
        now_mono = time.monotonic()

        with self._lock:
            dt_loop = max(0.0, min(0.2, now_mono - self.last_loop_mono))
            self.last_loop_mono = now_mono

            # 1. Drena telemetria recebida dos 2 controladores SPARK MAX
            self._poll_channel_rx(self.left, now_mono)
            self._poll_channel_rx(self.right, now_mono)

            # Integra consumo energético em Wh
            total_power_w = (
                (self.left.power_w if self.left.connected else 0.0)
                + (self.right.power_w if self.right.connected else 0.0)
            )
            self.energy_wh += (total_power_w * dt_loop) / 3600.0

            # 2. Validação rigorosa de frescor da telemetria (<= 250 ms) e conexão dupla
            left_fresh = self.left.connected and ((now_mono - self.left.last_rx_mono) <= self.telemetry_timeout)
            right_fresh = self.right.connected and ((now_mono - self.right.last_rx_mono) <= self.telemetry_timeout)
            both_connected = self.left.connected and self.right.connected
            odom_valid = both_connected and left_fresh and right_fresh

            if not odom_valid:
                if self.odometry_valid:
                    self.get_logger().warn(
                        'SPARK MAX desconectado ou telemetria > 250 ms! '
                        'Invalidando odometria (sem publicar /odom falso) e acionando /cmd_vel_emergency.'
                    )
                self.odometry_valid = False
                self.left.prev_position_rot = None
                self.right.prev_position_rot = None
                self._publish_self_emergency()
            else:
                self.odometry_valid = True

            # 3. Verificação de E-Stop (ESP32, /cmd_vel_emergency < 0.6s, latch ou falta de motor)
            if self.esp32_connected and (now_mono - self.last_esp32_status_mono) > 1.5:
                # serial_bridge parou de publicar status recente
                self.esp32_connected = False
                self.esp32_safety_state = 'DISCONNECTED'

            esp32_estop = self.esp32_connected and (self.esp32_safety_state != 'OK')
            ext_emerg_active = (now_mono - self.last_ext_emergency_mono) <= 0.6
            motors_missing = self.require_both_motors and (not odom_valid)

            self.estop_blocked = bool(
                esp32_estop or ext_emerg_active or self.estop_latched or motors_missing
            )

            # 4. Cálculo dos Setpoints de Velocidade (ou Bloqueio Imediato de Segurança)
            if self.estop_blocked:
                self.left.target_wheel_rad_s = 0.0
                self.right.target_wheel_rad_s = 0.0
                self.left.target_rpm = 0.0
                self.right.target_rpm = 0.0
                self._transmit_estop_disable(self.left)
                self._transmit_estop_disable(self.right)
            else:
                if (now_mono - self.last_cmd_mono) > self.cmd_vel_timeout:
                    lin_x = 0.0
                    ang_z = 0.0
                else:
                    lin_x = self.target_lin_x
                    ang_z = self.target_ang_z

                v_left = lin_x - (ang_z * self.wheel_separation * 0.5)
                v_right = lin_x + (ang_z * self.wheel_separation * 0.5)

                w_left = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, v_left / self.wheel_radius))
                w_right = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, v_right / self.wheel_radius))

                self.left.target_wheel_rad_s = w_left
                self.right.target_wheel_rad_s = w_right

                motor_w_left = -w_left if self.invert_left_motor else w_left
                motor_w_right = -w_right if self.invert_right_motor else w_right

                self.left.target_rpm = wheel_rad_s_to_motor_rpm(motor_w_left, self.gear_ratio)
                self.right.target_rpm = wheel_rad_s_to_motor_rpm(motor_w_right, self.gear_ratio)

                self._transmit_active_setpoint(self.left)
                self._transmit_active_setpoint(self.right)

            # 5. Cálculo e Publicação de Odometria Real (SOMENTE se odom_valid == True)
            if self.odometry_valid:
                self._update_and_publish_odometry(now_ros, now_mono)

    def _transmit_estop_disable(self, channel: MotorChannel) -> None:
        """Força 0.0 RPM e suspende Heartbeat habilitador para entrada imediata em freio/proteção."""
        if not channel.connected or channel.ser is None:
            return
        cid = channel.detected_can_id
        pkt = (
            build_velocity_frame(0.0, device_id=cid, pid_slot=self.pid_slot)
            + build_usb_heartbeat_frame(enable=False, device_id=cid)
            + build_nonrio_heartbeat_frame(enabled_mask=0x00)
        )
        try:
            channel.ser.write(pkt)
        except Exception as exc:
            self.get_logger().error(
                f'Erro ao enviar bloqueio E-Stop ao SPARK MAX {channel.side.upper()}: {exc}'
            )
            channel.mark_disconnected()

    def _transmit_active_setpoint(self, channel: MotorChannel) -> None:
        """Transmite Heartbeat habilitador + Velocity Setpoint (RPM) a 50 Hz."""
        if not channel.connected or channel.ser is None:
            return
        cid = channel.detected_can_id
        pkt = (
            build_usb_heartbeat_frame(enable=True, device_id=cid)
            + build_nonrio_heartbeat_frame(enabled_mask=0xFF)
            + build_velocity_frame(channel.target_rpm, device_id=cid, pid_slot=self.pid_slot)
        )
        try:
            channel.ser.write(pkt)
        except Exception as exc:
            self.get_logger().error(
                f'Erro ao transmitir setpoint ao SPARK MAX {channel.side.upper()}: {exc}'
            )
            channel.mark_disconnected()

    def _compute_wheel_delta_rad(self, channel: MotorChannel, dt: float, now_mono: float) -> Optional[float]:
        """
        Calcula deslocamento angular incremental da roda (rad) no referencial do robô:
          - Fonte primária: variação de `position_rot` (`Periodic Status 2`).
          - Fallback suave sem dupla contagem: caso `Status 2` atrase um ciclo, integra
            `actual_rpm` e avança `prev_position_rot` pelo mesmo delta estimado.
        """
        sign = -1.0 if (
            self.invert_left_motor if channel.side == 'left' else self.invert_right_motor
        ) else 1.0

        if channel.has_position_rx:
            if channel.prev_position_rot is None:
                channel.prev_position_rot = channel.position_rot
                return None

            if channel.position_updated_cycle:
                d_rot = channel.position_rot - channel.prev_position_rot
                # Proteção contra salto espúrio caso o controlador tenha sofrido reset de alimentação
                if abs(d_rot) > 25.0:
                    channel.prev_position_rot = channel.position_rot
                    return 0.0
                channel.prev_position_rot = channel.position_rot
                return sign * motor_rot_to_wheel_rad(d_rot, self.gear_ratio)

            # Se Periodic Status 2 atrasou neste ciclo (> 30 ms), faz fallback suave via RPM
            if (now_mono - channel.last_status2_mono) > 0.030:
                d_rot_est = (channel.actual_rpm / 60.0) * dt
                channel.prev_position_rot += d_rot_est
                return sign * motor_rot_to_wheel_rad(d_rot_est, self.gear_ratio)

            return 0.0

        # Fallback caso Status 2 ainda não tenha chegado no primeiro instante pós-conexão
        return channel.actual_wheel_rad_s * dt

    def _update_and_publish_odometry(self, now_ros: Any, now_mono: float) -> None:
        dt = now_mono - self.last_odom_mono
        self.last_odom_mono = now_mono
        if dt <= 0.0 or dt > 0.5:
            # Ressincroniza referência após hiato
            if self.left.has_position_rx:
                self.left.prev_position_rot = self.left.position_rot
            if self.right.has_position_rx:
                self.right.prev_position_rot = self.right.position_rot
            return

        d_rad_l = self._compute_wheel_delta_rad(self.left, dt, now_mono)
        d_rad_r = self._compute_wheel_delta_rad(self.right, dt, now_mono)
        if d_rad_l is None or d_rad_r is None:
            return

        dist_l = d_rad_l * self.wheel_radius
        dist_r = d_rad_r * self.wheel_radius

        self.left.wheel_pos_rad += d_rad_l
        self.right.wheel_pos_rad += d_rad_r
        self.left.wheel_distance_m += dist_l
        self.right.wheel_distance_m += dist_r

        dist_center = 0.5 * (dist_l + dist_r)
        d_yaw = (dist_r - dist_l) / self.wheel_separation

        if abs(d_yaw) < 1e-6:
            self.x += dist_center * math.cos(self.yaw + d_yaw * 0.5)
            self.y += dist_center * math.sin(self.yaw + d_yaw * 0.5)
        else:
            turn_radius = dist_center / d_yaw
            self.x += turn_radius * (math.sin(self.yaw + d_yaw) - math.sin(self.yaw))
            self.y -= turn_radius * (math.cos(self.yaw + d_yaw) - math.cos(self.yaw))
        self.yaw = math.atan2(math.sin(self.yaw + d_yaw), math.cos(self.yaw + d_yaw))

        v_l = self.left.actual_wheel_rad_s * self.wheel_radius
        v_r = self.right.actual_wheel_rad_s * self.wheel_radius
        vx = 0.5 * (v_l + v_r)
        wz = (v_r - v_l) / self.wheel_separation

        stamp_msg = now_ros.to_msg()
        quat = _euler_to_quaternion(self.yaw)

        odom = Odometry()
        odom.header.stamp = stamp_msg
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.base_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = quat[0]
        odom.pose.pose.orientation.y = quat[1]
        odom.pose.pose.orientation.z = quat[2]
        odom.pose.pose.orientation.w = quat[3]
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        self.odom_pub.publish(odom)

        if self.publish_odom_tf:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp_msg
            tf_msg.header.frame_id = self.odom_frame_id
            tf_msg.child_frame_id = self.base_frame_id
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.x = quat[0]
            tf_msg.transform.rotation.y = quat[1]
            tf_msg.transform.rotation.z = quat[2]
            tf_msg.transform.rotation.w = quat[3]
            self.tf_broadcaster.sendTransform(tf_msg)

        js = JointState()
        js.header.stamp = stamp_msg
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [self.left.wheel_pos_rad, self.right.wheel_pos_rad]
        js.velocity = [self.left.actual_wheel_rad_s, self.right.actual_wheel_rad_s]
        js.effort = [self.left.torque_nm, self.right.torque_nm]
        self.joint_pub.publish(js)

    # ==========================================================================
    # Publicadores de Telemetria Consolidada (20 Hz / 10 Hz / 5 Hz)
    # ==========================================================================
    def _build_motor_dict(self, ch: MotorChannel) -> Dict[str, Any]:
        rpm_error = ch.target_rpm - ch.actual_rpm
        return {
            'can_id': int(ch.detected_can_id),
            'port': str(ch.port),
            'connected': bool(ch.connected),
            'firmware': str(ch.firmware),
            'target_rpm': _safe_float(ch.target_rpm, 2),
            'actual_rpm': _safe_float(ch.actual_rpm, 2),
            'rpm_error': _safe_float(rpm_error, 2),
            'target_wheel_rad_s': _safe_float(ch.target_wheel_rad_s, 4),
            'actual_wheel_rad_s': _safe_float(ch.actual_wheel_rad_s, 4),
            'wheel_speed_m_s': _safe_float(ch.wheel_speed_m_s, 4),
            'position_rot': _safe_float(ch.position_rot, 4),
            'wheel_distance_m': _safe_float(ch.wheel_distance_m, 4),
            'duty_cycle': _safe_float(ch.duty_cycle, 4),
            'bus_voltage_v': _safe_float(ch.bus_voltage_v, 3),
            'applied_voltage_v': _safe_float(ch.applied_voltage_v, 3),
            'current_a': _safe_float(ch.current_a, 3),
            'power_w': _safe_float(ch.power_w, 3),
            'temperature_c': _safe_float(ch.temperature_c, 1),
            'torque_nm': _safe_float(ch.torque_nm, 4),
            'i_accum': _safe_float(ch.i_accum, 4),
            'inverted': bool(ch.inverted),
            'idle_mode': str(ch.idle_mode),
            'faults_mask': int(ch.faults_mask),
            'sticky_faults_mask': int(ch.sticky_faults_mask),
            'active_faults': list(ch.active_faults),
            'sticky_faults': list(ch.sticky_faults),
        }

    def _compute_avg_bus_voltage_locked(self) -> Optional[float]:
        voltages = [
            ch.bus_voltage_v
            for ch in (self.left, self.right)
            if ch.connected and ch.bus_voltage_v > 0.1
        ]
        if not voltages:
            return None
        return sum(voltages) / len(voltages)

    def _resolve_safety_state_str_locked(self) -> str:
        if self.esp32_connected and self.esp32_safety_state != 'OK':
            return self.esp32_safety_state
        if self.overtemp_latched:
            return 'DRIVER_FAULT'
        if self.estop_latched:
            return 'ESTOP_CLEARED_PENDING_RESET'
        if not (self.left.connected and self.right.connected):
            return 'DISCONNECTED'
        if self.estop_blocked:
            return 'HARDWARE_ESTOP_ACTIVE'
        return 'OK'

    def _publish_motors_telemetry(self) -> None:
        with self._lock:
            both_connected = self.left.connected and self.right.connected
            avg_vbus = self._compute_avg_bus_voltage_locked() or 0.0
            total_curr = (
                (self.left.current_a if self.left.connected else 0.0)
                + (self.right.current_a if self.right.connected else 0.0)
            )
            total_pwr = (
                (self.left.power_w if self.left.connected else 0.0)
                + (self.right.power_w if self.right.connected else 0.0)
            )
            payload = {
                'timestamp': _safe_float(time.time(), 3),
                'driver_mode': 'sparkmax_usb',
                'firmware_target': '24.0.x',
                'both_connected': bool(both_connected),
                'estop_blocked': bool(self.estop_blocked),
                'gear_ratio': _safe_float(self.gear_ratio, 3),
                'wheel_radius_m': _safe_float(self.wheel_radius, 4),
                'total_current_a': _safe_float(total_curr, 3),
                'total_power_w': _safe_float(total_pwr, 3),
                'avg_bus_voltage_v': _safe_float(avg_vbus, 3),
                'energy_wh': _safe_float(self.energy_wh, 5),
                'left': self._build_motor_dict(self.left),
                'right': self._build_motor_dict(self.right),
            }

        msg = String()
        msg.data = json.dumps(payload, allow_nan=False)
        self.motors_telem_pub.publish(msg)

    def _publish_battery_voltage(self) -> None:
        with self._lock:
            avg_vbus = self._compute_avg_bus_voltage_locked()
        if avg_vbus is None:
            return
        bat_msg = Float32()
        bat_msg.data = float(avg_vbus)
        self.battery_pub.publish(bat_msg)

    def _publish_hardware_status(self) -> None:
        with self._lock:
            both_connected = self.left.connected and self.right.connected
            status_dict = {
                'serial_connected': bool(both_connected),
                'odometry_valid': bool(self.odometry_valid),
                'safety_state': self._resolve_safety_state_str_locked(),
                'crc_errors': int(self.esp32_crc_errors),
                'left_connected': bool(self.left.connected),
                'right_connected': bool(self.right.connected),
                'esp32_connected': bool(self.esp32_connected),
            }
        msg = String()
        msg.data = json.dumps(status_dict, allow_nan=False)
        self.hw_status_pub.publish(msg)

    def destroy_node(self) -> None:
        self._stop_event.set()
        if self._reconnect_thread.is_alive():
            self._reconnect_thread.join(timeout=0.5)
        with self._lock:
            for ch in (self.left, self.right):
                if ch.connected and ch.ser is not None:
                    try:
                        stop_pkt = (
                            build_velocity_frame(0.0, device_id=ch.detected_can_id, pid_slot=self.pid_slot)
                            + build_usb_heartbeat_frame(enable=False, device_id=ch.detected_can_id)
                            + build_nonrio_heartbeat_frame(enabled_mask=0x00)
                        )
                        ch.ser.write(stop_pkt)
                        ch.ser.flush()
                    except Exception:
                        pass
                ch.mark_disconnected()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SparkMaxDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
