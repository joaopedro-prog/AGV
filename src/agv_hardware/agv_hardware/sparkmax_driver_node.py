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
import errno
import glob
import json
import math
import os
import select
import shutil
import socket
import struct
import subprocess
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
    import fcntl
    HAS_FCNTL = True
except ImportError:
    fcntl = None  # type: ignore
    HAS_FCNTL = False

try:
    import serial
    import serial.tools.list_ports
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False

HAS_SOCKETCAN = hasattr(socket, 'AF_CAN') and hasattr(socket, 'CAN_RAW')

_ARPHRD_CAN: int = 280
_CAN_BITRATE_BPS: int = 1000000
_IFF_UP: int = 0x1
_SIOCGIFFLAGS: int = 0x8913
_RTM_NEWLINK: int = 16
_NLM_F_REQUEST: int = 0x0001
_NLM_F_ACK: int = 0x0004
_NLMSG_ERROR: int = 2
_IFLA_LINKINFO: int = 18
_IFLA_INFO_KIND: int = 1
_IFLA_INFO_DATA: int = 2
_IFLA_CAN_BITTIMING: int = 1

try:
    from agv_hardware.sparkmax_libusb import (
        HAS_LIBUSB,
        LibUsbSparkMaxTransport,
        enumerate_sparkmax_usb_devices,
    )
except ImportError:
    from .sparkmax_libusb import (  # type: ignore
        HAS_LIBUSB,
        LibUsbSparkMaxTransport,
        enumerate_sparkmax_usb_devices,
    )

try:
    from agv_hardware.sparkmax_protocol import (
        API_PERIODIC_STATUS_0,
        API_PERIODIC_STATUS_1,
        API_PERIODIC_STATUS_2,
        NEO_KT_NM_PER_A,
        NEO_KV_RPM_PER_V,
        SOCKETCAN_FRAME_SIZE,
        SPARKMAX_PID,
        SPARKMAX_PID_CAN,
        SPARKMAX_PIDS,
        SPARKMAX_VID,
        SparkMaxFrame,
        build_clear_faults_frame,
        build_duty_cycle_frame,
        build_firmware_query_frame,
        build_get_param_legacy_frame,
        build_identify_frame,
        build_nonrio_heartbeat_frame,
        build_status_period_frame,
        build_usb_heartbeat_frame,
        build_velocity_frame,
        convert_serial_burst_to_socketcan,
        decode_frame,
        extract_frames_from_buffer,
        motor_rot_to_wheel_rad,
        motor_rpm_to_wheel_rad_s,
        unpack_socketcan_frame,
        wheel_rad_s_to_motor_rpm,
    )
except ImportError:
    from .sparkmax_protocol import (  # type: ignore
        API_PERIODIC_STATUS_0,
        API_PERIODIC_STATUS_1,
        API_PERIODIC_STATUS_2,
        NEO_KT_NM_PER_A,
        NEO_KV_RPM_PER_V,
        SOCKETCAN_FRAME_SIZE,
        SPARKMAX_PID,
        SPARKMAX_PID_CAN,
        SPARKMAX_PIDS,
        SPARKMAX_VID,
        SparkMaxFrame,
        build_clear_faults_frame,
        build_duty_cycle_frame,
        build_firmware_query_frame,
        build_get_param_legacy_frame,
        build_identify_frame,
        build_nonrio_heartbeat_frame,
        build_status_period_frame,
        build_usb_heartbeat_frame,
        build_velocity_frame,
        convert_serial_burst_to_socketcan,
        decode_frame,
        extract_frames_from_buffer,
        motor_rot_to_wheel_rad,
        motor_rpm_to_wheel_rad_s,
        unpack_socketcan_frame,
        wheel_rad_s_to_motor_rpm,
    )


def _safe_float(val: float, digits: int = 4) -> float:
    if not math.isfinite(val):
        return 0.0
    return round(float(val), digits)


def _euler_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    half_yaw = yaw * 0.5
    return (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))


def _nla_attr(attr_type: int, payload: bytes) -> bytes:
    """Empacota um atributo Netlink (`struct nlattr` / `rtattr`) alinhado a 4 bytes."""
    rta_len = 4 + len(payload)
    pad_len = (4 - (rta_len % 4)) % 4
    return struct.pack('=HH', rta_len, attr_type) + payload + (b'\x00' * pad_len)


@dataclass
class MotorChannel:
    """Estado completo e telemetria individual de um controlador REV SPARK MAX."""

    side: str
    expected_can_id: int
    detected_can_id: int
    port: str = ''
    transport: str = ''  # 'libusb', 'socketcan' ou 'serial'
    ser: Optional[Any] = None
    sock: Optional[Any] = None
    usb_dev: Optional[Any] = None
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
    host_i_err: float = 0.0

    def has_transport(self) -> bool:
        return self.ser is not None or self.sock is not None or self.usb_dev is not None

    def close_transport(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
        if self.usb_dev is not None:
            try:
                self.usb_dev.close()
            except Exception:
                pass
            self.usb_dev = None

    def mark_disconnected(self) -> None:
        self.close_transport()
        self.transport = ''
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
    transport: str  # 'libusb', 'socketcan' ou 'serial'
    ser: Optional[Any]
    sock: Optional[Any]
    rx_buffer: bytearray
    discovered_can_id: Optional[int]
    firmware: Optional[str]
    frames: List[SparkMaxFrame]
    usb_dev: Optional[Any] = None

    def has_transport(self) -> bool:
        return self.ser is not None or self.sock is not None or self.usb_dev is not None

    def close_transport(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
        if self.usb_dev is not None:
            try:
                self.usb_dev.close()
            except Exception:
                pass
            self.usb_dev = None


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
        self.declare_parameter('control_mode', 'duty_pi')
        self.declare_parameter('velocity_kp_duty', 0.00012)
        self.declare_parameter('velocity_ki_duty', 0.00025)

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
        self.control_mode: str = str(self.get_parameter('control_mode').value).strip().lower()
        self.velocity_kp_duty: float = float(self.get_parameter('velocity_kp_duty').value)
        self.velocity_ki_duty: float = float(self.get_parameter('velocity_ki_duty').value)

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
        self._last_probe_errors: Dict[str, str] = {}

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
        self._last_discovery_diag_mono: float = 0.0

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

        if not HAS_PYSERIAL and not HAS_LIBUSB and not HAS_SOCKETCAN:
            self.get_logger().error(
                'Nem pyserial, nem libusb-1.0, nem SocketCAN (AF_CAN) disponíveis! Driver SPARK MAX não poderá conectar.'
            )
        else:
            if not HAS_LIBUSB and not HAS_PYSERIAL:
                self.get_logger().warn(
                    'libusb-1.0 e pyserial indisponíveis; tentando apenas SocketCAN.'
                )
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
    # Descoberta SocketCAN (`can*` / 0483:a30e) & USB-C Serial (`0483:5740`)
    # ==========================================================================
    def _reconnect_worker(self) -> None:
        last_attempt = time.monotonic()
        while not self._stop_event.wait(0.2):
            if not self.auto_reconnect or (not HAS_PYSERIAL and not HAS_LIBUSB and not HAS_SOCKETCAN):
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

    def _find_usb_devices_by_vid_pid(
        self, vid_hex: str, pid_hex: str
    ) -> List[Dict[str, Any]]:
        """Inspeciona `/sys/bus/usb/devices/*/idProduct` buscando dispositivos `vid:pid`."""
        matches: List[Dict[str, Any]] = []
        vid_target = vid_hex.lower()
        pid_target = pid_hex.lower()
        for prod_path in sorted(glob.glob('/sys/bus/usb/devices/*/idProduct')):
            dev_dir = os.path.dirname(prod_path)
            vid_path = os.path.join(dev_dir, 'idVendor')
            try:
                with open(prod_path, 'r', encoding='utf-8') as f:
                    pid_val = f.read().strip().lower()
                with open(vid_path, 'r', encoding='utf-8') as f:
                    vid_val = f.read().strip().lower()
            except OSError:
                continue
            if vid_val != vid_target or pid_val != pid_target:
                continue

            dev_name = os.path.basename(dev_dir)
            iface_dirs = sorted(glob.glob(os.path.join(dev_dir, f'{dev_name}:*')))
            unbound = False
            drivers: List[str] = []
            for iface_dir in iface_dirs:
                drv_link = os.path.join(iface_dir, 'driver')
                if os.path.exists(drv_link):
                    drivers.append(os.path.basename(os.path.realpath(drv_link)))
                else:
                    unbound = True
            unbound = (len(drivers) == 0)
            matches.append({
                'dev_name': dev_name,
                'dev_dir': dev_dir,
                'unbound': unbound,
                'drivers': drivers,
            })
        return matches

    def _list_socketcan_interfaces(self) -> List[str]:
        """Lista interfaces de rede Linux do tipo CAN (`ARPHRD_CAN == 280`)."""
        ifaces: List[str] = []
        for net_path in sorted(glob.glob('/sys/class/net/*')):
            iface = os.path.basename(net_path)
            type_path = os.path.join(net_path, 'type')
            try:
                with open(type_path, 'r', encoding='utf-8') as f:
                    if int(f.read().strip(), 0) == _ARPHRD_CAN:
                        ifaces.append(iface)
            except (OSError, ValueError):
                continue
        return ifaces

    def _is_can_interface_down(self, iface: str) -> bool:
        """Verifica se interface SocketCAN está DOWN via `operstate` ou `SIOCGIFFLAGS` (`IFF_UP`)."""
        oper_path = f'/sys/class/net/{iface}/operstate'
        try:
            with open(oper_path, 'r', encoding='utf-8') as f:
                if f.read().strip().lower() == 'down':
                    return True
        except OSError:
            pass

        if HAS_FCNTL and hasattr(fcntl, 'ioctl'):
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                    ifreq = struct.pack('256s', iface.encode('ascii', errors='ignore')[:15])
                    res = fcntl.ioctl(s.fileno(), _SIOCGIFFLAGS, ifreq)
                    flags = struct.unpack('H', res[16:18])[0]
                    return (flags & _IFF_UP) == 0
            except OSError:
                pass

        flags_path = f'/sys/class/net/{iface}/flags'
        try:
            with open(flags_path, 'r', encoding='utf-8') as f:
                flags_val = int(f.read().strip(), 0)
                return (flags_val & _IFF_UP) == 0
        except (OSError, ValueError):
            pass

        return False

    def _get_net_ifindex(self, iface: str) -> int:
        if hasattr(socket, 'if_nametoindex'):
            try:
                return int(socket.if_nametoindex(iface))
            except OSError:
                pass
        with open(f'/sys/class/net/{iface}/ifindex', 'r', encoding='utf-8') as f:
            return int(f.read().strip(), 0)

    def _send_netlink_newlink(
        self,
        nl_sock: socket.socket,
        seq: int,
        ifindex: int,
        ifi_flags: int,
        ifi_change: int,
        attrs: bytes = b'',
    ) -> None:
        ifinfo = struct.pack('=BBHiII', socket.AF_UNSPEC, 0, 0, ifindex, ifi_flags, ifi_change)
        total_len = 16 + len(ifinfo) + len(attrs)
        nlhdr = struct.pack(
            '=IHHII',
            total_len,
            _RTM_NEWLINK,
            _NLM_F_REQUEST | _NLM_F_ACK,
            seq,
            0,
        )
        nl_sock.sendall(nlhdr + ifinfo + attrs)
        resp = nl_sock.recv(4096)
        if len(resp) >= 20:
            _, rtype, _, _, _ = struct.unpack_from('=IHHII', resp, 0)
            if rtype == _NLMSG_ERROR:
                err = struct.unpack_from('=i', resp, 16)[0]
                if err < 0:
                    raise OSError(-err, os.strerror(-err))

    def _netlink_set_can_up(self, iface: str, bitrate: int = _CAN_BITRATE_BPS) -> None:
        """
        Configura bitrate CAN (`1000000` bps) e ativa `IFF_UP` via `AF_NETLINK` puro em Python,
        sem depender de `iproute2` instalado no container.
        """
        if not hasattr(socket, 'AF_NETLINK'):
            raise RuntimeError('AF_NETLINK não suportado neste sistema operacional.')
        ifindex = self._get_net_ifindex(iface)
        can_bt = struct.pack('=8I', int(bitrate), 0, 0, 0, 0, 0, 0, 0)
        attr_bt = _nla_attr(_IFLA_CAN_BITTIMING, can_bt)
        attr_info_data = _nla_attr(_IFLA_INFO_DATA, attr_bt)
        attr_info_kind = _nla_attr(_IFLA_INFO_KIND, b'can\x00')
        attr_linkinfo = _nla_attr(_IFLA_LINKINFO, attr_info_kind + attr_info_data)

        nl_proto = getattr(socket, 'NETLINK_ROUTE', 0)
        nl_sock = socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, nl_proto)
        try:
            nl_sock.settimeout(2.0)
            nl_sock.bind((0, 0))
            self._send_netlink_newlink(nl_sock, 1, ifindex, 0, 0, attr_linkinfo)
            self._send_netlink_newlink(nl_sock, 2, ifindex, _IFF_UP, _IFF_UP, b'')
        finally:
            nl_sock.close()

    def _bring_can_interface_up(self, iface: str, bitrate: int = _CAN_BITRATE_BPS) -> None:
        ip_bin = shutil.which('ip')
        if ip_bin:
            try:
                res = subprocess.run(
                    [ip_bin, 'link', 'set', iface, 'up', 'type', 'can', 'bitrate', str(bitrate)],
                    check=False,
                    capture_output=True,
                    text=True,
                    timeout=3.0,
                )
                if res.returncode == 0:
                    return
            except Exception:
                pass
        self._netlink_set_can_up(iface, bitrate)

    def _ensure_socketcan_ready(self) -> None:
        """
        Prepara interfaces SocketCAN `gs_usb` (`0483:a30e`) no Linux:
          1. Se houver dispositivo USB `0483:a30e` sem driver e `gs_usb/new_id` existir,
             registra `"0483 a30e ff\\n"` (melhor esforço).
          2. Para toda interface `can*` (`ARPHRD_CAN == 280`) que esteja DOWN,
             sobe a `1000000` bps via `ip` ou fallback `AF_NETLINK`.
        """
        usb_can_devs = self._find_usb_devices_by_vid_pid('0483', 'a30e')
        new_id_path = '/sys/bus/usb/drivers/gs_usb/new_id'
        if any(d['unbound'] for d in usb_can_devs) and os.path.exists(new_id_path):
            try:
                with open(new_id_path, 'w', encoding='utf-8') as f:
                    f.write('0483 a30e ff\n')
                time.sleep(0.1)
            except (FileExistsError, OSError):
                pass

        for iface in self._list_socketcan_interfaces():
            if not iface.startswith('can'):
                continue
            if self._is_can_interface_down(iface):
                try:
                    self._bring_can_interface_up(iface, _CAN_BITRATE_BPS)
                    self.get_logger().info(
                        f'Interface SocketCAN {iface} configurada para {_CAN_BITRATE_BPS} bps e ativada (UP).'
                    )
                except Exception as exc:
                    now_mono = time.monotonic()
                    if (now_mono - self._last_discovery_diag_mono) >= 15.0:
                        self.get_logger().warn(
                            f'Falha ao ativar interface SocketCAN {iface} a {_CAN_BITRATE_BPS} bps: {exc}'
                        )

    def _list_candidate_ports(self, already_open: set) -> List[str]:
        candidates: List[str] = []

        # Portas explícitas configuradas via YAML (diferentes de "auto")
        for cfg_port in (self.left_serial_port, self.right_serial_port):
            if cfg_port and cfg_port.lower() != 'auto' and cfg_port not in already_open:
                if cfg_port not in candidates:
                    candidates.append(cfg_port)

        # Descoberta direta libusb-1.0 para SPARK MAX (0483:a30e)
        if HAS_LIBUSB:
            try:
                for usb_port in enumerate_sparkmax_usb_devices(SPARKMAX_VID, SPARKMAX_PID_CAN):
                    if usb_port not in already_open and usb_port not in candidates:
                        candidates.append(usb_port)
            except Exception as exc:
                self.get_logger().warn(f'Falha ao enumerar dispositivos libusb (0483:a30e): {exc}')

        # Descoberta automática serial USB (0483:5740)
        if HAS_PYSERIAL:
            try:
                usb_ports = sorted(
                    serial.tools.list_ports.comports(),
                    key=lambda p: str(p.device),
                )
                for p in usb_ports:
                    if p.vid == SPARKMAX_VID and p.pid in SPARKMAX_PIDS:
                        if p.device not in already_open and p.device not in candidates:
                            candidates.append(p.device)
            except Exception as exc:
                self.get_logger().warn(f'Falha ao enumerar portas USB: {exc}')

        return candidates

    def _is_socketcan_port(self, port_name: str) -> bool:
        if port_name.startswith('/'):
            return False
        if port_name.startswith(('can', 'vcan', 'slcan')):
            return True
        return port_name in self._list_socketcan_interfaces()

    def _inspect_probed_frame(
        self,
        frm: SparkMaxFrame,
        discovered_can_id: Optional[int],
        discovered_fw: Optional[str],
    ) -> Tuple[Optional[int], Optional[str]]:
        if API_PERIODIC_STATUS_0 <= frm.api_10bit <= 0x067:
            discovered_can_id = frm.device_id
        try:
            decoded = decode_frame(frm)
        except ValueError:
            decoded = None
        if decoded is not None:
            if decoded['type'] == 'firmware' and decoded.get('firmware'):
                discovered_fw = str(decoded['firmware'])
                if discovered_can_id is None and frm.device_id > 0:
                    discovered_can_id = frm.device_id
            elif decoded['type'] == 'param_legacy' and discovered_can_id is None:
                discovered_can_id = int(decoded['value_u32']) & 0x3F
        return discovered_can_id, discovered_fw

    def _build_probe_burst(self) -> bytes:
        return (
            build_usb_heartbeat_frame(enable=False, device_id=0)
            + build_firmware_query_frame(0)
        )

    def _probe_socketcan_port(self, iface: str) -> Optional[_ProbedPort]:
        if not HAS_SOCKETCAN:
            self._last_probe_errors[iface] = 'HAS_SOCKETCAN=False'
            return None
        try:
            sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        except Exception as exc:
            self._last_probe_errors[iface] = f'socket(): {type(exc).__name__}: {exc}'
            return None

        collected_frames: List[SparkMaxFrame] = []
        raw_rx_count = 0
        discovered_can_id: Optional[int] = None
        discovered_fw: Optional[str] = None

        try:
            if hasattr(sock, 'settimeout'):
                sock.settimeout(0.02)
            sock.bind((iface,))
            for can_frame in convert_serial_burst_to_socketcan(self._build_probe_burst()):
                try:
                    sock.sendall(can_frame)
                except BlockingIOError:
                    break
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.ENOBUFS):
                        break
                    raise

            deadline = time.monotonic() + 0.500
            while time.monotonic() < deadline:
                try:
                    raw = sock.recv(SOCKETCAN_FRAME_SIZE)
                except (socket.timeout, TimeoutError):
                    continue
                except BlockingIOError:
                    time.sleep(0.002)
                    continue
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        time.sleep(0.002)
                        continue
                    raise
                if not raw:
                    continue
                raw_rx_count += 1
                frm = unpack_socketcan_frame(raw)
                if frm is None:
                    continue
                collected_frames.append(frm)
                discovered_can_id, discovered_fw = self._inspect_probed_frame(
                    frm, discovered_can_id, discovered_fw
                )
                if discovered_can_id is not None and discovered_fw is not None:
                    break
        except Exception as exc:
            self._last_probe_errors[iface] = f'{type(exc).__name__}: {exc}'
            try:
                sock.close()
            except Exception:
                pass
            return None

        if not collected_frames and discovered_can_id is None:
            self._last_probe_errors[iface] = (
                f'0 quadros validos em 500 ms (raw_rx={raw_rx_count})'
            )
            try:
                sock.close()
            except Exception:
                pass
            return None

        sock.setblocking(False)
        self._last_probe_errors.pop(iface, None)

        return _ProbedPort(
            port_name=iface,
            transport='socketcan',
            ser=None,
            sock=sock,
            rx_buffer=bytearray(),
            discovered_can_id=discovered_can_id,
            firmware=discovered_fw,
            frames=collected_frames,
        )

    def _probe_serial_port(self, port_name: str) -> Optional[_ProbedPort]:
        if not HAS_PYSERIAL:
            return None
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
            ser.write(self._build_probe_burst())

            deadline = time.monotonic() + 0.150
            while time.monotonic() < deadline:
                waiting = ser.in_waiting
                chunk = ser.read(waiting if waiting > 0 else 12)
                if chunk:
                    rx_buf.extend(chunk)
                    frames, _ = extract_frames_from_buffer(rx_buf)
                    for frm in frames:
                        collected_frames.append(frm)
                        discovered_can_id, discovered_fw = self._inspect_probed_frame(
                            frm, discovered_can_id, discovered_fw
                        )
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

        if not collected_frames and discovered_can_id is None:
            try:
                ser.close()
            except Exception:
                pass
            return None

        return _ProbedPort(
            port_name=port_name,
            transport='serial',
            ser=ser,
            sock=None,
            rx_buffer=rx_buf,
            discovered_can_id=discovered_can_id,
            firmware=discovered_fw,
            frames=collected_frames,
        )

    def _probe_libusb_port(self, port_name: str) -> Optional[_ProbedPort]:
        if not HAS_LIBUSB:
            self._last_probe_errors[port_name] = 'HAS_LIBUSB=False'
            return None
        try:
            usb_dev = LibUsbSparkMaxTransport(port_name)
        except Exception as exc:
            self._last_probe_errors[port_name] = f'libusb open: {type(exc).__name__}: {exc}'
            return None

        collected_frames: List[SparkMaxFrame] = []
        discovered_can_id: Optional[int] = None
        discovered_fw: Optional[str] = None

        try:
            usb_dev.write_12b_burst(self._build_probe_burst())

            deadline = time.monotonic() + 0.300
            while time.monotonic() < deadline:
                frames = usb_dev.drain_frames()
                if frames:
                    for frm in frames:
                        collected_frames.append(frm)
                        discovered_can_id, discovered_fw = self._inspect_probed_frame(
                            frm, discovered_can_id, discovered_fw
                        )
                    if discovered_can_id is not None and discovered_fw is not None:
                        break
                else:
                    time.sleep(0.005)
        except Exception as exc:
            self._last_probe_errors[port_name] = f'{type(exc).__name__}: {exc}'
            try:
                usb_dev.close()
            except Exception:
                pass
            return None

        if not collected_frames:
            self._last_probe_errors[port_name] = '0 quadros validos em 300 ms (libusb)'
            try:
                usb_dev.close()
            except Exception:
                pass
            return None

        self._last_probe_errors.pop(port_name, None)
        return _ProbedPort(
            port_name=port_name,
            transport='libusb',
            ser=None,
            sock=None,
            usb_dev=usb_dev,
            rx_buffer=bytearray(),
            discovered_can_id=discovered_can_id,
            firmware=discovered_fw,
            frames=collected_frames,
        )

    def _probe_single_port(self, port_name: str) -> Optional[_ProbedPort]:
        """
        Abre `port_name` (`usb:<bus>:<addr>` via libusb, SocketCAN `can*` ou serial `/dev/ttyACM*`)
        e escuta os quadros Periodic Status para extrair `CAN ID` e firmware (`0x098`).
        Não envia Heartbeat habilitador durante a sonda (motor permanece seguro).
        """
        if port_name.startswith('usb:'):
            return self._probe_libusb_port(port_name)
        if self._is_socketcan_port(port_name):
            return self._probe_socketcan_port(port_name)
        return self._probe_serial_port(port_name)

    def _warn_tx_backpressure(self, channel: MotorChannel, exc: Exception) -> None:
        now_mono = time.monotonic()
        if (now_mono - channel.last_warn_mono) > 2.0:
            channel.last_warn_mono = now_mono
            self.get_logger().warn(
                f'Backpressure transitório TX SocketCAN em {channel.side.upper()} ({channel.port}): {exc}'
            )

    def _write_channel_frames(self, channel: MotorChannel, raw_12b_burst: bytes) -> bool:
        """Envia burst de quadros (múltiplo de 12B) pelo transporte ativo (`libusb`, `socketcan` ou `serial`)."""
        if not channel.connected:
            return False
        if channel.transport == 'libusb':
            if channel.usb_dev is None:
                return False
            channel.usb_dev.write_12b_burst(raw_12b_burst)
            return True
        if channel.transport == 'socketcan':
            if channel.sock is None:
                return False
            for can_frame in convert_serial_burst_to_socketcan(raw_12b_burst):
                try:
                    channel.sock.sendall(can_frame)
                except BlockingIOError as exc:
                    self._warn_tx_backpressure(channel, exc)
                    return False
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK, errno.ENOBUFS):
                        self._warn_tx_backpressure(channel, exc)
                        return False
                    raise
            return True
        if channel.ser is not None:
            channel.ser.write(raw_12b_burst)
            return True
        return False

    def _attach_probed_port(self, channel: MotorChannel, probed: _ProbedPort, fallback_used: bool) -> None:
        cid = probed.discovered_can_id if probed.discovered_can_id is not None else channel.expected_can_id
        channel.transport = probed.transport
        channel.ser = probed.ser
        channel.sock = probed.sock
        channel.usb_dev = probed.usb_dev
        channel.port = probed.port_name
        channel.rx_buffer = probed.rx_buffer
        channel.detected_can_id = cid
        channel.connected = True
        if probed.firmware:
            channel.firmware = probed.firmware
        channel.prev_position_rot = None
        channel.has_position_rx = False
        channel.last_rx_mono = 0.0

        # Aplica quadros iniciais coletados durante a sonda (atualiza last_rx_mono somente com status real)
        now_mono = time.monotonic()
        for frm in probed.frames:
            self._apply_frame_to_channel(channel, frm, now_mono)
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
            self._write_channel_frames(channel, cfg_burst)
        except Exception:
            pass

        if fallback_used:
            self.get_logger().warn(
                f'SPARK MAX ({probed.transport}) em {probed.port_name} reportou CAN ID={probed.discovered_can_id} '
                f'(esperado Left={self.left_can_id}, Right={self.right_can_id}). '
                f'Fallback determinístico ordenado -> {channel.side.upper()}. '
                f'Recomenda-se gravar CAN IDs 1 e 2 distintos via REV Hardware Client!'
            )
        else:
            self.get_logger().info(
                f'SPARK MAX {channel.side.upper()} conectado em {probed.port_name} ({probed.transport}) '
                f'| CAN ID={cid} | FW={channel.firmware}'
            )

    def _log_discovery_diagnostic(self, reason: str, candidates: List[str]) -> None:
        now_mono = time.monotonic()
        with self._lock:
            if self.left.connected and self.right.connected:
                return
            if (
                self._last_discovery_diag_mono > 0.0
                and (now_mono - self._last_discovery_diag_mono) < 15.0
            ):
                return
            self._last_discovery_diag_mono = now_mono
            left_status = f'OK({self.left.port})' if self.left.connected else 'OFFLINE'
            right_status = f'OK({self.right.port})' if self.right.connected else 'OFFLINE'

        can_net_status: List[str] = []
        for net_path in sorted(glob.glob('/sys/class/net/can*')):
            iface = os.path.basename(net_path)
            oper = '?'
            flags_str = '?'
            try:
                with open(os.path.join(net_path, 'operstate'), 'r', encoding='utf-8') as f:
                    oper = f.read().strip()
            except OSError:
                pass
            try:
                with open(os.path.join(net_path, 'flags'), 'r', encoding='utf-8') as f:
                    flags_str = f.read().strip()
            except OSError:
                pass
            can_net_status.append(f'{iface}(operstate={oper},flags={flags_str})')

        usb_a30e = self._find_usb_devices_by_vid_pid('0483', 'a30e')
        usb_a30e_desc = [
            f"{d['dev_name']}(drivers={d['drivers'] or ['NONE']},unbound={d['unbound']})"
            for d in usb_a30e
        ]
        gs_usb_loaded = os.path.isdir('/sys/bus/usb/drivers/gs_usb')

        acm_devs = sorted(glob.glob('/dev/ttyACM*'))
        usb_devs = sorted(glob.glob('/dev/ttyUSB*'))
        comports_desc: List[str] = []
        if HAS_PYSERIAL:
            try:
                for p in sorted(serial.tools.list_ports.comports(), key=lambda item: str(item.device)):
                    vid_str = f'0x{p.vid:04x}' if p.vid is not None else 'None'
                    pid_str = f'0x{p.pid:04x}' if p.pid is not None else 'None'
                    comports_desc.append(
                        f'{p.device}(vid={vid_str},pid={pid_str},desc={p.description})'
                    )
            except Exception as exc:
                comports_desc.append(f'erro_comports={exc}')

        libusb_devs = (
            enumerate_sparkmax_usb_devices(SPARKMAX_VID, SPARKMAX_PID_CAN)
            if HAS_LIBUSB
            else []
        )

        self.get_logger().warn(
            f'{reason} | Estado=[L:{left_status}, R:{right_status}] | '
            f'Candidatas={candidates or "nenhuma"} | '
            f'ProbeErrors={self._last_probe_errors or "nenhum"} | '
            f'HAS_LIBUSB={HAS_LIBUSB} | '
            f'libusb_0483:a30e={libusb_devs or "nenhum"} | '
            f'/sys/class/net/can*={can_net_status or "nenhuma"} | '
            f'USB_0483:a30e={usb_a30e_desc or "nenhum"} | '
            f'gs_usb_driver={gs_usb_loaded} | '
            f'/dev/ttyACM*={acm_devs or "nenhum"} | '
            f'/dev/ttyUSB*={usb_devs or "nenhum"} | '
            f'comports={comports_desc or "nenhum"}'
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
        cand_set = set(candidates)
        for stale_port in [k for k in list(self._last_probe_errors.keys()) if k not in cand_set]:
            self._last_probe_errors.pop(stale_port, None)
        if not candidates:
            self._log_discovery_diagnostic(
                reason='Nenhum SPARK MAX (SocketCAN can* / 0483:a30e ou USB-Serial 0483:5740) encontrado.',
                candidates=[],
            )
            return

        probed_list: List[_ProbedPort] = []
        for port_name in candidates:
            probed = self._probe_single_port(port_name)
            if probed is not None:
                probed_list.append(probed)

        if not probed_list:
            self._log_discovery_diagnostic(
                reason=f'Sonda SPARK MAX falhou em todas as portas candidatas ({", ".join(candidates)}).',
                candidates=candidates,
            )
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
                    p.close_transport()

            both_connected = self.left.connected and self.right.connected

        if not both_connected and len(probed_list) < len(candidates):
            failed_ports = [
                c for c in candidates if all(p.port_name != c for p in probed_list)
            ]
            self._log_discovery_diagnostic(
                reason=f'Sonda SPARK MAX falhou parcialmente nas portas ({", ".join(failed_ports)}).',
                candidates=candidates,
            )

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
        if not channel.connected or not channel.has_transport():
            return False
        try:
            return self._write_channel_frames(channel, frame)
        except Exception as exc:
            self.get_logger().error(
                f'Falha de escrita ({channel.transport or "usb"}) no motor {channel.side.upper()} ({channel.port}): {exc}'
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
        try:
            decoded = decode_frame(frm)
        except ValueError:
            return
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
        if not channel.connected:
            return
        if channel.transport == 'libusb':
            if channel.usb_dev is None:
                return
            try:
                for frm in channel.usb_dev.drain_frames():
                    self._apply_frame_to_channel(channel, frm, now_mono)
            except Exception as exc:
                self.get_logger().error(
                    f'Perda de conexão libusb no SPARK MAX {channel.side.upper()} ({channel.port}): {exc}'
                )
                channel.mark_disconnected()
            return
        if channel.transport == 'socketcan':
            if channel.sock is None:
                return
            try:
                while True:
                    try:
                        raw = channel.sock.recv(SOCKETCAN_FRAME_SIZE)
                    except BlockingIOError:
                        break
                    except OSError as exc:
                        if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                            break
                        raise
                    if not raw:
                        raise ConnectionResetError('SocketCAN fechado (EOF).')
                    frm = unpack_socketcan_frame(raw)
                    if frm is not None:
                        self._apply_frame_to_channel(channel, frm, now_mono)
            except Exception as exc:
                self.get_logger().error(
                    f'Perda de conexão SocketCAN no SPARK MAX {channel.side.upper()} ({channel.port}): {exc}'
                )
                channel.mark_disconnected()
            return

        if channel.ser is None:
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
        """Força 0.0 RPM/Duty e suspende Heartbeat habilitador para entrada imediata em freio/proteção."""
        channel.host_i_err = 0.0
        if not channel.connected or not channel.has_transport():
            return
        cid = channel.detected_can_id
        pkt = (
            build_duty_cycle_frame(0.0, device_id=cid)
            + build_velocity_frame(0.0, device_id=cid, pid_slot=self.pid_slot)
            + build_usb_heartbeat_frame(enable=False, device_id=cid)
            + build_nonrio_heartbeat_frame(enabled_mask=0x00)
        )
        try:
            self._write_channel_frames(channel, pkt)
        except Exception as exc:
            self.get_logger().error(
                f'Erro ao enviar bloqueio E-Stop ao SPARK MAX {channel.side.upper()}: {exc}'
            )
            channel.mark_disconnected()

    def _compute_duty_pi_setpoint(self, channel: MotorChannel) -> float:
        """Controlador Feedforward + PI de velocidade em malha fechada a 50 Hz (independe de Flash PID)."""
        if abs(channel.target_rpm) < 1.0:
            channel.host_i_err = 0.0
            return 0.0
        vbus = max(channel.bus_voltage_v, 10.5)
        free_speed_rpm = NEO_KV_RPM_PER_V * vbus
        ff_duty = channel.target_rpm / free_speed_rpm
        err_rpm = channel.target_rpm - channel.actual_rpm
        channel.host_i_err = max(
            -1000.0, min(1000.0, channel.host_i_err + err_rpm * 0.02)
        )
        i_term = max(-0.25, min(0.25, self.velocity_ki_duty * channel.host_i_err))
        duty = ff_duty + (self.velocity_kp_duty * err_rpm) + i_term
        return max(-1.0, min(1.0, duty))

    def _transmit_active_setpoint(self, channel: MotorChannel) -> None:
        """Transmite Heartbeat habilitador + Setpoint (Duty PI ou Velocity PID) a 50 Hz."""
        if not channel.connected or not channel.has_transport():
            return
        cid = channel.detected_can_id
        if self.control_mode == 'velocity':
            setpoint_frame = build_velocity_frame(
                channel.target_rpm, device_id=cid, pid_slot=self.pid_slot
            )
        else:
            duty = self._compute_duty_pi_setpoint(channel)
            setpoint_frame = build_duty_cycle_frame(duty, device_id=cid)
        pkt = (
            build_usb_heartbeat_frame(enable=True, device_id=cid)
            + build_nonrio_heartbeat_frame(enabled_mask=0xFF)
            + setpoint_frame
        )
        try:
            self._write_channel_frames(channel, pkt)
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
                if ch.connected and ch.has_transport():
                    try:
                        stop_pkt = (
                            build_velocity_frame(0.0, device_id=ch.detected_can_id, pid_slot=self.pid_slot)
                            + build_usb_heartbeat_frame(enable=False, device_id=ch.detected_can_id)
                            + build_nonrio_heartbeat_frame(enabled_mask=0x00)
                        )
                        self._write_channel_frames(ch, stop_pkt)
                        if ch.ser is not None:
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
