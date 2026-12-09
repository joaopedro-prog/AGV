#!/usr/bin/env python3
"""
Nó de Ponte Serial USB/UART (Raspberry Pi <-> ESP32 Sensor & Safety Hub).
Implementação em conformidade estrita com o Contrato de Interface Serial v2.0:
  docs/contracts/protocolo_serial_esp32_rpi.md

Responsabilidades (Pós-Migração de Tração para REV SPARK MAX USB Direto):
  1. NÃO publica `/odom`, `/joint_states` nem `/agv/battery_voltage` e NÃO envia `$CMD`
     de velocidade (tração e odometria agora pertencem ao `sparkmax_driver`).
  2. Processa pacotes `$SENS,<seq>,<safety_state>,<us_left_cm>,<us_right_cm>,<imu_ok>,`
     `<ax>,<ay>,<az>,<gx>,<gy>,<gz>*<CRC16>` a 30 Hz com validação rigorosa de CRC16-CCITT
     (mantendo retrocompatibilidade com `$TELEM` legado para ultrassônicos e safety_state).
  3. Publica:
     - `/agv/ultrasonic_left` e `/agv/ultrasonic_right` (`sensor_msgs/Range`)
     - `/agv/obstacle_detected` (`std_msgs/Bool`)
     - `/imu/data_raw` (`sensor_msgs/Imu`, `frame_id: base_link`) sempre que `imu_ok == 1`
     - `/agv/esp32_safety_status` (`std_msgs/String` JSON @ 10 Hz)
     - `/cmd_vel_emergency` (`geometry_msgs/Twist`) imediatamente quando `safety_state`
       for `HARDWARE_ESTOP_ACTIVE` ou `ESTOP_CLEARED_PENDING_RESET`.
  4. Expõe o serviço `/agv/esp32_reset` (`std_srvs/srv/Trigger`) que envia `$RESET,<seq>*<CRC16>`.
"""

import glob
import json
import math
import os
import threading
import time
from typing import List, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

try:
    import serial
    HAS_PYSERIAL = True
    try:
        import serial.tools.list_ports
        HAS_LIST_PORTS = True
    except ImportError:
        HAS_LIST_PORTS = False
except ImportError:
    HAS_PYSERIAL = False
    HAS_LIST_PORTS = False


SAFETY_CODE_MAP = {
    0: 'OK',
    1: 'HARDWARE_ESTOP_ACTIVE',
    2: 'WATCHDOG_TIMEOUT',
    3: 'DRIVER_FAULT',
    4: 'ESTOP_CLEARED_PENDING_RESET',
}

ESTOP_STATES = ('HARDWARE_ESTOP_ACTIVE', 'ESTOP_CLEARED_PENDING_RESET')

# REV SPARK MAX USB CDC-ACM (0483:5740) — NUNCA abrir no serial_bridge
SPARKMAX_VID = 0x0483
SPARKMAX_PID = 0x5740

# Pontes USB-UART comuns em placas ESP32 (CP210x, CH340, CH9102, FT232R) e ESP32-S3/C3 nativo (303a:*)
ESP32_USB_UART_IDS: Tuple[Tuple[int, int], ...] = (
    (0x10C4, 0xEA60),
    (0x1A86, 0x7523),
    (0x1A86, 0x55D4),
    (0x0403, 0x6001),
)
ESP32_NATIVE_USB_VID = 0x303A

DEFAULT_FALLBACK_SERIAL_PORTS = [
    '/dev/agv_esp32',
    '/dev/ttyUSB0',
    '/dev/ttyUSB1',
]


def calculate_crc16(data_bytes: bytes) -> int:
    """
    Calcula CRC16-CCITT-FALSE (Polinômio: 0x1021, Init: 0xFFFF, XorOut: 0x0000).
    Abrange estritamente todos os bytes ASCII entre '$' e '*'.
    """
    crc = 0xFFFF
    for b in data_bytes:
        crc ^= (b << 8)
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def format_packet(payload: str) -> str:
    """Encapsula payload no padrão $<PAYLOAD>*<CRC16>\\r\\n."""
    crc = calculate_crc16(payload.encode('ascii'))
    return f'${payload}*{crc:04X}\r\n'


def _decode_safety_field(raw_field: str) -> str:
    txt = raw_field.strip().upper()
    try:
        code = int(txt)
        return SAFETY_CODE_MAP.get(code, 'UNKNOWN')
    except ValueError:
        return txt if txt else 'UNKNOWN'


class SerialBridgeNode(Node):
    """Ponte serial resiliente para o Hub Determinístico de Sensores e Segurança ESP32."""

    def __init__(self) -> None:
        super().__init__('serial_bridge')

        # Parâmetros configuráveis
        self.declare_parameter('serial_port', '/dev/agv_esp32')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('serial_timeout', 0.01)
        self.declare_parameter('auto_reconnect', True)
        self.declare_parameter('auto_detect_serial', True)
        self.declare_parameter('fallback_serial_ports', DEFAULT_FALLBACK_SERIAL_PORTS)
        self.declare_parameter('send_heartbeat', True)
        self.declare_parameter('rx_timeout_sec', 0.5)
        self.declare_parameter('obstacle_stop_distance_m', 0.25)
        self.declare_parameter('imu_frame_id', 'base_link')

        self.serial_port: str = str(self.get_parameter('serial_port').value)
        self.baud_rate: int = int(self.get_parameter('baud_rate').value)
        self.serial_timeout: float = float(self.get_parameter('serial_timeout').value)
        self.auto_reconnect: bool = bool(self.get_parameter('auto_reconnect').value)
        self.auto_detect_serial: bool = bool(self.get_parameter('auto_detect_serial').value)
        self.fallback_serial_ports: List[str] = [
            str(p) for p in self.get_parameter('fallback_serial_ports').value
        ]
        self.send_heartbeat: bool = bool(self.get_parameter('send_heartbeat').value)
        self.rx_timeout_sec: float = float(self.get_parameter('rx_timeout_sec').value)
        self.obstacle_stop_dist: float = float(self.get_parameter('obstacle_stop_distance_m').value)
        self.imu_frame_id: str = str(self.get_parameter('imu_frame_id').value)

        self._lock = threading.RLock()
        self.ser: Optional['serial.Serial'] = None
        self.active_serial_port: str = ''
        self.tx_seq: int = 0
        self.last_rx_seq: int = 0
        self.last_reconnect_attempt: float = 0.0
        self.last_connect_warn_time: float = 0.0
        self.last_connect_mono: float = 0.0
        self.last_rx_reset_mono: float = 0.0
        self.serial_connected: bool = False
        self.last_valid_rx_mono: float = 0.0
        self.crc_errors: int = 0
        self.consecutive_crc_errors: int = 0
        self.last_safety_state_str: str = 'DISCONNECTED'
        self.rx_buffer = bytearray()

        # Publishers exclusivos do Hub Auxiliar ESP32 (sem conflito com sparkmax_driver)
        self.us_left_pub = self.create_publisher(Range, '/agv/ultrasonic_left', 10)
        self.us_right_pub = self.create_publisher(Range, '/agv/ultrasonic_right', 10)
        self.obstacle_pub = self.create_publisher(Bool, '/agv/obstacle_detected', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.safety_status_pub = self.create_publisher(String, '/agv/esp32_safety_status', 10)
        self.emergency_pub = self.create_publisher(Twist, '/cmd_vel_emergency', 10)

        # Serviço dedicado de rearme físico/lógico da ESP32
        self.esp32_reset_srv = self.create_service(
            Trigger, '/agv/esp32_reset', self.esp32_reset_callback
        )

        # Subscriber para sincronização dinâmica da distância de obstáculo
        self.obstacle_config_sub = self.create_subscription(
            String,
            '/agv/obstacle_config_command',
            self._obstacle_config_callback,
            10,
        )

        self._connect_serial()

        # Leitura de baixa latência (50 Hz) + status/heartbeat (10 Hz)
        self.rx_timer = self.create_timer(1.0 / 50.0, self._serial_poll_loop)
        self.status_timer = self.create_timer(1.0 / 10.0, self._status_and_hb_loop)

        self.get_logger().info(
            f'SerialBridge v2.0 (ESP32 Sensor & Safety Hub) ativo | '
            f'Porta: {self.serial_port} @ {self.baud_rate} bps | CRC16-CCITT Ativo'
        )

    def _collect_usb_port_metadata(self) -> Tuple[Set[str], List[str], List[str]]:
        """
        Inspeciona `serial.tools.list_ports.comports()` para:
          1. Identificar portas REV SPARK MAX (0483:5740) que DEVEM ser ignoradas no fallback.
          2. Descobrir pontes USB-UART de ESP32 em `/dev/ttyUSB*` ou `/dev/ttyACM*`.
          3. Formatar descrição legível das portas visíveis para diagnóstico.
        """
        sparkmax_ports: Set[str] = set()
        esp32_usb_candidates: List[str] = []
        comports_desc: List[str] = []

        if not HAS_LIST_PORTS:
            return sparkmax_ports, esp32_usb_candidates, comports_desc

        try:
            ports = sorted(serial.tools.list_ports.comports(), key=lambda p: str(p.device))
        except Exception as exc:
            comports_desc.append(f'erro_comports={exc}')
            return sparkmax_ports, esp32_usb_candidates, comports_desc

        for p in ports:
            dev = str(p.device)
            vid_str = f'0x{p.vid:04x}' if p.vid is not None else 'None'
            pid_str = f'0x{p.pid:04x}' if p.pid is not None else 'None'
            comports_desc.append(f'{dev}(vid={vid_str},pid={pid_str},desc={p.description})')

            if p.vid == SPARKMAX_VID and p.pid == SPARKMAX_PID:
                sparkmax_ports.add(dev)
                try:
                    sparkmax_ports.add(os.path.realpath(dev))
                except OSError:
                    pass
                continue

            is_known_esp32 = (
                (p.vid, p.pid) in ESP32_USB_UART_IDS
                or p.vid == ESP32_NATIVE_USB_VID
            )
            if is_known_esp32 and dev.startswith(('/dev/ttyUSB', '/dev/ttyACM')):
                if dev not in esp32_usb_candidates:
                    esp32_usb_candidates.append(dev)

        return sparkmax_ports, esp32_usb_candidates, comports_desc

    def _is_sparkmax_port(self, port: str, sparkmax_ports: Set[str]) -> bool:
        if port in sparkmax_ports:
            return True
        try:
            return os.path.realpath(port) in sparkmax_ports
        except OSError:
            return False

    def _visible_dev_nodes(self) -> List[str]:
        patterns = ('/dev/agv_esp32*', '/dev/ttyUSB*', '/dev/ttyACM*', '/dev/serial*')
        found: Set[str] = set()
        for pat in patterns:
            for path in glob.glob(pat):
                found.add(path)
        return sorted(found)

    def _build_candidate_ports(
        self, sparkmax_ports: Set[str], esp32_usb_candidates: List[str]
    ) -> List[str]:
        candidates: List[str] = []
        if self.serial_port and not self._is_sparkmax_port(self.serial_port, sparkmax_ports):
            candidates.append(self.serial_port)

        if self.auto_detect_serial:
            for port in self.fallback_serial_ports:
                if (
                    port
                    and port not in candidates
                    and not self._is_sparkmax_port(port, sparkmax_ports)
                ):
                    candidates.append(port)

            for port in esp32_usb_candidates:
                if (
                    port
                    and port not in candidates
                    and not self._is_sparkmax_port(port, sparkmax_ports)
                ):
                    candidates.append(port)

        return candidates

    def _should_log_connect_warn(self, now_mono: float) -> bool:
        if self.last_connect_warn_time == 0.0 or (now_mono - self.last_connect_warn_time) >= 15.0:
            self.last_connect_warn_time = now_mono
            return True
        return False

    def _connect_serial(self) -> None:
        now_mono = time.monotonic()
        with self._lock:
            if not HAS_PYSERIAL:
                self.ser = None
                self.serial_connected = False
                self.active_serial_port = ''
                self.last_safety_state_str = 'DISCONNECTED'
                if self._should_log_connect_warn(now_mono):
                    self.get_logger().warn(
                        'Biblioteca pyserial indisponível; impossível abrir conexão serial com a ESP32.'
                    )
                return

            sparkmax_ports, esp32_usb_candidates, comports_desc = self._collect_usb_port_metadata()
            candidate_ports = self._build_candidate_ports(sparkmax_ports, esp32_usb_candidates)
            existing_ports = [port for port in candidate_ports if os.path.exists(port)]

            if not existing_ports:
                self.ser = None
                self.serial_connected = False
                self.active_serial_port = ''
                self.last_safety_state_str = 'DISCONNECTED'
                if self._should_log_connect_warn(now_mono):
                    visible_devs = self._visible_dev_nodes()
                    self.get_logger().warn(
                        f'Nenhuma porta serial da ESP32 encontrada | '
                        f'Verificadas={candidate_ports or "nenhuma"} | '
                        f'Visíveis em /dev={visible_devs or "nenhum"} | '
                        f'comports={comports_desc or "nenhum"}'
                    )
                return

            errors: List[str] = []
            for port in existing_ports:
                ser_cand = None
                try:
                    ser_cand = serial.Serial(
                        port=port,
                        baudrate=self.baud_rate,
                        timeout=self.serial_timeout,
                        write_timeout=0.05,
                        dsrdtr=False,
                        rtscts=False,
                    )
                    try:
                        ser_cand.dtr = False
                        ser_cand.rts = False
                    except OSError:
                        pass
                    # Garante que a porta responde a ioctl tty (rejeita UARTs inválidas com Errno 25)
                    _ = ser_cand.in_waiting
                    self.ser = ser_cand
                    self.rx_buffer.clear()
                    self.serial_connected = True
                    self.active_serial_port = port
                    self.last_connect_warn_time = 0.0
                    self.last_connect_mono = time.monotonic()
                    if port != self.serial_port:
                        self.get_logger().info(
                            f'Conexão serial ESP32 aberta em {port} @ {self.baud_rate} bps '
                            f'(fallback automático; porta primária configurada: {self.serial_port}).'
                        )
                    else:
                        self.get_logger().info(
                            f'Conexão serial ESP32 aberta em {port} @ {self.baud_rate} bps.'
                        )
                    return
                except Exception as exc:
                    if ser_cand is not None:
                        try:
                            ser_cand.close()
                        except Exception:
                            pass
                    errors.append(f'{port}: {exc}')

            self.ser = None
            self.serial_connected = False
            self.active_serial_port = ''
            self.last_safety_state_str = 'DISCONNECTED'
            if self._should_log_connect_warn(now_mono):
                visible_devs = self._visible_dev_nodes()
                self.get_logger().error(
                    f'Falha ao abrir portas seriais da ESP32 | '
                    f'Verificadas={candidate_ports} | '
                    f'Erros={"; ".join(errors)} | '
                    f'Visíveis em /dev={visible_devs or "nenhum"} | '
                    f'comports={comports_desc or "nenhum"}'
                )

    def _close_serial_locked(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.serial_connected = False
        self.active_serial_port = ''
        self.rx_buffer.clear()
        self.last_safety_state_str = 'DISCONNECTED'

    def esp32_reset_callback(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Envia pacote `$RESET,<seq>*<CRC16>\\r\\n` para a ESP32."""
        with self._lock:
            if self.ser is None or not self.ser.is_open:
                response.success = False
                response.message = 'Falha: Porta serial da ESP32 desconectada.'
                return response

            self.tx_seq = (self.tx_seq + 1) % 65536
            reset_pkt = format_packet(f'RESET,{self.tx_seq}')
            try:
                self.ser.write(reset_pkt.encode('ascii'))
                self.get_logger().info(f'Comando de rearme enviado à ESP32: {reset_pkt.strip()}')
                response.success = True
                response.message = 'Ordem de rearme ($RESET) transmitida à ESP32.'
            except Exception as exc:
                self._close_serial_locked()
                response.success = False
                response.message = f'Erro no envio serial à ESP32: {exc}'
        return response

    def _serial_poll_loop(self) -> None:
        now_mono = time.monotonic()
        with self._lock:
            if self.ser is not None and self.ser.is_open:
                try:
                    self._read_serial_packets_locked()
                except Exception as exc:
                    self.get_logger().error(f'Falha na leitura serial da ESP32: {exc}')
                    self._close_serial_locked()
            else:
                self.serial_connected = False
                if self.auto_reconnect and (now_mono - self.last_reconnect_attempt) >= 1.0:
                    self.last_reconnect_attempt = now_mono
                    self._connect_serial()

    def _status_and_hb_loop(self) -> None:
        now_mono = time.monotonic()
        with self._lock:
            # Envia Heartbeat opcional $HB,<seq>*<CRC16> à ESP32
            if self.send_heartbeat and self.ser is not None and self.ser.is_open:
                self.tx_seq = (self.tx_seq + 1) % 65536
                hb_pkt = format_packet(f'HB,{self.tx_seq}')
                try:
                    self.ser.write(hb_pkt.encode('ascii'))
                except Exception as exc:
                    self.get_logger().error(f'Erro de escrita $HB na ESP32: {exc}')
                    self._close_serial_locked()

            # Watchdog de silêncio RX: recupera ESP32 caso trave/entre em bootloader após queda USB
            ref_mono = max(self.last_connect_mono, self.last_valid_rx_mono)
            if (
                self.serial_connected
                and self.ser is not None
                and self.ser.is_open
                and ref_mono > 0.0
                and (now_mono - ref_mono) >= 5.0
                and (now_mono - self.last_rx_reset_mono) >= 8.0
            ):
                self.last_rx_reset_mono = now_mono
                self.get_logger().warn(
                    f'ESP32 em {self.active_serial_port} sem pacotes $SENS há '
                    f'{now_mono - ref_mono:.1f}s; executando pulso de reset via RTS.'
                )
                try:
                    self.ser.dtr = False
                    self.ser.rts = True
                    time.sleep(0.08)
                    self.ser.rts = False
                    self.rx_buffer.clear()
                except Exception as exc:
                    self.get_logger().error(f'Falha no pulso RTS de recuperação da ESP32: {exc}')
                    self._close_serial_locked()

            esp32_alive = (
                self.serial_connected
                and self.last_valid_rx_mono > 0.0
                and (now_mono - self.last_valid_rx_mono) <= self.rx_timeout_sec
            )
            if not esp32_alive:
                safety_str = 'DISCONNECTED'
            else:
                safety_str = self.last_safety_state_str

            # Mantém /cmd_vel_emergency ativo enquanto E-Stop na ESP32 estiver acionado/pendente
            if esp32_alive and safety_str in ESTOP_STATES:
                self.emergency_pub.publish(Twist())

            status_payload = {
                'esp32_connected': bool(esp32_alive),
                'safety_state': safety_str,
                'crc_errors': int(self.crc_errors),
            }

        msg = String()
        msg.data = json.dumps(status_payload, allow_nan=False)
        self.safety_status_pub.publish(msg)

    def _read_serial_packets_locked(self) -> None:
        """Lê bytes disponíveis e segmenta pacotes delimitados por `$` e `\\r\\n` (ou `\\n`)."""
        while self.ser is not None and self.ser.in_waiting > 0:
            chunk = self.ser.read(self.ser.in_waiting)
            if not chunk:
                break
            self.rx_buffer.extend(chunk)
            if len(self.rx_buffer) > 4096:
                del self.rx_buffer[:-1024]

            while True:
                start_idx = self.rx_buffer.find(b'$')
                if start_idx == -1:
                    self.rx_buffer.clear()
                    break

                if start_idx > 0:
                    del self.rx_buffer[:start_idx]

                nl_idx = self.rx_buffer.find(b'\n')
                if nl_idx == -1:
                    break

                raw_line = self.rx_buffer[:nl_idx].rstrip(b'\r').decode('ascii', errors='ignore')
                del self.rx_buffer[:nl_idx + 1]

                self._process_single_packet(raw_line)

    def _process_single_packet(self, packet_str: str) -> None:
        """Valida CRC16-CCITT e roteia `$SENS`, `$TELEM`, `$ACK_STOP` e `$ACK_RESET`."""
        star_pos = packet_str.rfind('*')
        if star_pos < 1 or not packet_str.startswith('$'):
            return

        payload = packet_str[1:star_pos]
        crc_str = packet_str[star_pos + 1:].strip()
        if len(crc_str) != 4:
            return

        try:
            expected_crc = int(crc_str, 16)
        except ValueError:
            return

        calculated_crc = calculate_crc16(payload.encode('ascii'))
        if expected_crc != calculated_crc:
            self.crc_errors += 1
            self.consecutive_crc_errors += 1
            if self.consecutive_crc_errors == 3:
                self.get_logger().warn(
                    'AVISO: 3 erros consecutivos de CRC16 detectados no link serial da ESP32.'
                )
            return

        self.consecutive_crc_errors = 0
        parts = payload.split(',')
        if not parts:
            return

        msg_type = parts[0].strip().upper()
        if msg_type == 'SENS' and len(parts) >= 12:
            self._handle_sens(parts)
        elif msg_type == 'TELEM' and len(parts) >= 9:
            self._handle_legacy_telem(parts)
        elif msg_type == 'ACK_STOP':
            self.get_logger().info('Confirmação ACK_STOP recebida da ESP32.')
        elif msg_type == 'ACK_RESET':
            self.get_logger().info(f'Confirmação ACK_RESET={parts[-1]} recebida da ESP32.')

    def _handle_sens(self, parts: List[str]) -> None:
        """
        Formato v2.0:
        $SENS,<seq>,<safety_state>,<us_left_cm>,<us_right_cm>,<imu_ok>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*<CRC16>
        """
        try:
            seq = int(parts[1])
            safety_str = _decode_safety_field(parts[2])
            us_left_cm = int(round(float(parts[3])))
            us_right_cm = int(round(float(parts[4])))
            imu_ok = int(parts[5])
            ax = float(parts[6])
            ay = float(parts[7])
            az = float(parts[8])
            gx = float(parts[9])
            gy = float(parts[10])
            gz = float(parts[11])
        except ValueError:
            return

        now_ros = self.get_clock().now()
        self.last_rx_seq = seq
        self.last_valid_rx_mono = time.monotonic()
        self.last_safety_state_str = safety_str

        # Acionamento imediato de /cmd_vel_emergency em E-Stop físico ou pendente de rearme
        if safety_str in ESTOP_STATES:
            self.emergency_pub.publish(Twist())

        # Publica ultrassônicos frontais e detecção de obstáculo
        self._publish_ultrasonics_and_obstacle(us_left_cm, us_right_cm, now_ros)

        # Publica IMU MPU6050 sempre que imu_ok == 1
        if imu_ok == 1 and all(math.isfinite(v) for v in (ax, ay, az, gx, gy, gz)):
            imu_msg = Imu()
            imu_msg.header.stamp = now_ros.to_msg()
            imu_msg.header.frame_id = self.imu_frame_id
            imu_msg.orientation_covariance[0] = -1.0  # IMU 6-DOF sem magnetômetro
            imu_msg.linear_acceleration.x = ax
            imu_msg.linear_acceleration.y = ay
            imu_msg.linear_acceleration.z = az
            imu_msg.angular_velocity.x = gx
            imu_msg.angular_velocity.y = gy
            imu_msg.angular_velocity.z = gz
            self.imu_pub.publish(imu_msg)

    def _handle_legacy_telem(self, parts: List[str]) -> None:
        """
        Retrocompatibilidade com pacote v1.0:
        $TELEM,<seq>,<tL>,<tR>,<wL>,<wR>,<vbat>,<us_dist>,<status>[,<us_left_cm>,<us_right_cm>]
        Extrai apenas safety_state e sensores ultrassônicos (sem publicar odometria/bateria).
        """
        try:
            seq = int(parts[1])
            dist_cm = int(round(float(parts[7])))
            safety_str = _decode_safety_field(parts[8])
            us_left_cm = int(round(float(parts[9]))) if len(parts) >= 11 else dist_cm
            us_right_cm = int(round(float(parts[10]))) if len(parts) >= 11 else dist_cm
        except ValueError:
            return

        now_ros = self.get_clock().now()
        self.last_rx_seq = seq
        self.last_valid_rx_mono = time.monotonic()
        self.last_safety_state_str = safety_str

        if safety_str in ESTOP_STATES:
            self.emergency_pub.publish(Twist())

        self._publish_ultrasonics_and_obstacle(us_left_cm, us_right_cm, now_ros)

    def _obstacle_config_callback(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (TypeError, ValueError) as exc:
            self.get_logger().warning(
                f'Payload JSON inválido em /agv/obstacle_config_command: {exc}'
            )
            return

        if not isinstance(payload, dict) or 'stop_distance_m' not in payload:
            self.get_logger().warning(
                'Comando em /agv/obstacle_config_command sem campo "stop_distance_m".'
            )
            return

        raw_val = payload['stop_distance_m']
        if isinstance(raw_val, bool):
            self.get_logger().warning(
                'Valor booleano inválido para "stop_distance_m".'
            )
            return

        try:
            dist = float(raw_val)
        except (TypeError, ValueError):
            self.get_logger().warning(
                f'Valor inválido para "stop_distance_m": {raw_val!r}'
            )
            return

        if not math.isfinite(dist):
            self.get_logger().warning(
                f'Valor não finito para "stop_distance_m": {raw_val!r}'
            )
            return

        clamped = max(0.05, min(2.50, dist))
        self.obstacle_stop_dist = clamped

        try:
            self.set_parameters([
                Parameter('obstacle_stop_distance_m', Parameter.Type.DOUBLE, clamped)
            ])
        except Exception as exc:
            self.get_logger().warning(
                f'Falha ao atualizar parâmetro obstacle_stop_distance_m: {exc}'
            )

        self.get_logger().info(
            f'Distância de detecção de obstáculo atualizada para {clamped:.2f} m'
        )

    def _publish_ultrasonics_and_obstacle(self, us_left_cm: int, us_right_cm: int, now_ros) -> None:
        self._publish_range(self.us_left_pub, 'ultrasonic_left_frame', us_left_cm, now_ros)
        self._publish_range(self.us_right_pub, 'ultrasonic_right_frame', us_right_cm, now_ros)

        valid_dists = [d for d in (us_left_cm, us_right_cm) if 0 < d <= 300]
        stop_cm = int(self.obstacle_stop_dist * 100)
        is_blocked = bool(valid_dists and min(valid_dists) < stop_cm)

        obs_msg = Bool()
        obs_msg.data = is_blocked
        self.obstacle_pub.publish(obs_msg)

    def _publish_range(self, pub, frame_id: str, dist_cm: int, now_ros) -> None:
        r_msg = Range()
        r_msg.header.stamp = now_ros.to_msg()
        r_msg.header.frame_id = frame_id
        r_msg.radiation_type = Range.ULTRASOUND
        r_msg.field_of_view = 0.28
        r_msg.min_range = 0.03
        r_msg.max_range = 3.0
        if 0 < dist_cm <= 300:
            r_msg.range = float(dist_cm) / 100.0
        else:
            r_msg.range = float('inf')
        pub.publish(r_msg)

    def destroy_node(self) -> None:
        with self._lock:
            self._close_serial_locked()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
