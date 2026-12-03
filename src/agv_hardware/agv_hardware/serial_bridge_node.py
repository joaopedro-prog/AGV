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

import json
import math
import os
import time
from typing import List, Optional

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, Range
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

try:
    import serial
    HAS_PYSERIAL = True
except ImportError:
    HAS_PYSERIAL = False


SAFETY_CODE_MAP = {
    0: 'OK',
    1: 'HARDWARE_ESTOP_ACTIVE',
    2: 'WATCHDOG_TIMEOUT',
    3: 'DRIVER_FAULT',
    4: 'ESTOP_CLEARED_PENDING_RESET',
}

ESTOP_STATES = ('HARDWARE_ESTOP_ACTIVE', 'ESTOP_CLEARED_PENDING_RESET')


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
        self.declare_parameter(
            'fallback_serial_ports',
            [
                '/dev/agv_esp32',
                '/dev/ttyUSB0',
                '/dev/ttyUSB1',
                '/dev/ttyACM0',
                '/dev/agv_esp32_uart',
                '/dev/serial0',
            ],
        )
        self.declare_parameter('mock_serial_if_disconnected', False)

        self.declare_parameter('wheel_radius', 0.0762)
        self.declare_parameter('wheel_separation', 0.468)
        self.declare_parameter('encoder_ticks_per_rev', 3436)
        self.declare_parameter('max_wheel_speed_rad_s', 15.0)

        self.declare_parameter('invert_left_motor', False)
        self.declare_parameter('invert_right_motor', False)
        self.declare_parameter('invert_left_encoder', False)
        self.declare_parameter('invert_right_encoder', False)

        self.declare_parameter('cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('obstacle_stop_distance_m', 0.25)
        self.declare_parameter('imu_frame_id', 'base_link')

        self.serial_port: str = str(self.get_parameter('serial_port').value)
        self.baud_rate: int = int(self.get_parameter('baud_rate').value)
        self.serial_timeout: float = float(self.get_parameter('serial_timeout').value)
        self.auto_reconnect: bool = bool(self.get_parameter('auto_reconnect').value)
        self.auto_detect_serial: bool = bool(self.get_parameter('auto_detect_serial').value)
        self.fallback_serial_ports: list = [
            str(p) for p in self.get_parameter('fallback_serial_ports').value
        ]
        self.mock_if_disconnected: bool = bool(self.get_parameter('mock_serial_if_disconnected').value)

        self.wheel_radius: float = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation: float = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev: int = int(self.get_parameter('encoder_ticks_per_rev').value)
        self.max_wheel_rad_s: float = float(self.get_parameter('max_wheel_speed_rad_s').value)

        self.invert_left_motor: bool = bool(self.get_parameter('invert_left_motor').value)
        self.invert_right_motor: bool = bool(self.get_parameter('invert_right_motor').value)
        self.invert_left_enc: bool = bool(self.get_parameter('invert_left_encoder').value)
        self.invert_right_enc: bool = bool(self.get_parameter('invert_right_encoder').value)

        self.cmd_vel_timeout: float = float(self.get_parameter('cmd_vel_timeout_sec').value)
        self.publish_odom_tf: bool = bool(self.get_parameter('publish_odom_tf').value)
        self.odom_frame_id: str = self.get_parameter('odom_frame_id').value
        self.base_frame_id: str = self.get_parameter('base_frame_id').value
        self.obstacle_stop_dist: float = float(self.get_parameter('obstacle_stop_distance_m').value)
        self.imu_frame_id: str = str(self.get_parameter('imu_frame_id').value)

        # Estado da conexão serial e protocolo
        self.ser: Optional["serial.Serial"] = None
        self.active_serial_port: str = self.serial_port
        self.tx_seq: int = 0
        self.last_rx_seq: int = 0
        self.last_reconnect_attempt = 0.0
        self.last_connect_warn_time = 0.0
        self.serial_connected = False
        self.odometry_valid = False
        self.crc_errors = 0
        self.consecutive_crc_errors = 0

        # Estado de Odometria
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_wheel_pos_rad = 0.0
        self.right_wheel_pos_rad = 0.0
        self.left_wheel_vel_rad_s = 0.0
        self.right_wheel_vel_rad_s = 0.0
        self.prev_ticks_left: Optional[int] = None
        self.prev_ticks_right: Optional[int] = None

        now = self.get_clock().now()
        self.last_odom_time = now
        self.last_valid_telem_time = now
        self.last_cmd_time = now

        # Estado de comando
        self.target_lin_x = 0.0
        self.target_ang_z = 0.0
        self.last_safety_state_str = "DISCONNECTED"

        # Buffer de recepção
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

        self._connect_serial()

        # Leitura de baixa latência (50 Hz) + status/heartbeat (10 Hz)
        self.rx_timer = self.create_timer(1.0 / 50.0, self._serial_poll_loop)
        self.status_timer = self.create_timer(1.0 / 10.0, self._status_and_hb_loop)

        self.get_logger().info(
            f'SerialBridge v2.0 (ESP32 Sensor & Safety Hub) ativo | '
            f'Porta: {self.serial_port} @ {self.baud_rate} bps | CRC16-CCITT Ativo'
        )

    def _connect_serial(self):
        now_ts = time.time()
        if not HAS_PYSERIAL:
            self.serial_connected = False
            self.odometry_valid = False
            if now_ts - self.last_connect_warn_time >= 15.0:
                self.last_connect_warn_time = now_ts
                self.get_logger().warn(
                    'Biblioteca pyserial indisponível; impossível abrir conexão serial com o ESP32.'
                )
            return

        candidate_ports = []
        if self.serial_port:
            candidate_ports.append(self.serial_port)
        if self.auto_detect_serial:
            for port in self.fallback_serial_ports:
                if port and port not in candidate_ports:
                    candidate_ports.append(port)

        existing_ports = [port for port in candidate_ports if os.path.exists(port)]
        if not existing_ports:
            self.ser = None
            self.serial_connected = False
            self.odometry_valid = False
            if now_ts - self.last_connect_warn_time >= 10.0:
                self.last_connect_warn_time = now_ts
                self.get_logger().warn(
                    f'Nenhuma porta serial do ESP32 encontrada (verificadas: {", ".join(candidate_ports)}). '
                    'Verifique o cabo USB, alimentação do ESP32 e as regras udev.'
                )
            return

        errors = []
        for port in existing_ports:
            try:
                self.ser = serial.Serial(
                    port=port,
                    baudrate=self.baud_rate,
                    timeout=self.serial_timeout
                )
                self.active_serial_port = port
                self.serial_connected = True
                self.rx_buffer.clear()
                self.prev_ticks_left = None
                self.prev_ticks_right = None
                self.last_connect_warn_time = 0.0
                if port != self.serial_port:
                    self.get_logger().info(
                        f'Conexão serial estabelecida em {port} @ {self.baud_rate} bps! '
                        f'(via fallback automático; porta primária configurada: {self.serial_port})'
                    )
                else:
                    self.get_logger().info(
                        f'Conexão serial estabelecida em {port} @ {self.baud_rate} bps!'
                    )
                return
            except Exception as exc:
                errors.append(f'{port}: {exc}')

        self.ser = None
        self.serial_connected = False
        self.odometry_valid = False
        if now_ts - self.last_connect_warn_time >= 10.0:
            self.last_connect_warn_time = now_ts
            self.get_logger().error(
                f'Falha ao abrir portas seriais disponíveis ({"; ".join(errors)}). '
                'Verifique permissões (grupo dialout) ou se a porta está ocupada.'
            )

    def cmd_vel_callback(self, msg: Twist):
        self.target_lin_x = msg.linear.x
        self.target_ang_z = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def reset_emergency_callback(self, request, response):
        """Envia pacote $RESET para o ESP32 e valida confirmação."""
        if self.ser is None or not self.ser.is_open:
            response.success = False
            response.message = 'Falha: Porta serial desconectada.'
            return response

        self.tx_seq = (self.tx_seq + 1) % 65536
        reset_pkt = format_packet(f'RESET,{self.tx_seq}')
        try:
            self.ser.write(reset_pkt.encode('ascii'))
            self.get_logger().info(f'Comando de rearme enviado: {reset_pkt.strip()}')
            response.success = True
            response.message = 'Ordem de rearme transmitida ao ESP32.'
        except Exception as exc:
            response.success = False
            response.message = f'Erro no envio: {exc}'
        return response

    def control_loop(self):
        now = self.get_clock().now()
        dt_cmd = (now - self.last_cmd_time).nanoseconds / 1e9

        # Watchdog de comando de software
        if dt_cmd > self.cmd_vel_timeout:
            lin_x = 0.0
            ang_z = 0.0
        else:
            lin_x = self.target_lin_x
            ang_z = self.target_ang_z

        v_left_m_s = lin_x - (ang_z * self.wheel_separation * 0.5)
        v_right_m_s = lin_x + (ang_z * self.wheel_separation * 0.5)

        w_left_rad_s = v_left_m_s / self.wheel_radius
        w_right_rad_s = v_right_m_s / self.wheel_radius

        w_left_rad_s = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, w_left_rad_s))
        w_right_rad_s = max(-self.max_wheel_rad_s, min(self.max_wheel_rad_s, w_right_rad_s))

        cmd_left = -w_left_rad_s if self.invert_left_motor else w_left_rad_s
        cmd_right = -w_right_rad_s if self.invert_right_motor else w_right_rad_s

        # 1. Envio de Comando Serial
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser = serial.Serial(
                    port=self.serial_port,
                    baudrate=self.baud_rate,
                    timeout=self.serial_timeout,
                    write_timeout=0.05,
                )
                self.rx_buffer.clear()
                self.serial_connected = True
                self.get_logger().info(f'Conexão serial ESP32 aberta em {self.serial_port}.')
            except Exception:
                self.ser = None
                self.serial_connected = False
                self.last_safety_state_str = 'DISCONNECTED'

    def _close_serial_locked(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.serial_connected = False
        self.rx_buffer.clear()
        self.last_safety_state_str = 'DISCONNECTED'

    def esp32_reset_callback(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        """Envia pacote `$RESET,<seq>*<CRC16>\\r\\n` para a ESP32."""
        with self._lock:
            if self.ser is None or not self.ser.is_open:
                response.success = False
                response.message = 'Falha: Porta serial da ESP32 desconectada.'
                return response

        # 3. Publicação de Status de Hardware (5 Hz)
        status_dict = {
            'serial_connected': self.serial_connected,
            'serial_port': self.active_serial_port if self.serial_connected else '',
            'odometry_valid': self.odometry_valid,
            'safety_state': self.last_safety_state_str,
            'crc_errors': self.crc_errors
        }
        status_msg = String()
        status_msg.data = json.dumps(status_dict)
        self.hw_status_pub.publish(status_msg)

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
