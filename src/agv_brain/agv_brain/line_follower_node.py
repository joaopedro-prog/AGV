#!/usr/bin/env python3
"""
Nó Controlador PID Seguidor de Linha + Supervisor Ultrassônico do AGV.

Comportamento:
1. Inicia em IDLE (Parado) para segurança.
2. Segue a máquina de estados do contrato v1.0:
   - HARDWARE_ESTOP_ACTIVE / RECOVERY_PENDING: reservado para botão físico
     de emergência (ESP32 GPIO 33), Watchdog 200ms ou botão E-STOP do Dashboard.
   - REMOTE_STOP_REQUESTED / STOP_CONFIRMED: parada controlada por rampa.
3. Supervisor dos 2x Sensores Ultrassônicos Frontais (HC-SR04):
   - Monitora /agv/ultrasonic_left, /agv/ultrasonic_right e /agv/obstacle_detected.
   - Se stop_on_obstacle=True e um obstáculo entrar na zona crítica (< 0.25m),
     pausa o movimento de seguidor de linha até o caminho desobstruir (sem travar
     o robô em emergência física permanente).
4. Controle PID suave com compensação de curvas para tração diferencial.
"""

import json
import math
import struct
import time
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool


def _normalize_angle(angle: float) -> float:
    """Normaliza ângulo em radianos para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


MOTION_PROFILES = {
    'SUAVE_CARGA': {
        'base_linear_speed': 0.20,
        'min_linear_speed': 0.10,
        'max_angular_speed': 1.60,
        'max_linear_accel': 0.25,
        'max_linear_decel': 0.45,
        'max_linear_jerk': 0.80,
        'max_angular_accel': 2.50,
        'curve_type': 's_curve',
    },
    'PADRAO': {
        'base_linear_speed': 0.35,
        'min_linear_speed': 0.15,
        'max_angular_speed': 2.80,
        'max_linear_accel': 0.50,
        'max_linear_decel': 0.80,
        'max_linear_jerk': 2.00,
        'max_angular_accel': 5.00,
        'curve_type': 's_curve',
    },
    'TURBO': {
        'base_linear_speed': 0.55,
        'min_linear_speed': 0.22,
        'max_angular_speed': 3.80,
        'max_linear_accel': 1.00,
        'max_linear_decel': 1.40,
        'max_linear_jerk': 5.00,
        'max_angular_accel': 8.00,
        'curve_type': 'trapezoidal',
    },
    'PRECISAO': {
        'base_linear_speed': 0.14,
        'min_linear_speed': 0.08,
        'max_angular_speed': 1.40,
        'max_linear_accel': 0.18,
        'max_linear_decel': 0.40,
        'max_linear_jerk': 0.60,
        'max_angular_accel': 2.00,
        'curve_type': 's_curve',
    },
}


class LineFollowerNode(Node):
    def __init__(self):
        super().__init__('line_follower')

        # Parâmetros dinâmicos
        self.declare_parameter('auto_start', False)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_line')
        self.declare_parameter('base_linear_speed', 0.35)
        self.declare_parameter('min_linear_speed', 0.15)
        self.declare_parameter('max_angular_speed', 2.80)
        self.declare_parameter('curve_slowdown_factor', 0.50)
        self.declare_parameter('kp', 3.20)
        self.declare_parameter('ki', 0.00)
        self.declare_parameter('kd', 0.25)
        self.declare_parameter('search_on_lost_line', True)
        self.declare_parameter('search_linear_speed', 0.12)
        self.declare_parameter('search_angular_speed', 1.20)
        self.declare_parameter('max_lost_line_time_sec', 4.0)
        self.declare_parameter('stop_on_obstacle', True)
        self.declare_parameter('ultrasonic_stop_distance_m', 0.25)

        # Parâmetros da Curva de Aceleração e Perfis de Movimento
        self.declare_parameter('motion_profile', 'PADRAO')
        self.declare_parameter('accel_curve_type', 's_curve')
        self.declare_parameter('max_linear_accel', 0.50)
        self.declare_parameter('max_linear_decel', 0.80)
        self.declare_parameter('max_linear_jerk', 2.00)
        self.declare_parameter('max_angular_accel', 5.00)

        self.active: bool = bool(self.get_parameter('auto_start').value)
        cmd_vel_topic: str = self.get_parameter('cmd_vel_topic').value
        self.stop_on_obstacle: bool = bool(self.get_parameter('stop_on_obstacle').value)
        self.us_stop_dist: float = max(
            0.05, min(2.50, float(self.get_parameter('ultrasonic_stop_distance_m').value))
        )
        self._syncing_obstacle_params: bool = False

        # Configuração ativa do Perfil e Curva de Aceleração
        self.active_profile: str = str(self.get_parameter('motion_profile').value).upper()
        self.curve_type: str = str(self.get_parameter('accel_curve_type').value).lower()
        if self.curve_type not in ('s_curve', 'trapezoidal', 'direto'):
            self.curve_type = 's_curve'
        self.base_speed: float = float(self.get_parameter('base_linear_speed').value)
        self.min_speed: float = float(self.get_parameter('min_linear_speed').value)
        self.max_ang_speed: float = float(self.get_parameter('max_angular_speed').value)
        self.max_accel: float = max(0.02, float(self.get_parameter('max_linear_accel').value))
        self.max_decel: float = max(0.02, float(self.get_parameter('max_linear_decel').value))
        self.max_jerk: float = max(0.05, float(self.get_parameter('max_linear_jerk').value))
        self.max_ang_accel: float = max(0.1, float(self.get_parameter('max_angular_accel').value))

        # Estado da máquina de estados
        self.state = 'IDLE' if not self.active else 'EM_MOVIMENTO'
        self.line_visible = False
        self.current_error = 0.0
        self.last_valid_error = 0.0
        self.prev_error = 0.0
        self.integral_error = 0.0

        self.us_left_dist = float('inf')
        self.us_right_dist = float('inf')
        self.obstacle_flag = False
        self.hw_safety_state = 'INIT'
        self.decel_target_speed = 0.0
        self.current_cmd_speed = 0.0
        self.current_cmd_ang = 0.0
        self.current_accel = 0.0
        self.current_jerk = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.mission_speed_scale = 1.0

        # Estado de odometria e manobra de curva seca T-90°
        self.branch_hint = 'CENTER'
        self.turn_consumed_for_hint = False
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False
        self.turn_phase = None
        self.turn_dir = 0.0
        self.turn_target_yaw = None
        self.turn_target_rad = 1.52
        self.turn_start_x = 0.0
        self.turn_start_y = 0.0
        self.turn_start_yaw = 0.0
        self._last_pivot_odom_yaw = None
        self.turn_phase_elapsed = 0.0
        self.turn_integrated_rad = 0.0
        self.turn_odom_accum_rad = 0.0
        self.last_turn_done_mono = -1e9
        self._pending_maneuver = None

        now = self.get_clock().now()
        self.last_control_time = now
        self.last_line_seen_time = now

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.emergency_pub = self.create_publisher(Twist, '/cmd_vel_emergency', 10)
        self.state_pub = self.create_publisher(String, '/agv/state', 10)
        self.profile_status_pub = self.create_publisher(String, '/agv/motion_profile_status', 10)
        self.obstacle_config_status_pub = self.create_publisher(
            String, '/agv/obstacle_config_status', 10
        )

        # Subscribers
        self.error_sub = self.create_subscription(
            Vector3, '/agv/line_error', self.line_error_callback, 10
        )
        self.command_sub = self.create_subscription(
            String, '/agv/command', self.command_callback, 10
        )
        self.obstacle_sub = self.create_subscription(
            Bool, '/agv/obstacle_detected', self.obstacle_callback, 10
        )
        self.us_left_sub = self.create_subscription(
            Range, '/agv/ultrasonic_left', self.us_left_callback, 10, raw=True
        )
        self.us_right_sub = self.create_subscription(
            Range, '/agv/ultrasonic_right', self.us_right_callback, 10, raw=True
        )
        self.hw_status_sub = self.create_subscription(
            String, '/agv/hardware_status', self.hw_status_callback, 10
        )
        self.profile_cmd_sub = self.create_subscription(
            String, '/agv/motion_profile_command', self.motion_profile_callback, 10
        )
        self.obstacle_config_sub = self.create_subscription(
            String, '/agv/obstacle_config_command', self.obstacle_config_callback, 10
        )
        self.mission_speed_scale_sub = self.create_subscription(
            Float32, '/agv/mission_speed_scale', self.mission_speed_scale_callback, 10
        )
        self.branch_hint_sub = self.create_subscription(
            String, '/agv/branch_hint', self.branch_hint_callback, 10
        )
        self.turn_trigger_sub = self.create_subscription(
            String, '/agv/turn_trigger', self.turn_trigger_callback, 10
        )
        self.maneuver_sub = self.create_subscription(
            String, '/agv/maneuver_command', self.maneuver_command_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        # Callback para alteração dinâmica via `ros2 param set`
        self.add_on_set_parameters_callback(self._on_parameters_set)

        # Service
        self.srv = self.create_service(
            SetBool, '/agv/set_following', self.set_following_callback
        )

        # Loop de controle a 30 Hz
        self.timer = self.create_timer(1.0 / 30.0, self.control_loop)

        self.get_logger().info(
            f'LineFollowerNode iniciado | Estado: {self.state} | '
            f'Perfil={self.active_profile} ({self.curve_type}) | '
            f'Ultrassônicos 2x HC-SR04 (corte={self.us_stop_dist:.2f}m, ativo={self.stop_on_obstacle})'
        )

    @staticmethod
    def _parse_raw_range(raw_msg) -> float:
        try:
            if isinstance(raw_msg, (bytes, bytearray, memoryview)):
                if len(raw_msg) < 16:
                    return float('inf')
                _, min_r, max_r, r = struct.unpack('<4f', bytes(raw_msg[-16:]))
            else:
                r = float(raw_msg.range)
                min_r = float(raw_msg.min_range)
                max_r = float(raw_msg.max_range)
            if math.isnan(r) or math.isinf(r) or r < min_r or r > max_r:
                return float('inf')
            return r
        except Exception:
            return float('inf')

    def us_left_callback(self, msg):
        self.us_left_dist = self._parse_raw_range(msg)

    def us_right_callback(self, msg):
        self.us_right_dist = self._parse_raw_range(msg)

    def _is_ultrasonic_blocked(self) -> bool:
        if not self.stop_on_obstacle:
            return False
        left_blocked = (0.02 < self.us_left_dist < self.us_stop_dist)
        right_blocked = (0.02 < self.us_right_dist < self.us_stop_dist)
        return self.obstacle_flag or left_blocked or right_blocked

    def line_error_callback(self, msg: Vector3):
        self.line_visible = (msg.z > 0.5)
        if self.line_visible:
            self.current_error = float(msg.x)
            self.last_valid_error = self.current_error
            self.last_line_seen_time = self.get_clock().now()

    def obstacle_callback(self, msg: Bool):
        self.obstacle_flag = bool(msg.data)

    def mission_speed_scale_callback(self, msg: Float32):
        """Aplica escala suave de velocidade enviada pelo mission_manager (clamp [0.25, 1.0])."""
        try:
            val = float(msg.data)
            if not math.isfinite(val):
                return
        except (TypeError, ValueError):
            return
        self.mission_speed_scale = max(0.25, min(1.0, val))

    def branch_hint_callback(self, msg: String):
        """Atualiza o hint ativo de bifurcação (CENTER, LEFT, RIGHT)."""
        hint = msg.data.strip().upper()
        if hint in ('CENTER', 'LEFT', 'RIGHT'):
            self.branch_hint = hint
            if hint == 'CENTER':
                self.turn_consumed_for_hint = False

    def odom_callback(self, msg: Odometry):
        """Atualiza pose odométrica e acumula rotação sem wrap durante PIVOT/PIVOT_180."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        siny_cosp = 2.0 * (ori.w * ori.z + ori.x * ori.y)
        cosy_cosp = 1.0 - 2.0 * (ori.y * ori.y + ori.z * ori.z)
        new_yaw = math.atan2(siny_cosp, cosy_cosp)
        if self.has_odom and self.turn_phase in ('PIVOT', 'PIVOT_180'):
            if self._last_pivot_odom_yaw is not None:
                self.turn_odom_accum_rad += abs(_normalize_angle(new_yaw - self._last_pivot_odom_yaw))
        self._last_pivot_odom_yaw = new_yaw
        self.odom_x = float(pos.x)
        self.odom_y = float(pos.y)
        self.odom_yaw = new_yaw
        self.has_odom = True

    def _start_pivot_180(self, turn_dir: float, target_yaw=None):
        """Inicia giro de 180° no lugar com integração angular sem wrap."""
        self.turn_phase = 'PIVOT_180'
        self.turn_dir = 1.0 if turn_dir >= 0.0 else -1.0
        self.turn_start_x = self.odom_x
        self.turn_start_y = self.odom_y
        self.turn_start_yaw = self.odom_yaw
        self.turn_target_yaw = target_yaw
        self._last_pivot_odom_yaw = self.odom_yaw
        self.turn_phase_elapsed = 0.0
        self.turn_integrated_rad = 0.0
        self.turn_odom_accum_rad = 0.0
        self._pending_maneuver = None
        self.get_logger().info(f'[GIRO 180] Iniciando PIVOT_180 (dir={self.turn_dir:+.0f})')

    @staticmethod
    def _parse_optional_float(val):
        if val is None:
            return None
        try:
            return float(val)
        except (TypeError, ValueError):
            return None

    def maneuver_command_callback(self, msg: String):
        """Processa comandos de manobra TURN_180 e TURN_90 de /agv/maneuver_command."""
        try:
            d = json.loads(msg.data)
            if not isinstance(d, dict):
                return
        except (json.JSONDecodeError, TypeError, ValueError):
            return

        mtype = str(d.get('type', '')).strip().upper()
        now_mono = time.monotonic()
        target_yaw = self._parse_optional_float(d.get('target_yaw'))

        if mtype == 'TURN_180':
            if (now_mono - self.last_turn_done_mono) <= 1.5 or self.turn_phase == 'PIVOT_180':
                return
            try:
                dir_val = float(d.get('dir', 1.0))
            except (TypeError, ValueError):
                dir_val = 1.0
            turn_dir = 1.0 if dir_val >= 0.0 else -1.0
            if self.active:
                self._start_pivot_180(turn_dir, target_yaw=target_yaw)
            elif not self._is_ultrasonic_blocked() and self.hw_safety_state not in (
                'HARDWARE_ESTOP_ACTIVE',
                'ESTOP_CLEARED_PENDING_RESET',
                'WATCHDOG_TIMEOUT',
                'DRIVER_FAULT',
            ):
                self._pending_maneuver = {
                    'type': 'TURN_180',
                    'dir': turn_dir,
                    'target_yaw': target_yaw,
                    'ts': now_mono,
                }
        elif mtype == 'TURN_90':
            side = str(d.get('side', '')).strip().upper()
            if side not in ('LEFT', 'RIGHT'):
                return
            if self.active and (now_mono - self.last_turn_done_mono) > 3.0 and self.turn_phase is None:
                dir_val = self._parse_optional_float(d.get('dir'))
                if dir_val is not None and math.isfinite(dir_val) and abs(dir_val) > 1e-6:
                    self.turn_dir = 1.0 if dir_val >= 0.0 else -1.0
                else:
                    self.turn_dir = 1.0 if side == 'LEFT' else -1.0

                raw_turn_rad = self._parse_optional_float(d.get('turn_rad'))
                if raw_turn_rad is not None and math.isfinite(raw_turn_rad):
                    self.turn_target_rad = max(0.75, min(1.75, raw_turn_rad))
                else:
                    self.turn_target_rad = 1.52

                self.turn_start_x = self.odom_x
                self.turn_start_y = self.odom_y
                self.turn_start_yaw = self.odom_yaw
                self.turn_target_yaw = target_yaw
                self._last_pivot_odom_yaw = self.odom_yaw
                self.turn_phase_elapsed = 0.0
                self.turn_integrated_rad = 0.0
                self.turn_odom_accum_rad = 0.0
                if bool(d.get('skip_creep', False)):
                    self.turn_phase = 'PIVOT'
                    self.get_logger().info(
                        f'[CURVA 90] Iniciando PIVOT direto (side={side}, turn_rad={self.turn_target_rad:.2f})'
                    )
                else:
                    self.turn_phase = 'CREEP'
                    self.get_logger().info(
                        f'[CURVA 90] Iniciando CREEP via manobra (side={side}, turn_rad={self.turn_target_rad:.2f})'
                    )

    def turn_trigger_callback(self, msg: String):
        """Dispara manobra CREEP + PIVOT ao detectar ramo T-90° ou quina L-90°."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            side = str(data.get('side', '')).strip().upper()
            kind = str(data.get('kind', 'T90')).strip().upper()
            ratio = float(data.get('ratio', 0.0))
            cy_norm = float(data.get('cy_norm', 0.0))
        except (json.JSONDecodeError, TypeError, ValueError):
            return

        if kind == 'T90' and self.turn_consumed_for_hint:
            return

        now_mono = time.monotonic()
        hint_matches = (
            (self.branch_hint in ('LEFT', 'RIGHT') and side == self.branch_hint)
            or (self.branch_hint == 'CENTER' and kind == 'L90' and side in ('LEFT', 'RIGHT'))
        )
        if (
            self.active
            and hint_matches
            and self.turn_phase is None
            and (now_mono - self.last_turn_done_mono) > 3.0
            and ratio >= 0.06
            and cy_norm >= 0.20
        ):
            self.turn_phase = 'CREEP'
            self.turn_dir = 1.0 if side == 'LEFT' else -1.0
            self.turn_start_x = self.odom_x
            self.turn_start_y = self.odom_y
            self.turn_start_yaw = self.odom_yaw
            self.turn_target_yaw = None
            self.turn_target_rad = 1.52
            self._last_pivot_odom_yaw = self.odom_yaw
            self.turn_phase_elapsed = 0.0
            self.turn_integrated_rad = 0.0
            self.turn_odom_accum_rad = 0.0
            self.get_logger().info(
                f'[CURVA {kind}] Iniciando CREEP (side={side}, ratio={ratio:.3f}, cy_norm={cy_norm:.3f})'
            )

    def hw_status_callback(self, msg: String):
        """Sincroniza FSM exclusivamente com a segurança física do ESP32 (NR-12)."""
        try:
            data = json.loads(msg.data)
            safety = str(data.get('safety_state', 'UNKNOWN')).upper()
        except Exception:
            return

        self.hw_safety_state = safety

        if safety in ('HARDWARE_ESTOP_ACTIVE', 'WATCHDOG_TIMEOUT', 'DRIVER_FAULT'):
            if self.state != 'HARDWARE_ESTOP_ACTIVE':
                self.get_logger().warn(f'Emergência de hardware ESP32 ({safety})! Cortando movimento.')
            self.active = False
            self.turn_phase = None
            self._pending_maneuver = None
            self.current_cmd_speed = 0.0
            self.current_cmd_ang = 0.0
            self.current_accel = 0.0
            self.current_jerk = 0.0
            self.state = 'HARDWARE_ESTOP_ACTIVE'
        elif safety == 'ESTOP_CLEARED_PENDING_RESET':
            self.active = False
            self.turn_phase = None
            self._pending_maneuver = None
            self.current_cmd_speed = 0.0
            self.current_cmd_ang = 0.0
            self.current_accel = 0.0
            self.current_jerk = 0.0
            self.state = 'RECOVERY_PENDING'
        elif safety == 'OK':
            if self.state in ('HARDWARE_ESTOP_ACTIVE', 'RECOVERY_PENDING'):
                self.state = 'IDLE'
                self.get_logger().info('Rearme confirmado pelo ESP32! AGV em estado IDLE.')

    def motion_profile_callback(self, msg: String):
        """Atualiza perfil de movimento e parâmetros da curva de aceleração em tempo real."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f'Comando inválido em /agv/motion_profile_command: {exc}')
            return

        if 'profile' in data:
            prof = str(data['profile']).upper()
            if prof in MOTION_PROFILES:
                cfg = MOTION_PROFILES[prof]
                self.active_profile = prof
                self.base_speed = cfg['base_linear_speed']
                self.min_speed = cfg['min_linear_speed']
                self.max_ang_speed = cfg['max_angular_speed']
                self.max_accel = cfg['max_linear_accel']
                self.max_decel = cfg['max_linear_decel']
                self.max_jerk = cfg['max_linear_jerk']
                self.max_ang_accel = cfg['max_angular_accel']
                self.curve_type = cfg['curve_type']
            elif prof == 'PERSONALIZADO':
                self.active_profile = 'PERSONALIZADO'

        custom_edited = False
        if 'curve_type' in data:
            ct = str(data['curve_type']).lower()
            if ct in ('s_curve', 'trapezoidal', 'direto') and ct != self.curve_type:
                self.curve_type = ct
                custom_edited = True
        if 'base_speed' in data:
            self.base_speed = max(0.05, min(0.80, float(data['base_speed'])))
            custom_edited = True
        if 'min_speed' in data:
            self.min_speed = max(0.04, min(self.base_speed, float(data['min_speed'])))
            custom_edited = True
        if 'max_angular_speed' in data:
            self.max_ang_speed = max(0.5, min(5.0, float(data['max_angular_speed'])))
            custom_edited = True
        if 'max_accel' in data:
            self.max_accel = max(0.05, min(3.0, float(data['max_accel'])))
            custom_edited = True
        if 'max_decel' in data:
            self.max_decel = max(0.05, min(4.0, float(data['max_decel'])))
            custom_edited = True
        if 'max_jerk' in data:
            self.max_jerk = max(0.10, min(15.0, float(data['max_jerk'])))
            custom_edited = True
        if 'max_angular_accel' in data:
            self.max_ang_accel = max(0.5, min(15.0, float(data['max_angular_accel'])))
            custom_edited = True

        if custom_edited and 'profile' not in data:
            self.active_profile = 'PERSONALIZADO'

        self.get_logger().info(
            f"[PERFIL MOVIMENTO] {self.active_profile} | curva={self.curve_type} | "
            f"v={self.base_speed:.2f} m/s | a={self.max_accel:.2f} m/s² | "
            f"d={self.max_decel:.2f} m/s² | J={self.max_jerk:.2f} m/s³"
        )
        self._publish_motion_profile_status()

    def obstacle_config_callback(self, msg: String):
        """Atualiza distância de corte e ativação da parada por obstáculo em tempo real."""
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f'Comando inválido em /agv/obstacle_config_command: {exc}')
            return

        params_to_set = []
        changed = False

        if 'stop_distance_m' in data:
            try:
                dist = float(data['stop_distance_m'])
                if not math.isfinite(dist):
                    raise ValueError('distância não finita')
            except (TypeError, ValueError) as exc:
                self.get_logger().warn(f'stop_distance_m inválido em /agv/obstacle_config_command: {exc}')
            else:
                clamped = round(max(0.05, min(2.50, dist)), 3)
                self.us_stop_dist = clamped
                params_to_set.append(
                    Parameter('ultrasonic_stop_distance_m', Parameter.Type.DOUBLE, clamped)
                )
                changed = True

        if 'stop_on_obstacle' in data:
            enabled = bool(data['stop_on_obstacle'])
            self.stop_on_obstacle = enabled
            params_to_set.append(
                Parameter('stop_on_obstacle', Parameter.Type.BOOL, enabled)
            )
            changed = True

        if not changed:
            return

        if params_to_set:
            self._syncing_obstacle_params = True
            try:
                self.set_parameters(params_to_set)
            except Exception as exc:
                self.get_logger().warn(f'Falha ao sincronizar parâmetros ROS 2 de obstáculo: {exc}')
            finally:
                self._syncing_obstacle_params = False

        self.get_logger().info(
            f'[OBSTÁCULO CONFIG] stop_distance_m={self.us_stop_dist:.2f}m | '
            f'stop_on_obstacle={self.stop_on_obstacle}'
        )
        self._publish_obstacle_config_status()

    def _on_parameters_set(self, params):
        """Aplica alterações dinâmicas via `ros2 param set` para parâmetros de obstáculo."""
        if self._syncing_obstacle_params:
            return SetParametersResult(successful=True)

        changed = False
        new_dist = self.us_stop_dist
        new_stop_on_obstacle = self.stop_on_obstacle

        for param in params:
            if param.name == 'ultrasonic_stop_distance_m':
                try:
                    val = float(param.value)
                    if not math.isfinite(val) or val < 0.05 or val > 2.50:
                        return SetParametersResult(
                            successful=False,
                            reason='ultrasonic_stop_distance_m deve estar entre 0.05 e 2.50 m',
                        )
                except (TypeError, ValueError):
                    return SetParametersResult(
                        successful=False,
                        reason='ultrasonic_stop_distance_m inválido',
                    )
                new_dist = round(val, 3)
                changed = True
            elif param.name == 'stop_on_obstacle':
                new_stop_on_obstacle = bool(param.value)
                changed = True

        if changed:
            self.us_stop_dist = new_dist
            self.stop_on_obstacle = new_stop_on_obstacle
            self.get_logger().info(
                f'[OBSTÁCULO PARAM] stop_distance_m={self.us_stop_dist:.2f}m | '
                f'stop_on_obstacle={self.stop_on_obstacle}'
            )
            self._publish_obstacle_config_status()

        return SetParametersResult(successful=True)

    def _apply_motion_profile_step(self, target_v: float, target_w: float, dt: float):
        """Aplica curva S (jerk limitado), trapezoidal ou passo direto sobre (target_v, target_w)."""
        self.last_target_v = float(target_v)
        self.last_target_w = float(target_w)

        v_cur = self.current_cmd_speed
        a_cur = self.current_accel
        dv = target_v - v_cur

        if self.curve_type == 'direto':
            v_next = target_v
            a_next = (v_next - v_cur) / dt
            jerk_now = (a_next - a_cur) / dt
            w_next = target_w
        elif self.curve_type == 'trapezoidal':
            max_step = (self.max_accel if dv >= 0.0 else self.max_decel) * dt
            if abs(dv) <= max_step:
                v_next = target_v
            else:
                v_next = v_cur + (max_step if dv >= 0.0 else -max_step)
            a_next = (v_next - v_cur) / dt
            jerk_now = (a_next - a_cur) / dt

            dw = target_w - self.current_cmd_ang
            w_step = self.max_ang_accel * dt
            if abs(dw) <= w_step:
                w_next = target_w
            else:
                w_next = self.current_cmd_ang + (w_step if dw >= 0.0 else -w_step)
        else:
            # S-Curve com limitação de Jerk (m/s^3) e desaceleração antecipada sem overshoot
            j_max = self.max_jerk
            if abs(dv) < 1e-4 and abs(a_cur) <= j_max * dt * 1.1:
                v_next = target_v
                a_next = 0.0
                jerk_now = (0.0 - a_cur) / dt
            else:
                if dv >= 0.0:
                    a_des = min(self.max_accel, math.sqrt(2.0 * j_max * dv))
                else:
                    a_des = max(-self.max_decel, -math.sqrt(2.0 * j_max * (-dv)))
                da_max = j_max * dt
                a_next = a_cur + max(-da_max, min(da_max, a_des - a_cur))
                jerk_now = (a_next - a_cur) / dt
                v_cand = v_cur + 0.5 * (a_cur + a_next) * dt
                if (dv >= 0.0 and v_cand >= target_v) or (dv < 0.0 and v_cand <= target_v):
                    v_next = target_v
                    a_next = 0.0
                else:
                    v_next = v_cand

            dw = target_w - self.current_cmd_ang
            w_step = self.max_ang_accel * dt
            if abs(dw) <= w_step:
                w_next = target_w
            else:
                w_next = self.current_cmd_ang + (w_step if dw >= 0.0 else -w_step)

        self.current_cmd_speed = v_next
        self.current_cmd_ang = w_next
        self.current_accel = a_next
        self.current_jerk = jerk_now
        return v_next, w_next

    def _publish_motion_profile_status(self):
        msg = String()
        msg.data = json.dumps({
            'profile': self.active_profile,
            'curve_type': self.curve_type,
            'base_speed': round(self.base_speed, 3),
            'min_speed': round(self.min_speed, 3),
            'max_angular_speed': round(self.max_ang_speed, 3),
            'max_accel': round(self.max_accel, 3),
            'max_decel': round(self.max_decel, 3),
            'max_jerk': round(self.max_jerk, 3),
            'max_angular_accel': round(self.max_ang_accel, 3),
            'target_v': round(self.last_target_v, 3),
            'profiled_v': round(self.current_cmd_speed, 3),
            'current_accel': round(self.current_accel, 3),
            'current_jerk': round(self.current_jerk, 3),
            'target_w': round(self.last_target_w, 3),
            'profiled_w': round(self.current_cmd_ang, 3),
        })
        self.profile_status_pub.publish(msg)

    def _publish_obstacle_config_status(self):
        msg = String()
        msg.data = json.dumps({
            'stop_distance_m': round(self.us_stop_dist, 3),
            'stop_on_obstacle': self.stop_on_obstacle,
        })
        self.obstacle_config_status_pub.publish(msg)

    def command_callback(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd in ('START', 'GO', 'RUN'):
            self._request_start()
        elif cmd in ('STOP', 'IDLE', 'PAUSE'):
            self._request_stop()
        elif cmd in ('RESET', 'REARM'):
            self._request_reset()

    def set_following_callback(self, request: SetBool.Request, response: SetBool.Response):
        if request.data:
            self._request_start()
            response.success = True
            response.message = 'AGV ativado (START).'
        else:
            self._request_stop()
            response.success = True
            response.message = 'Parada solicitada (STOP).'
        return response

    def _request_start(self):
        if self.hw_safety_state in ('HARDWARE_ESTOP_ACTIVE', 'ESTOP_CLEARED_PENDING_RESET', 'WATCHDOG_TIMEOUT', 'DRIVER_FAULT'):
            self.get_logger().warn(f'Comando START recusado: segurança hardware={self.hw_safety_state} (execute rearme!).')
            return
        if self._is_ultrasonic_blocked():
            self.get_logger().warn('Comando START recusado: obstáculo frontal nos sensores ultrassônicos!')
            return
        self.active = True
        self.state = 'EM_MOVIMENTO'
        self.integral_error = 0.0
        self.prev_error = 0.0
        self.last_line_seen_time = self.get_clock().now()
        if self._pending_maneuver is not None:
            pm = self._pending_maneuver
            self._pending_maneuver = None
            if (time.monotonic() - pm.get('ts', 0.0)) <= 1.0 and pm.get('type') == 'TURN_180':
                self._start_pivot_180(pm.get('dir', 1.0), target_yaw=pm.get('target_yaw'))
        self.get_logger().info('>>> AGV EM MOVIMENTO (Seguindo Linha) <<<')

    def _request_stop(self):
        self.active = False
        self.turn_phase = None
        self._pending_maneuver = None
        self.state = 'REMOTE_STOP_REQUESTED'
        self.get_logger().info('>>> PARADA REMOTA SOLICITADA (Desacelerando...) <<<')

    def _request_reset(self):
        if self.hw_safety_state in ('HARDWARE_ESTOP_ACTIVE', 'ESTOP_CLEARED_PENDING_RESET', 'WATCHDOG_TIMEOUT', 'DRIVER_FAULT'):
            self.get_logger().warn(f'Rearme local ignorado: aguardando /agv/reset_emergency do ESP32 (hw={self.hw_safety_state}).')
            return
        self.active = False
        self.turn_phase = None
        self.current_cmd_speed = 0.0
        self.current_cmd_ang = 0.0
        self.current_accel = 0.0
        self.current_jerk = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.mission_speed_scale = 1.0

        # Estado de odometria e manobra de curva seca T-90° / giro 180°
        self.branch_hint = 'CENTER'
        self.turn_consumed_for_hint = False
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False
        self.turn_phase = None
        self.turn_dir = 0.0
        self.turn_target_yaw = None
        self.turn_target_rad = 1.52
        self.turn_start_x = 0.0
        self.turn_start_y = 0.0
        self.turn_start_yaw = 0.0
        self._last_pivot_odom_yaw = None
        self.turn_phase_elapsed = 0.0
        self.turn_integrated_rad = 0.0
        self.turn_odom_accum_rad = 0.0
        self.last_turn_done_mono = -1e9
        self._pending_maneuver = None
        self.obstacle_flag = False
        self.state = 'IDLE'
        self.get_logger().info('>>> SISTEMA REARMADO PARA STANDBY (IDLE) <<<')

    def _publish_zero(self):
        t = Twist()
        self.cmd_pub.publish(t)
        self.current_cmd_speed = 0.0
        self.current_cmd_ang = 0.0
        self.current_accel = 0.0
        self.current_jerk = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.mission_speed_scale = 1.0

        self.turn_phase = None
        self.turn_dir = 0.0
        self.turn_target_yaw = None
        self.turn_target_rad = 1.52
        self.turn_phase_elapsed = 0.0
        self.turn_integrated_rad = 0.0
        self.turn_odom_accum_rad = 0.0
        self._pending_maneuver = None

    def _finish_pivot(self, now, label: str, turned_rad: float):
        """Finaliza manobra PIVOT/PIVOT_180 e para o giro imediatamente."""
        is_pivot_90 = (self.turn_phase == 'PIVOT') or (
            self.turn_phase is None and 'T-90' in label
        )
        if is_pivot_90 and self.branch_hint in ('LEFT', 'RIGHT'):
            self.turn_consumed_for_hint = True

        self.turn_phase = None
        self.turn_target_yaw = None
        self.turn_target_rad = 1.52
        self.last_turn_done_mono = time.monotonic()
        self.current_cmd_ang = 0.0
        self.current_cmd_speed = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.integral_error = 0.0
        self.prev_error = self.current_error
        self.last_line_seen_time = now
        self.cmd_pub.publish(Twist())
        self.get_logger().info(f'{label} Concluído (rad={turned_rad:.2f}) -> retomando PID')

    def control_loop(self):
        try:
            self._control_step()
        finally:
            self._publish_motion_profile_status()
            self._publish_obstacle_config_status()

    def _control_step(self):
        now = self.get_clock().now()
        dt = (now - self.last_control_time).nanoseconds / 1e9
        self.last_control_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / 30.0

        # Publica estado atual
        s_msg = String()
        s_msg.data = self.state
        self.state_pub.publish(s_msg)

        # 0. Respeita intertravamento físico de hardware / recuperação NR-12
        if self.state in ('HARDWARE_ESTOP_ACTIVE', 'RECOVERY_PENDING') and self.hw_safety_state not in ('INIT', 'OK'):
            self.turn_phase = None
            self._publish_zero()
            return

        # 1. Pausa por obstáculo nos 2x Ultrassônicos Frontais (pausa apenas a autonomia;
        #    não publica em /cmd_vel_emergency para permitir override total do joystick)
        if self.active and self._is_ultrasonic_blocked():
            self.turn_phase = None
            self._publish_zero()
            self.active = False
            if self.state != 'STOP_CONFIRMED':
                self.state = 'STOP_CONFIRMED'
                self.get_logger().info(
                    '>>> AUTONOMIA PAUSADA POR OBSTÁCULO FRONTAL (Joystick liberado) <<<'
                )
            return

        # 2. Trata Parada Solicitada (Rampa/Curva S de Desaceleração)
        if self.state == 'REMOTE_STOP_REQUESTED':
            self.turn_phase = None
            if abs(self.current_cmd_speed) > 0.015 or abs(self.current_accel) > 0.05:
                v_out, w_out = self._apply_motion_profile_step(0.0, 0.0, dt)
                t = Twist()
                t.linear.x = max(0.0, v_out)
                t.angular.z = w_out
                self.cmd_pub.publish(t)
            else:
                self._publish_zero()
                self.state = 'STOP_CONFIRMED'
                self.get_logger().info('>>> PARADA CONFIRMADA (Robô Imobilizado) <<<')
            return

        # 3. Estado IDLE ou STOP_CONFIRMED
        if not self.active:
            self.turn_phase = None
            self._publish_zero()
            return

        self.state = 'EM_MOVIMENTO'

        # 3.5 Manobra de Curva Seca 90° em Interseções em T (CREEP -> PIVOT)
        if self.turn_phase == 'CREEP':
            self.turn_phase_elapsed += dt
            v_creep = 0.15
            w_creep = 0.25 * self.turn_dir
            twist = Twist()
            twist.linear.x = v_creep
            twist.angular.z = w_creep
            self.cmd_pub.publish(twist)
            self.current_cmd_speed = v_creep
            self.current_cmd_ang = w_creep
            self.last_target_v = v_creep
            self.last_target_w = w_creep

            dist_moved = (
                math.hypot(self.odom_x - self.turn_start_x, self.odom_y - self.turn_start_y)
                if self.has_odom
                else self.turn_phase_elapsed * 0.15
            )
            if dist_moved >= 0.14 or self.turn_phase_elapsed >= 1.1:
                self.turn_phase = 'PIVOT'
                self.turn_phase_elapsed = 0.0
                self.turn_start_yaw = self.odom_yaw
                self._last_pivot_odom_yaw = self.odom_yaw
                self.turn_integrated_rad = 0.0
                self.turn_odom_accum_rad = 0.0
                self.get_logger().info('[CURVA T-90] Iniciando PIVOT')
            return

        if self.turn_phase in ('PIVOT', 'PIVOT_180'):
            is_180 = self.turn_phase == 'PIVOT_180'
            v_pivot = 0.0 if is_180 else 0.02
            w_pivot = 1.15 * self.turn_dir

            self.turn_phase_elapsed += dt
            self.turn_integrated_rad += abs(w_pivot) * dt
            turned_rad = (
                self.turn_odom_accum_rad
                if self.has_odom
                else self.turn_integrated_rad
            )
            if is_180:
                done = (
                    (turned_rad >= 2.70 and self.line_visible and abs(self.current_error) < 0.28)
                    or (turned_rad >= 3.12)
                    or (self.turn_phase_elapsed >= 4.0)
                )
                label = '[GIRO 180]'
            else:
                target_rad = max(0.75, min(1.75, float(self.turn_target_rad)))
                done = (
                    (turned_rad >= 0.75 * target_rad and self.line_visible and abs(self.current_error) < 0.28)
                    or (turned_rad >= target_rad)
                    or (self.turn_phase_elapsed >= 2.6)
                )
                label = '[CURVA T-90]'

            if done:
                self._finish_pivot(now, label, turned_rad)
                return

            twist = Twist()
            twist.linear.x = v_pivot
            twist.angular.z = w_pivot
            self.cmd_pub.publish(twist)
            self.current_cmd_speed = v_pivot
            self.current_cmd_ang = w_pivot
            self.last_target_v = v_pivot
            self.last_target_w = w_pivot
            return

        # 4. Controle PID quando em movimento
        time_lost = (now - self.last_line_seen_time).nanoseconds / 1e9
        max_lost_time = float(self.get_parameter('max_lost_line_time_sec').value)

        twist = Twist()
        base_speed = self.base_speed * self.mission_speed_scale
        min_speed = self.min_speed * self.mission_speed_scale
        if self.branch_hint in ('LEFT', 'RIGHT') and self.turn_phase is None:
            base_speed = min(base_speed, 0.16)
            min_speed = min(min_speed, 0.12)
        max_ang = self.max_ang_speed
        slowdown = float(self.get_parameter('curve_slowdown_factor').value)
        kp = float(self.get_parameter('kp').value)
        kd = float(self.get_parameter('kd').value)

        if self.line_visible:
            err = self.current_error
            deriv = (err - self.prev_error) / dt
            self.prev_error = err

            w_target = -(kp * err + kd * deriv)
            w_target = max(-max_ang, min(max_ang, w_target))

            err_abs = min(1.0, abs(err))
            v_target = max(min_speed, base_speed * (1.0 - err_abs * slowdown))

            v_out, w_out = self._apply_motion_profile_step(v_target, w_target, dt)
            twist.linear.x = v_out
            twist.angular.z = w_out
        else:
            if time_lost > max_lost_time:
                self._publish_zero()
                self.state = 'LOST_LINE_STOPPED'
                return
            v_target = float(self.get_parameter('search_linear_speed').value)
            turn_dir = 1.0 if self.last_valid_error < 0.0 else -1.0
            w_target = turn_dir * float(self.get_parameter('search_angular_speed').value)
            v_out, w_out = self._apply_motion_profile_step(v_target, w_target, dt)
            twist.linear.x = v_out
            twist.angular.z = w_out

        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
