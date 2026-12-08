#!/usr/bin/env python3
"""
Nó do Dashboard Web e Servidor HMI Completo do AGV.

Responsabilidades:
1. Coleta telemetria e sensores em tempo real:
   - /odom (Odometria e velocidade real)
   - /agv/state (FSM: IDLE, EM_MOVIMENTO, REMOTE_STOP_REQUESTED, STOP_CONFIRMED,
                 HARDWARE_ESTOP_ACTIVE, RECOVERY_PENDING)
   - /agv/battery_voltage (Tensão da bateria)
   - /agv/line_error (Erro lateral da linha)
   - /agv/hardware_status (Link serial, CRC16 e segurança ESP32)
   - /agv/obstacle_detected (Alerta de obstáculo)
   - /imu/data_raw (Acelerômetro + Giroscópio MPU6050 I2C)
   - /agv/ultrasonic_left e /agv/ultrasonic_right (2x HC-SR04 Frontais)
   - /agv/motors_telemetry (Telemetria 20 Hz dos 2 motores REV NEO + SPARK MAX USB CAN ID 1 & 2)
   - /agv/line_debug_image e /camera/image_raw (Stream MJPEG ao vivo na porta 8080)
2. Publica comandos do operador:
   - /agv/command: START / STOP
   - /cmd_vel_emergency: Parada imediata prioridade 255
   - /cmd_vel_joy: Teleoperação manual prioridade 100
   - Chama serviços /agv/reset_emergency, /agv/clear_motor_faults,
     /agv/identify_left_motor e /agv/identify_right_motor
3. Servidor HTTP multi-thread em http://0.0.0.0:8080 (API REST + MJPEG Stream).
"""

from collections import deque
import copy
import http.server
import json
import math
import os
import socket
import socketserver
import struct
import threading
import time
import urllib.parse
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log as RosoutLog
from sensor_msgs.msg import Image, Imu, JointState, Range
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

try:
    import yaml
    HAS_YAML = True
except ImportError:
    HAS_YAML = False

try:
    import cv2
    import numpy as np
    HAS_CV2 = True
except ImportError:
    HAS_CV2 = False


class ThreadingHTTPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


class DashboardNode(Node):
    WHEEL_RADIUS = 0.0762
    WHEEL_SEPARATION = 0.468
    GEAR_RATIO = 20.0
    NEO_FREE_SPEED_RPM = 5676.0
    NEO_KT_NM_PER_A = 0.0181
    HISTORY_RATE_HZ = 10.0
    HISTORY_MAX_LEN = 600
    SPARKMAX_FAULT_BITS = (
        (0, 'Brownout'),
        (1, 'Overcurrent'),
        (2, 'IWDTReset'),
        (3, 'MotorFault'),
        (4, 'SensorFault'),
        (5, 'Stall'),
        (6, 'EEPROMCRC'),
        (7, 'Reserved7'),
        (8, 'CANTX'),
        (9, 'CANRX'),
        (10, 'HasReset'),
        (11, 'DRVFault'),
        (12, 'OtherFault'),
        (13, 'SoftLimitFwd'),
        (14, 'SoftLimitRev'),
        (15, 'HardLimit'),
    )

    def __init__(self):
        super().__init__('agv_dashboard_node')

        self.declare_parameter('web_port', 8080)
        self.port: int = int(self.get_parameter('web_port').value)

        self._lock = threading.Lock()
        self.start_time = time.monotonic()
        self._last_history_tick_time = self.start_time
        self.last_cam_time = 0.0
        self.last_debug_cam_time = 0.0
        self.last_imu_time = 0.0
        self.last_us_left_time = 0.0
        self.last_us_right_time = 0.0
        self.last_odom_time = 0.0
        self.last_line_time = 0.0
        self.last_cmd_line_time = 0.0
        self.last_cmd_joy_time = 0.0
        self.last_cmd_mux_time = 0.0
        self.last_joint_time = 0.0
        self.last_hw_time = 0.0
        self.last_motors_time = 0.0
        self.last_state_time = 0.0
        self.last_relay_status_time = 0.0
        self.last_web_teleop_time = 0.0
        self.last_loc_time = 0.0
        self.last_mission_time = 0.0
        self.last_map_time = 0.0
        self.last_marker_time = 0.0
        self._teleop_was_active = False
        self._has_joint_vel = False
        self._maps_dir: Optional[str] = self._find_maps_dir()
        self._maps_fallback_cache: Dict[str, Dict[str, Any]] = {}
        default_map_data = self._load_default_maps_fallback()

        # Estado integrador/térmico do fallback físico para simulação Gazebo
        self._sim_energy_wh = 0.0
        self._sim_pos_rot_l = 0.0
        self._sim_pos_rot_r = 0.0
        self._sim_temp_l = 28.0
        self._sim_temp_r = 28.0
        self._sim_prev_wl_rads = 0.0
        self._sim_prev_wr_rads = 0.0
        self._sim_iaccum_l = 0.0
        self._sim_iaccum_r = 0.0

        self.latest_raw_jpeg: Optional[bytes] = None
        self.latest_debug_jpeg: Optional[bytes] = None
        self.history: deque = deque(maxlen=self.HISTORY_MAX_LEN)
        self.rosout_logs: deque = deque(maxlen=400)
        self._log_seq: int = 0
        self.robot_hostname: str = socket.gethostname()
        self.deploy_info: Dict[str, Any] = self._load_deploy_info()
        self.motors_state: Dict[str, Any] = self._make_default_motors_block()

        # Estado interno de telemetria
        self.telemetry: Dict[str, Any] = {
            'server_time_s': 0.0,
            'state': 'IDLE',
            'battery_v': 12.0,
            'obstacle': False,
            'line_error': 0.0,
            'line_cy': 0.0,
            'line_visible': False,
            'line_mode': 'white_line',
            'odom_x': 0.0,
            'odom_y': 0.0,
            'odom_yaw_deg': 0.0,
            'speed_lin': 0.0,
            'speed_ang': 0.0,
            'cmd_line_lin': 0.0,
            'cmd_line_ang': 0.0,
            'cmd_joy_lin': 0.0,
            'cmd_joy_ang': 0.0,
            'cmd_mux_lin': 0.0,
            'cmd_mux_ang': 0.0,
            'cmd_wheel_left_m_s': 0.0,
            'cmd_wheel_right_m_s': 0.0,
            'cmd_wheel_left_rad_s': 0.0,
            'cmd_wheel_right_rad_s': 0.0,
            'real_wheel_left_m_s': 0.0,
            'real_wheel_right_m_s': 0.0,
            'real_wheel_left_rad_s': 0.0,
            'real_wheel_right_rad_s': 0.0,
            'vel_error_lin': 0.0,
            'vel_error_ang': 0.0,
            'serial_connected': False,
            'odometry_valid': False,
            'safety_state': 'INIT',
            'crc_errors': 0,
            # Câmera
            'camera_active': False,
            'debug_cam_active': False,
            # IMU MPU6050
            'imu_active': False,
            'imu_ax': 0.0,
            'imu_ay': 0.0,
            'imu_az': 0.0,
            'imu_gx': 0.0,
            'imu_gy': 0.0,
            'imu_gz': 0.0,
            'imu_yaw_rate_deg': 0.0,
            # 2x Sensores Ultrassônicos Frontais (HC-SR04)
            'us_active': False,
            'us_left_m': None,
            'us_right_m': None,
            'obstacle_stop_distance_m': 0.25,
            'stop_on_obstacle': True,
            # Relés 12V Raspberry Pi (K1 Ventoinha BCM 17 / K2 Fita LED BCM 27)
            'fan_on': True,
            'led_on': True,
            # Curva de Aceleração & Perfis de Movimento (/line_follower)
            'motion_profile': 'PADRAO',
            'motion_curve_type': 's_curve',
            'motion_base_speed': 0.35,
            'motion_max_accel': 0.50,
            'motion_max_decel': 0.80,
            'motion_max_jerk': 2.00,
            'target_lin_raw': 0.0,
            'motion_accel': 0.0,
            'motion_jerk': 0.0,
            # Motores Brushless REV NEO + SPARK MAX (CAN ID 1 Esq / CAN ID 2 Dir)
            'm_l_target_rpm': 0.0,
            'm_l_actual_rpm': 0.0,
            'm_l_current_a': 0.0,
            'm_l_voltage_v': 12.0,
            'm_l_temp_c': 28.0,
            'm_l_duty_pct': 0.0,
            'm_l_power_w': 0.0,
            'm_l_torque_nm': 0.0,
            'm_l_iaccum': 0.0,
            'm_r_target_rpm': 0.0,
            'm_r_actual_rpm': 0.0,
            'm_r_current_a': 0.0,
            'm_r_voltage_v': 12.0,
            'm_r_temp_c': 28.0,
            'm_r_duty_pct': 0.0,
            'm_r_power_w': 0.0,
            'm_r_torque_nm': 0.0,
            'm_r_iaccum': 0.0,
            # Localização híbrida, mapa topológico e gestão de missões (v2.0)
            'localization': {
                'map_name': str(default_map_data.get('name', 'armazem_logistico')),
                'localized': False,
                'current_node': None,
                'next_node': None,
                'edge_progress': 0.0,
                'remaining_m': 0.0,
                'off_track_m': 0.0,
                'x': 0.0,
                'y': 0.0,
                'yaw': 0.0,
                'last_marker_id': None,
                'confidence': 0.0,
                'learning_active': False,
                'learned_nodes_count': 0,
                'learned_distance_m': 0.0,
                'live_track': [],
            },
            'mission': {
                'state': 'IDLE',
                'paused': False,
                'manual_paused': False,
                'active_mission': None,
                'queue': [],
                'planned_path': [],
                'current_target': None,
                'wait_mode': 'manual',
                'wait_remaining_s': 0.0,
                'branch_hint': 'CENTER',
                'last_error': '',
            },
            'map_data': default_map_data,
            'last_marker': None,
        }

        # Subscribers básicos
        self.sub_state = self.create_subscription(String, '/agv/state', self._state_cb, 10)
        self.sub_bat = self.create_subscription(Float32, '/agv/battery_voltage', self._bat_cb, 10)
        self.sub_obs = self.create_subscription(Bool, '/agv/obstacle_detected', self._obs_cb, 10)
        self.sub_error = self.create_subscription(Vector3, '/agv/line_error', self._error_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.sub_hw = self.create_subscription(String, '/agv/hardware_status', self._hw_cb, 10)
        self.sub_esp32_safety = self.create_subscription(
            String, '/agv/esp32_safety_status', self._esp32_safety_cb, 10
        )
        self.sub_motors = self.create_subscription(
            String, '/agv/motors_telemetry', self._motors_telemetry_cb, 10
        )
        self.sub_relay_status = self.create_subscription(String, '/agv/relay_status', self._relay_status_cb, 10)
        self.sub_motion_profile = self.create_subscription(
            String, '/agv/motion_profile_status', self._motion_profile_cb, 10
        )
        self.sub_line_mode_status = self.create_subscription(
            String, '/agv/line_mode_status', self._line_mode_status_cb, 10
        )
        self.sub_obstacle_config_status = self.create_subscription(
            String, '/agv/obstacle_config_status', self._obstacle_config_status_cb, 10
        )
        self.sub_localization = self.create_subscription(
            String, '/agv/localization_status', self._localization_status_cb, 10
        )
        self.sub_mission = self.create_subscription(
            String, '/agv/mission_status', self._mission_status_cb, 10
        )
        self.sub_map_data = self.create_subscription(
            String, '/agv/map_data', self._map_data_cb, 10
        )
        self.sub_marker = self.create_subscription(
            String, '/agv/marker_detected', self._marker_detected_cb, 10
        )

        # Subscribers de Comando / Cinemática / Juntas (para Osciloscópio por Node)
        self.sub_cmd_line = self.create_subscription(Twist, '/cmd_vel_line', self._cmd_line_cb, 10)
        self.sub_cmd_joy = self.create_subscription(Twist, '/cmd_vel_joy', self._cmd_joy_cb, 10)
        self.sub_cmd_mux_sim = self.create_subscription(Twist, '/cmd_vel', self._cmd_mux_cb, 10)
        self.sub_cmd_mux_hw = self.create_subscription(Twist, '/diff_cont/cmd_vel_unstamped', self._cmd_mux_cb, 10)
        self.sub_joint_states = self.create_subscription(JointState, '/joint_states', self._joint_states_cb, 10)

        # Subscribers de Sensores Ricos (Câmera, IMU e 2x Ultrassônicos Frontais)
        self.sub_cam_raw = self.create_subscription(Image, '/camera/image_raw', self._cam_raw_cb, 5)
        self.sub_cam_dbg = self.create_subscription(Image, '/agv/line_debug_image', self._cam_dbg_cb, 5)
        self.sub_imu = self.create_subscription(Imu, '/imu/data_raw', self._imu_cb, 10)
        self.sub_us_left = self.create_subscription(Range, '/agv/ultrasonic_left', self._us_left_cb, 10, raw=True)
        self.sub_us_right = self.create_subscription(Range, '/agv/ultrasonic_right', self._us_right_cb, 10, raw=True)

        # Subscriber nativo de logs ROS 2 (/rosout -> AGVLog / estilo RioLog no Dashboard)
        rosout_qos = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_rosout = self.create_subscription(RosoutLog, '/rosout', self._rosout_cb, rosout_qos)

        # Publishers
        self.pub_cmd = self.create_publisher(String, '/agv/command', 10)
        self.pub_emergency = self.create_publisher(Twist, '/cmd_vel_emergency', 10)
        self.pub_teleop = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        self.pub_relay_cmd = self.create_publisher(String, '/agv/relay_command', 10)
        self.pub_motion_profile = self.create_publisher(String, '/agv/motion_profile_command', 10)
        self.pub_line_mode = self.create_publisher(String, '/agv/line_mode_command', 10)
        self.pub_obstacle_config = self.create_publisher(String, '/agv/obstacle_config_command', 10)
        self.pub_mission_cmd = self.create_publisher(String, '/agv/mission_command', 10)
        self.pub_map_cmd = self.create_publisher(String, '/agv/map_command', 10)
        self.pub_loc_cmd = self.create_publisher(String, '/agv/localization_command', 10)

        # Service Clients de Rearme e Diagnóstico SPARK MAX
        self.cli_reset = self.create_client(Trigger, '/agv/reset_emergency')
        self.cli_clear_motor_faults = self.create_client(Trigger, '/agv/clear_motor_faults')
        self.cli_identify_left = self.create_client(Trigger, '/agv/identify_left_motor')
        self.cli_identify_right = self.create_client(Trigger, '/agv/identify_right_motor')

        # Timer 10 Hz de amostragem histórica para os gráficos de escopo
        self.history_timer = self.create_timer(1.0 / self.HISTORY_RATE_HZ, self._record_history_tick)

        # Inicia Servidor HTTP Multi-Thread em thread separada
        self._start_http_server()

        self.get_logger().info(
            f'Dashboard Web Completo AGV iniciado na porta {self.port} '
            f'(API REST + MJPEG + SPARK MAX Dual NEO + IMU + 2x Ultrassônicos | OpenCV={HAS_CV2})!'
        )

    @staticmethod
    def _make_default_motor_dict(can_id: int) -> Dict[str, Any]:
        return {
            'can_id': int(can_id),
            'port': '--',
            'connected': False,
            'firmware': '24.0.x',
            'target_rpm': 0.0,
            'actual_rpm': 0.0,
            'rpm_error': 0.0,
            'target_wheel_rad_s': 0.0,
            'actual_wheel_rad_s': 0.0,
            'wheel_speed_m_s': 0.0,
            'position_rot': 0.0,
            'wheel_distance_m': 0.0,
            'duty_cycle': 0.0,
            'bus_voltage_v': 12.0,
            'applied_voltage_v': 0.0,
            'current_a': 0.0,
            'power_w': 0.0,
            'temperature_c': 28.0,
            'torque_nm': 0.0,
            'i_accum': 0.0,
            'inverted': False,
            'idle_mode': 'BRAKE',
            'faults_mask': 0,
            'sticky_faults_mask': 0,
            'active_faults': [],
            'sticky_faults': [],
        }

    def _make_default_motors_block(self) -> Dict[str, Any]:
        return {
            'driver_mode': 'sparkmax_usb',
            'firmware_target': '24.0.x',
            'both_connected': False,
            'estop_blocked': False,
            'gear_ratio': self.GEAR_RATIO,
            'wheel_radius_m': self.WHEEL_RADIUS,
            'total_current_a': 0.0,
            'total_power_w': 0.0,
            'avg_bus_voltage_v': 12.0,
            'energy_wh': 0.0,
            'left': self._make_default_motor_dict(1),
            'right': self._make_default_motor_dict(2),
        }

    @classmethod
    def _decode_fault_mask(cls, mask: int) -> List[str]:
        m = int(mask) & 0xFFFF
        if m == 0:
            return []
        return [name for bit, name in cls.SPARKMAX_FAULT_BITS if (m >> bit) & 1]

    def _normalize_motor_side(
        self, raw: Any, can_id: int, gear_ratio: float, wheel_radius: float
    ) -> Dict[str, Any]:
        base = self._make_default_motor_dict(can_id)
        if not isinstance(raw, dict):
            return base
        base['can_id'] = int(raw.get('can_id', can_id))
        base['port'] = str(raw.get('port', '--') or '--')
        base['connected'] = bool(raw.get('connected', False))
        base['firmware'] = str(raw.get('firmware', '24.0.x') or '24.0.x')

        t_rpm = float(raw.get('target_rpm', 0.0) or 0.0)
        a_rpm = float(raw.get('actual_rpm', 0.0) or 0.0)
        base['target_rpm'] = round(t_rpm, 1)
        base['actual_rpm'] = round(a_rpm, 1)
        base['rpm_error'] = round(float(raw.get('rpm_error', t_rpm - a_rpm)), 1)

        rad_per_rpm = (2.0 * math.pi) / (60.0 * max(1e-6, gear_ratio))
        t_wrads = float(raw.get('target_wheel_rad_s', t_rpm * rad_per_rpm))
        a_wrads = float(raw.get('actual_wheel_rad_s', a_rpm * rad_per_rpm))
        w_ms = float(raw.get('wheel_speed_m_s', a_wrads * wheel_radius))
        pos_rot = float(raw.get('position_rot', 0.0) or 0.0)
        dist_m = float(
            raw.get(
                'wheel_distance_m',
                (pos_rot / max(1e-6, gear_ratio)) * (2.0 * math.pi * wheel_radius),
            )
        )

        duty = float(raw.get('duty_cycle', 0.0) or 0.0)
        vbus = float(raw.get('bus_voltage_v', 12.0) or 0.0)
        vapp = float(raw.get('applied_voltage_v', duty * vbus))
        cur = max(0.0, float(raw.get('current_a', 0.0) or 0.0))
        pwr = float(raw.get('power_w', abs(vapp) * cur))
        temp_c = float(raw.get('temperature_c', 28.0) or 28.0)
        trq = float(raw.get('torque_nm', self.NEO_KT_NM_PER_A * cur * gear_ratio))
        i_acc = float(raw.get('i_accum', 0.0) or 0.0)

        f_mask = int(raw.get('faults_mask', 0) or 0) & 0xFFFF
        sf_mask = int(raw.get('sticky_faults_mask', 0) or 0) & 0xFFFF
        act_list = raw.get('active_faults')
        stk_list = raw.get('sticky_faults')

        base['target_wheel_rad_s'] = round(t_wrads, 3)
        base['actual_wheel_rad_s'] = round(a_wrads, 3)
        base['wheel_speed_m_s'] = round(w_ms, 3)
        base['position_rot'] = round(pos_rot, 2)
        base['wheel_distance_m'] = round(dist_m, 3)
        base['duty_cycle'] = round(duty, 4)
        base['bus_voltage_v'] = round(vbus, 2)
        base['applied_voltage_v'] = round(vapp, 2)
        base['current_a'] = round(cur, 2)
        base['power_w'] = round(pwr, 2)
        base['temperature_c'] = round(temp_c, 1)
        base['torque_nm'] = round(trq, 3)
        base['i_accum'] = round(i_acc, 4)
        base['inverted'] = bool(raw.get('inverted', False))
        idle_raw = str(raw.get('idle_mode', 'BRAKE') or 'BRAKE').upper()
        base['idle_mode'] = 'COAST' if 'COAST' in idle_raw else 'BRAKE'
        base['faults_mask'] = f_mask
        base['sticky_faults_mask'] = sf_mask
        base['active_faults'] = (
            [str(x) for x in act_list]
            if isinstance(act_list, list) and (len(act_list) > 0 or f_mask == 0)
            else self._decode_fault_mask(f_mask)
        )
        base['sticky_faults'] = (
            [str(x) for x in stk_list]
            if isinstance(stk_list, list) and (len(stk_list) > 0 or sf_mask == 0)
            else self._decode_fault_mask(sf_mask)
        )
        return base

    def _sync_flat_motor_telemetry(self):
        l_m = self.motors_state['left']
        r_m = self.motors_state['right']
        t = self.telemetry
        t['m_l_target_rpm'] = float(l_m['target_rpm'])
        t['m_l_actual_rpm'] = float(l_m['actual_rpm'])
        t['m_l_current_a'] = float(l_m['current_a'])
        t['m_l_voltage_v'] = float(l_m['bus_voltage_v'])
        t['m_l_temp_c'] = float(l_m['temperature_c'])
        t['m_l_duty_pct'] = round(float(l_m['duty_cycle']) * 100.0, 2)
        t['m_l_power_w'] = float(l_m['power_w'])
        t['m_l_torque_nm'] = float(l_m['torque_nm'])
        t['m_l_iaccum'] = float(l_m['i_accum'])

        t['m_r_target_rpm'] = float(r_m['target_rpm'])
        t['m_r_actual_rpm'] = float(r_m['actual_rpm'])
        t['m_r_current_a'] = float(r_m['current_a'])
        t['m_r_voltage_v'] = float(r_m['bus_voltage_v'])
        t['m_r_temp_c'] = float(r_m['temperature_c'])
        t['m_r_duty_pct'] = round(float(r_m['duty_cycle']) * 100.0, 2)
        t['m_r_power_w'] = float(r_m['power_w'])
        t['m_r_torque_nm'] = float(r_m['torque_nm'])
        t['m_r_iaccum'] = float(r_m['i_accum'])

    def _state_cb(self, msg: String):
        with self._lock:
            self.last_state_time = time.monotonic()
            self.telemetry['state'] = msg.data

    def _bat_cb(self, msg: Float32):
        with self._lock:
            self.telemetry['battery_v'] = round(msg.data, 2)

    def _obs_cb(self, msg: Bool):
        with self._lock:
            self.telemetry['obstacle'] = msg.data

    def _error_cb(self, msg: Vector3):
        with self._lock:
            self.last_line_time = time.monotonic()
            self.telemetry['line_error'] = round(msg.x, 3)
            self.telemetry['line_cy'] = round(msg.y, 1)
            self.telemetry['line_visible'] = (msg.z > 0.5)

    def _recompute_wheel_kinematics(self):
        """Calcula velocidades comandadas vs reais por roda (m/s e rad/s) e erros de rastreamento."""
        cmd_lin = float(self.telemetry['cmd_mux_lin'])
        cmd_ang = float(self.telemetry['cmd_mux_ang'])
        real_lin = float(self.telemetry['speed_lin'])
        real_ang = float(self.telemetry['speed_ang'])
        half_sep = self.WHEEL_SEPARATION * 0.5

        cmd_wl_ms = cmd_lin - (cmd_ang * half_sep)
        cmd_wr_ms = cmd_lin + (cmd_ang * half_sep)
        self.telemetry['cmd_wheel_left_m_s'] = round(cmd_wl_ms, 3)
        self.telemetry['cmd_wheel_right_m_s'] = round(cmd_wr_ms, 3)
        self.telemetry['cmd_wheel_left_rad_s'] = round(cmd_wl_ms / self.WHEEL_RADIUS, 3)
        self.telemetry['cmd_wheel_right_rad_s'] = round(cmd_wr_ms / self.WHEEL_RADIUS, 3)

        if (time.monotonic() - self.last_joint_time) > 0.5 or not self._has_joint_vel:
            real_wl_ms = real_lin - (real_ang * half_sep)
            real_wr_ms = real_lin + (real_ang * half_sep)
            self.telemetry['real_wheel_left_m_s'] = round(real_wl_ms, 3)
            self.telemetry['real_wheel_right_m_s'] = round(real_wr_ms, 3)
            self.telemetry['real_wheel_left_rad_s'] = round(real_wl_ms / self.WHEEL_RADIUS, 3)
            self.telemetry['real_wheel_right_rad_s'] = round(real_wr_ms / self.WHEEL_RADIUS, 3)

        self.telemetry['vel_error_lin'] = round(cmd_lin - real_lin, 3)
        self.telemetry['vel_error_ang'] = round(cmd_ang - real_ang, 3)

    def _odom_cb(self, msg: Odometry):
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))

        with self._lock:
            self.last_odom_time = time.monotonic()
            self.telemetry['odom_x'] = round(msg.pose.pose.position.x, 2)
            self.telemetry['odom_y'] = round(msg.pose.pose.position.y, 2)
            self.telemetry['odom_yaw_deg'] = round(yaw_deg, 1)
            self.telemetry['speed_lin'] = round(msg.twist.twist.linear.x, 3)
            self.telemetry['speed_ang'] = round(msg.twist.twist.angular.z, 3)
            self._recompute_wheel_kinematics()

    def _cmd_line_cb(self, msg: Twist):
        with self._lock:
            self.last_cmd_line_time = time.monotonic()
            self.telemetry['cmd_line_lin'] = round(msg.linear.x, 3)
            self.telemetry['cmd_line_ang'] = round(msg.angular.z, 3)

    def _cmd_joy_cb(self, msg: Twist):
        with self._lock:
            self.last_cmd_joy_time = time.monotonic()
            self.telemetry['cmd_joy_lin'] = round(msg.linear.x, 3)
            self.telemetry['cmd_joy_ang'] = round(msg.angular.z, 3)

    def _cmd_mux_cb(self, msg: Twist):
        with self._lock:
            self.last_cmd_mux_time = time.monotonic()
            self.telemetry['cmd_mux_lin'] = round(msg.linear.x, 3)
            self.telemetry['cmd_mux_ang'] = round(msg.angular.z, 3)
            self._recompute_wheel_kinematics()

    def _joint_states_cb(self, msg: JointState):
        now = time.monotonic()
        with self._lock:
            self.last_joint_time = now
            got_vel = False
            for idx, name in enumerate(msg.name):
                if idx < len(msg.velocity):
                    vel = float(msg.velocity[idx])
                    lname = name.lower()
                    if 'left' in lname:
                        self.telemetry['real_wheel_left_rad_s'] = round(vel, 3)
                        self.telemetry['real_wheel_left_m_s'] = round(vel * self.WHEEL_RADIUS, 3)
                        got_vel = True
                    elif 'right' in lname:
                        self.telemetry['real_wheel_right_rad_s'] = round(vel, 3)
                        self.telemetry['real_wheel_right_m_s'] = round(vel * self.WHEEL_RADIUS, 3)
                        got_vel = True
            if got_vel:
                self._has_joint_vel = True

    def _hw_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.last_hw_time = time.monotonic()
                if 'serial_connected' in data:
                    self.telemetry['serial_connected'] = bool(data['serial_connected'])
                elif 'esp32_connected' in data:
                    self.telemetry['serial_connected'] = bool(data['esp32_connected'])
                elif 'both_connected' in data and not self.telemetry['serial_connected']:
                    self.telemetry['serial_connected'] = bool(data['both_connected'])
                if 'odometry_valid' in data:
                    self.telemetry['odometry_valid'] = bool(data['odometry_valid'])
                if 'safety_state' in data:
                    self.telemetry['safety_state'] = str(data['safety_state'])
                if 'crc_errors' in data:
                    self.telemetry['crc_errors'] = int(data['crc_errors'])
        except Exception:
            pass

    def _esp32_safety_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.last_hw_time = time.monotonic()
                if 'serial_connected' in data:
                    self.telemetry['serial_connected'] = bool(data['serial_connected'])
                elif 'connected' in data:
                    self.telemetry['serial_connected'] = bool(data['connected'])
                if 'safety_state' in data:
                    self.telemetry['safety_state'] = str(data['safety_state'])
                if 'crc_errors' in data:
                    self.telemetry['crc_errors'] = int(data['crc_errors'])
        except Exception:
            pass

    def _motors_telemetry_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            now = time.monotonic()
            gear = float(data.get('gear_ratio', self.GEAR_RATIO) or self.GEAR_RATIO)
            wrad = float(data.get('wheel_radius_m', self.WHEEL_RADIUS) or self.WHEEL_RADIUS)
            left = self._normalize_motor_side(data.get('left'), 1, gear, wrad)
            right = self._normalize_motor_side(data.get('right'), 2, gear, wrad)

            tot_cur = float(data.get('total_current_a', left['current_a'] + right['current_a']))
            tot_pwr = float(data.get('total_power_w', left['power_w'] + right['power_w']))
            conn_buses = [
                m['bus_voltage_v'] for m in (left, right)
                if m['connected'] and m['bus_voltage_v'] > 0.5
            ]
            default_vbus = (sum(conn_buses) / len(conn_buses)) if conn_buses else 12.0
            avg_vbus = float(data.get('avg_bus_voltage_v', default_vbus))
            energy_wh = float(data.get('energy_wh', self.motors_state.get('energy_wh', 0.0)))

            with self._lock:
                self.last_motors_time = now
                self.motors_state = {
                    'driver_mode': str(data.get('driver_mode', 'sparkmax_usb') or 'sparkmax_usb'),
                    'firmware_target': str(data.get('firmware_target', '24.0.x') or '24.0.x'),
                    'both_connected': bool(
                        data.get('both_connected', left['connected'] and right['connected'])
                    ),
                    'estop_blocked': bool(data.get('estop_blocked', False)),
                    'gear_ratio': round(gear, 3),
                    'wheel_radius_m': round(wrad, 4),
                    'total_current_a': round(tot_cur, 2),
                    'total_power_w': round(tot_pwr, 2),
                    'avg_bus_voltage_v': round(avg_vbus, 2),
                    'energy_wh': round(energy_wh, 4),
                    'left': left,
                    'right': right,
                }
                self._sync_flat_motor_telemetry()
        except Exception:
            pass

    def _update_motors_fallback_or_timeout(self, now: float, dt: float):
        """Fallback físico inteligente para simulação Gazebo ou marcação de timeout USB."""
        if (now - self.last_motors_time) <= 2.0:
            return

        sim_active = ((now - self.last_odom_time) < 2.5) or ((now - self.last_joint_time) < 2.5)
        if not sim_active:
            if self.motors_state.get('both_connected') or (
                self.motors_state['left'].get('connected')
                or self.motors_state['right'].get('connected')
            ):
                self.motors_state['both_connected'] = False
                self.motors_state['left']['connected'] = False
                self.motors_state['right']['connected'] = False
                self._sync_flat_motor_telemetry()
            return

        gear = self.GEAR_RATIO
        wrad = self.WHEEL_RADIUS
        rpm_per_wheel_rads = (60.0 / (2.0 * math.pi)) * gear

        estop_blocked = (
            self.telemetry.get('state') == 'HARDWARE_ESTOP_ACTIVE'
            or self.telemetry.get('safety_state') == 'ESTOP'
        )

        t_wl_rads = 0.0 if estop_blocked else float(self.telemetry['cmd_wheel_left_rad_s'])
        t_wr_rads = 0.0 if estop_blocked else float(self.telemetry['cmd_wheel_right_rad_s'])
        a_wl_rads = float(self.telemetry['real_wheel_left_rad_s'])
        a_wr_rads = float(self.telemetry['real_wheel_right_rad_s'])

        t_rpm_l = t_wl_rads * rpm_per_wheel_rads
        t_rpm_r = t_wr_rads * rpm_per_wheel_rads
        a_rpm_l = a_wl_rads * rpm_per_wheel_rads
        a_rpm_r = a_wr_rads * rpm_per_wheel_rads

        err_rpm_l = t_rpm_l - a_rpm_l
        err_rpm_r = t_rpm_r - a_rpm_r

        alpha_wl = (a_wl_rads - self._sim_prev_wl_rads) / max(0.02, dt)
        alpha_wr = (a_wr_rads - self._sim_prev_wr_rads) / max(0.02, dt)
        self._sim_prev_wl_rads = a_wl_rads
        self._sim_prev_wr_rads = a_wr_rads

        def calc_phase_current(t_rpm: float, a_rpm: float, alpha_w: float) -> float:
            if estop_blocked:
                return 0.0
            if abs(a_rpm) > 3.0 or abs(t_rpm) > 3.0:
                cur = (
                    0.80
                    + 0.0016 * abs(a_rpm)
                    + 0.42 * abs(alpha_w)
                    + 0.0022 * abs(t_rpm - a_rpm)
                )
                return min(40.0, max(0.0, cur))
            return 0.12

        cur_l = calc_phase_current(t_rpm_l, a_rpm_l, alpha_wl)
        cur_r = calc_phase_current(t_rpm_r, a_rpm_r, alpha_wr)
        tot_cur = cur_l + cur_r

        vbus = max(9.5, 12.4 - 0.035 * tot_cur)
        duty_l = 0.0 if estop_blocked else max(-1.0, min(1.0, a_rpm_l / self.NEO_FREE_SPEED_RPM))
        duty_r = 0.0 if estop_blocked else max(-1.0, min(1.0, a_rpm_r / self.NEO_FREE_SPEED_RPM))
        vapp_l = duty_l * vbus
        vapp_r = duty_r * vbus

        pwr_l = max(abs(vapp_l) * cur_l, 0.06 * cur_l * cur_l) if not estop_blocked else 0.0
        pwr_r = max(abs(vapp_r) * cur_r, 0.06 * cur_r * cur_r) if not estop_blocked else 0.0
        tot_pwr = pwr_l + pwr_r
        self._sim_energy_wh += tot_pwr * (dt / 3600.0)

        self._sim_pos_rot_l += (a_rpm_l / 60.0) * dt
        self._sim_pos_rot_r += (a_rpm_r / 60.0) * dt
        dist_l = (self._sim_pos_rot_l / gear) * (2.0 * math.pi * wrad)
        dist_r = (self._sim_pos_rot_r / gear) * (2.0 * math.pi * wrad)

        if estop_blocked or (abs(t_rpm_l) < 1.0 and abs(a_rpm_l) < 1.0):
            self._sim_iaccum_l *= 0.80
        else:
            self._sim_iaccum_l = max(-5.0, min(5.0, 0.92 * self._sim_iaccum_l + 0.0018 * err_rpm_l))

        if estop_blocked or (abs(t_rpm_r) < 1.0 and abs(a_rpm_r) < 1.0):
            self._sim_iaccum_r *= 0.80
        else:
            self._sim_iaccum_r = max(-5.0, min(5.0, 0.92 * self._sim_iaccum_r + 0.0018 * err_rpm_r))

        # Modelo térmico de 1ª ordem (28°C ambiente aquecendo suavemente com I²)
        t_amb = 28.0
        tau_s = 32.0
        self._sim_temp_l += (((t_amb + 0.085 * (cur_l ** 2)) - self._sim_temp_l) / tau_s) * dt
        self._sim_temp_r += (((t_amb + 0.085 * (cur_r ** 2)) - self._sim_temp_r) / tau_s) * dt

        prev_l = self.motors_state.get('left', {})
        prev_r = self.motors_state.get('right', {})

        left_sim = {
            'can_id': 1,
            'port': 'SIM_GAZEBO',
            'connected': True,
            'firmware': '24.0.x',
            'target_rpm': round(t_rpm_l, 1),
            'actual_rpm': round(a_rpm_l, 1),
            'rpm_error': round(err_rpm_l, 1),
            'target_wheel_rad_s': round(t_wl_rads, 3),
            'actual_wheel_rad_s': round(a_wl_rads, 3),
            'wheel_speed_m_s': round(a_wl_rads * wrad, 3),
            'position_rot': round(self._sim_pos_rot_l, 2),
            'wheel_distance_m': round(dist_l, 3),
            'duty_cycle': round(duty_l, 4),
            'bus_voltage_v': round(vbus, 2),
            'applied_voltage_v': round(vapp_l, 2),
            'current_a': round(cur_l, 2),
            'power_w': round(pwr_l, 2),
            'temperature_c': round(self._sim_temp_l, 1),
            'torque_nm': round(self.NEO_KT_NM_PER_A * cur_l * gear, 3),
            'i_accum': round(self._sim_iaccum_l, 4),
            'inverted': False,
            'idle_mode': 'BRAKE',
            'faults_mask': int(prev_l.get('faults_mask', 0)),
            'sticky_faults_mask': int(prev_l.get('sticky_faults_mask', 0)),
            'active_faults': list(prev_l.get('active_faults', [])),
            'sticky_faults': list(prev_l.get('sticky_faults', [])),
        }
        right_sim = {
            'can_id': 2,
            'port': 'SIM_GAZEBO',
            'connected': True,
            'firmware': '24.0.x',
            'target_rpm': round(t_rpm_r, 1),
            'actual_rpm': round(a_rpm_r, 1),
            'rpm_error': round(err_rpm_r, 1),
            'target_wheel_rad_s': round(t_wr_rads, 3),
            'actual_wheel_rad_s': round(a_wr_rads, 3),
            'wheel_speed_m_s': round(a_wr_rads * wrad, 3),
            'position_rot': round(self._sim_pos_rot_r, 2),
            'wheel_distance_m': round(dist_r, 3),
            'duty_cycle': round(duty_r, 4),
            'bus_voltage_v': round(vbus, 2),
            'applied_voltage_v': round(vapp_r, 2),
            'current_a': round(cur_r, 2),
            'power_w': round(pwr_r, 2),
            'temperature_c': round(self._sim_temp_r, 1),
            'torque_nm': round(self.NEO_KT_NM_PER_A * cur_r * gear, 3),
            'i_accum': round(self._sim_iaccum_r, 4),
            'inverted': True,
            'idle_mode': 'BRAKE',
            'faults_mask': int(prev_r.get('faults_mask', 0)),
            'sticky_faults_mask': int(prev_r.get('sticky_faults_mask', 0)),
            'active_faults': list(prev_r.get('active_faults', [])),
            'sticky_faults': list(prev_r.get('sticky_faults', [])),
        }

        self.motors_state = {
            'driver_mode': 'gazebo_sim_emulated',
            'firmware_target': '24.0.x',
            'both_connected': True,
            'estop_blocked': bool(estop_blocked),
            'gear_ratio': gear,
            'wheel_radius_m': wrad,
            'total_current_a': round(tot_cur, 2),
            'total_power_w': round(tot_pwr, 2),
            'avg_bus_voltage_v': round(vbus, 2),
            'energy_wh': round(self._sim_energy_wh, 4),
            'left': left_sim,
            'right': right_sim,
        }
        self._sync_flat_motor_telemetry()

    def _relay_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                self.last_relay_status_time = time.monotonic()
                if 'fan_on' in data:
                    self.telemetry['fan_on'] = bool(data['fan_on'])
                if 'led_on' in data:
                    self.telemetry['led_on'] = bool(data['led_on'])
        except Exception:
            pass

    def _motion_profile_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self._lock:
                if 'profile' in data:
                    self.telemetry['motion_profile'] = str(data['profile'])
                if 'curve_type' in data:
                    self.telemetry['motion_curve_type'] = str(data['curve_type'])
                if 'base_speed' in data:
                    self.telemetry['motion_base_speed'] = round(float(data['base_speed']), 3)
                if 'max_accel' in data:
                    self.telemetry['motion_max_accel'] = round(float(data['max_accel']), 3)
                if 'max_decel' in data:
                    self.telemetry['motion_max_decel'] = round(float(data['max_decel']), 3)
                if 'max_jerk' in data:
                    self.telemetry['motion_max_jerk'] = round(float(data['max_jerk']), 3)
                if 'target_v' in data:
                    self.telemetry['target_lin_raw'] = round(float(data['target_v']), 3)
                if 'current_accel' in data:
                    self.telemetry['motion_accel'] = round(float(data['current_accel']), 3)
                if 'current_jerk' in data:
                    self.telemetry['motion_jerk'] = round(float(data['current_jerk']), 3)
        except Exception:
            pass

    def _line_mode_status_cb(self, msg: String):
        try:
            raw = str(msg.data or '').strip()
            if not raw:
                return
            mode = raw
            if raw.startswith('{'):
                data = json.loads(raw)
                if isinstance(data, dict):
                    mode = data.get('mode', '')
            mode = str(mode).strip().lower()
            if mode in ('white_line', 'dark_line', 'hsv'):
                with self._lock:
                    self.telemetry['line_mode'] = mode
        except Exception:
            pass

    def _obstacle_config_status_cb(self, msg: String):
        try:
            raw = str(msg.data or '').strip()
            if not raw:
                return
            data = json.loads(raw)
            if not isinstance(data, dict):
                return
            with self._lock:
                if 'stop_distance_m' in data and data['stop_distance_m'] is not None:
                    dist = max(0.05, min(2.50, round(float(data['stop_distance_m']), 2)))
                    self.telemetry['obstacle_stop_distance_m'] = dist
                if 'stop_on_obstacle' in data and data['stop_on_obstacle'] is not None:
                    self.telemetry['stop_on_obstacle'] = bool(data['stop_on_obstacle'])
                self._refresh_us_obstacle()
        except Exception:
            pass

    @staticmethod
    def _find_maps_dir() -> Optional[str]:
        here = os.path.abspath(__file__)
        src_root = os.path.dirname(os.path.dirname(os.path.dirname(here)))
        candidates = [
            os.path.join(src_root, 'agv_brain', 'config', 'maps'),
            '/workspace/src/agv_brain/config/maps',
            os.path.join(os.getcwd(), 'src', 'agv_brain', 'config', 'maps'),
        ]
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(os.path.join(get_package_share_directory('agv_brain'), 'config', 'maps'))
        except Exception:
            pass
        for path in candidates:
            if path and os.path.isdir(path):
                return path
        return None

    @staticmethod
    def _normalize_map_dict(raw: Any, fallback_name: str = 'armazem_logistico') -> Dict[str, Any]:
        data = raw if isinstance(raw, dict) else {}
        name = str(data.get('name') or fallback_name).strip() or fallback_name
        nodes = []
        for n in (data.get('nodes') or []):
            if not isinstance(n, dict) or not n.get('id'):
                continue
            raw_aruco = n.get('aruco_id')
            aruco_val = None
            if raw_aruco is not None and str(raw_aruco).strip() != '':
                try:
                    aruco_val = int(raw_aruco)
                except (TypeError, ValueError):
                    aruco_val = None
            node_obj: Dict[str, Any] = {
                'id': str(n['id']).strip(),
                'name': str(n.get('name') or n['id']).strip(),
                'role': str(n.get('role') or 'pickup').strip().lower(),
                'aruco_id': aruco_val,
                'x': round(float(n.get('x', 0.0) or 0.0), 3),
                'y': round(float(n.get('y', 0.0) or 0.0), 3),
                'dwell_time_sec': round(float(n.get('dwell_time_sec', 5.0) or 0.0), 2),
            }
            if 'yaw' in n and n['yaw'] is not None:
                try:
                    node_obj['yaw'] = float(n['yaw'])
                except (TypeError, ValueError):
                    pass
            if 'tag_yaw_ref' in n and n['tag_yaw_ref'] is not None:
                try:
                    node_obj['tag_yaw_ref'] = float(n['tag_yaw_ref'])
                except (TypeError, ValueError):
                    pass
            nodes.append(node_obj)
        edges = []
        for e in (data.get('edges') or []):
            if not isinstance(e, dict) or not e.get('from') or not e.get('to'):
                continue
            hint = str(e.get('branch_hint') or 'CENTER').strip().upper()
            if hint not in ('CENTER', 'LEFT', 'RIGHT'):
                hint = 'CENTER'
            waypoints = []
            raw_wps = e.get('waypoints')
            if isinstance(raw_wps, list):
                for pt in raw_wps:
                    if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                        try:
                            waypoints.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
                        except (TypeError, ValueError):
                            pass
                    elif isinstance(pt, dict) and 'x' in pt and 'y' in pt:
                        try:
                            waypoints.append([round(float(pt['x']), 3), round(float(pt['y']), 3)])
                        except (TypeError, ValueError):
                            pass
            edges.append({
                'from': str(e['from']).strip(),
                'to': str(e['to']).strip(),
                'distance_m': round(float(e.get('distance_m', 1.0) or 0.0), 3),
                'branch_hint': hint,
                'branch_window_m': round(float(e.get('branch_window_m', 0.0) or 0.0), 3),
                'waypoints': waypoints,
            })

        floorplan = None
        raw_fp = data.get('floorplan')
        if isinstance(raw_fp, dict):
            floorplan = {}
            raw_bounds = raw_fp.get('bounds')
            if isinstance(raw_bounds, (list, tuple)) and len(raw_bounds) >= 4:
                try:
                    floorplan['bounds'] = [round(float(raw_bounds[i]), 3) for i in range(4)]
                except (TypeError, ValueError):
                    pass
            fp_blocks = []
            for blk in (raw_fp.get('blocks') or []):
                if not isinstance(blk, dict):
                    continue
                try:
                    fp_blocks.append({
                        'label': str(blk.get('label') or '').strip(),
                        'x': round(float(blk.get('x', 0.0) or 0.0), 3),
                        'y': round(float(blk.get('y', 0.0) or 0.0), 3),
                        'w': round(float(blk.get('w', 0.0) or 0.0), 3),
                        'h': round(float(blk.get('h', 0.0) or 0.0), 3),
                    })
                except (TypeError, ValueError):
                    pass
            if fp_blocks:
                floorplan['blocks'] = fp_blocks
            if isinstance(raw_fp.get('walls'), list):
                floorplan['walls'] = raw_fp['walls']

        out = {
            'name': name,
            'description': str(data.get('description') or ''),
            'aruco_dict': str(data.get('aruco_dict') or 'DICT_4X4_50'),
            'approach_slowdown_m': round(float(data.get('approach_slowdown_m', 0.55) or 0.55), 3),
            'approach_speed_scale': round(float(data.get('approach_speed_scale', 0.45) or 0.45), 3),
            'nodes': nodes,
            'edges': edges,
        }
        if floorplan:
            out['floorplan'] = floorplan
        raw_track = data.get('live_track')
        if isinstance(raw_track, list):
            live_track = []
            for pt in raw_track:
                if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                    try:
                        live_track.append([float(pt[0]), float(pt[1])])
                    except (TypeError, ValueError):
                        pass
                elif isinstance(pt, dict) and 'x' in pt and 'y' in pt:
                    try:
                        live_track.append([float(pt['x']), float(pt['y'])])
                    except (TypeError, ValueError):
                        pass
            out['live_track'] = live_track
        return out

    def _load_default_maps_fallback(self) -> Dict[str, Any]:
        """Carrega mapas YAML de src/agv_brain/config/maps como fallback offline."""
        cache: Dict[str, Dict[str, Any]] = {}
        if HAS_YAML and self._maps_dir and os.path.isdir(self._maps_dir):
            try:
                for fname in sorted(os.listdir(self._maps_dir)):
                    if not fname.endswith(('.yaml', '.yml')):
                        continue
                    fpath = os.path.join(self._maps_dir, fname)
                    if not os.path.isfile(fpath):
                        continue
                    try:
                        with open(fpath, 'r', encoding='utf-8-sig') as f:
                            raw = yaml.safe_load(f)
                        stem = os.path.splitext(fname)[0]
                        norm = self._normalize_map_dict(raw, fallback_name=stem)
                        cache[norm['name']] = norm
                    except Exception:
                        pass
            except Exception:
                pass

        if not cache:
            cache['armazem_logistico'] = self._normalize_map_dict({
                'name': 'armazem_logistico',
                'description': 'Armazém Logístico (Fallback padrão)',
                'nodes': [
                    {'id': 'S1', 'name': 'Doca de Entrada (Base)', 'role': 'base', 'aruco_id': 1, 'x': -2.4, 'y': 3.0},
                    {'id': 'S2', 'name': 'Estoque A (Picking)', 'role': 'pickup', 'aruco_id': 2, 'x': 4.2, 'y': 1.2},
                    {'id': 'S3', 'name': 'Estacao Central', 'role': 'pickup', 'aruco_id': 3, 'x': 0.0, 'y': 0.0},
                    {'id': 'S5', 'name': 'Doca de Expedicao (Entrega)', 'role': 'dropoff', 'aruco_id': 5, 'x': -4.2, 'y': -0.6},
                ],
                'edges': [
                    {'from': 'S1', 'to': 'S2', 'distance_m': 8.4, 'branch_hint': 'CENTER'},
                    {'from': 'S2', 'to': 'S3', 'distance_m': 5.4, 'branch_hint': 'RIGHT'},
                    {'from': 'S3', 'to': 'S5', 'distance_m': 4.3, 'branch_hint': 'CENTER'},
                    {'from': 'S5', 'to': 'S1', 'distance_m': 5.4, 'branch_hint': 'CENTER'},
                ],
            })

        self._maps_fallback_cache = cache
        available = sorted(cache.keys())
        default_name = 'armazem_logistico' if 'armazem_logistico' in cache else available[0]
        selected = copy.deepcopy(cache[default_name])
        selected['available_maps'] = available
        selected['source'] = 'fallback'
        selected['live'] = False
        return selected

    def _publish_json_cmd(self, pub, payload: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(payload)
        pub.publish(msg)

    def _localization_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self._lock:
                self.last_loc_time = time.monotonic()
                loc = self.telemetry['localization']
                for key in ('map_name', 'current_node', 'next_node', 'last_marker_id'):
                    if key in data:
                        loc[key] = data[key]
                for key in ('localized', 'learning_active'):
                    if key in data and data[key] is not None:
                        loc[key] = bool(data[key])
                for key in ('edge_progress', 'remaining_m', 'off_track_m', 'x', 'y', 'yaw', 'confidence', 'learned_distance_m'):
                    if key in data and data[key] is not None:
                        loc[key] = round(float(data[key]), 3)
                if 'learned_nodes_count' in data and data['learned_nodes_count'] is not None:
                    loc['learned_nodes_count'] = int(data['learned_nodes_count'])
                if 'live_track' in data and isinstance(data['live_track'], list):
                    track_pts = []
                    for pt in data['live_track']:
                        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
                            try:
                                track_pts.append([round(float(pt[0]), 3), round(float(pt[1]), 3)])
                            except (TypeError, ValueError):
                                pass
                        elif isinstance(pt, dict) and 'x' in pt and 'y' in pt:
                            try:
                                track_pts.append([round(float(pt['x']), 3), round(float(pt['y']), 3)])
                            except (TypeError, ValueError):
                                pass
                    loc['live_track'] = track_pts
        except Exception:
            pass

    def _mission_status_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self._lock:
                self.last_mission_time = time.monotonic()
                msn = self.telemetry['mission']
                if 'state' in data and data['state'] is not None:
                    msn['state'] = str(data['state'])
                if 'paused' in data and data['paused'] is not None:
                    msn['paused'] = bool(data['paused'])
                    msn['manual_paused'] = bool(data['paused'])
                if 'manual_paused' in data and data['manual_paused'] is not None:
                    msn['manual_paused'] = bool(data['manual_paused'])
                    msn['paused'] = bool(data['manual_paused'])
                if 'active_mission' in data:
                    msn['active_mission'] = data['active_mission']
                if 'queue' in data and isinstance(data['queue'], list):
                    msn['queue'] = data['queue']
                if 'planned_path' in data and isinstance(data['planned_path'], list):
                    msn['planned_path'] = data['planned_path']
                if 'current_target' in data:
                    msn['current_target'] = data['current_target']
                if 'wait_mode' in data and data['wait_mode'] is not None:
                    msn['wait_mode'] = str(data['wait_mode'])
                if 'wait_remaining_s' in data and data['wait_remaining_s'] is not None:
                    msn['wait_remaining_s'] = round(float(data['wait_remaining_s']), 1)
                if 'branch_hint' in data and data['branch_hint'] is not None:
                    msn['branch_hint'] = str(data['branch_hint'])
                if 'last_error' in data:
                    msn['last_error'] = '' if data['last_error'] is None else str(data['last_error'])
        except Exception:
            pass

    def _map_data_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            norm = self._normalize_map_dict(data, fallback_name=str(data.get('name') or 'armazem_logistico'))
            avail_raw = data.get('available_maps')
            with self._lock:
                self.last_map_time = time.monotonic()
                self._maps_fallback_cache[norm['name']] = copy.deepcopy(norm)
                if isinstance(avail_raw, list) and len(avail_raw) > 0:
                    available = [str(m) for m in avail_raw if m]
                else:
                    available = sorted(self._maps_fallback_cache.keys())
                norm['available_maps'] = available
                norm['source'] = 'live'
                norm['live'] = True
                self.telemetry['map_data'] = norm
                if not self.telemetry['localization'].get('map_name'):
                    self.telemetry['localization']['map_name'] = norm['name']
        except Exception:
            pass

    def _marker_detected_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self._lock:
                self.last_marker_time = time.monotonic()
                marker = dict(data)
                marker['received_at_s'] = round(self.last_marker_time - self.start_time, 2)
                self.telemetry['last_marker'] = marker
                if 'id' in marker and marker['id'] is not None:
                    self.telemetry['localization']['last_marker_id'] = marker['id']
        except Exception:
            pass

    def _encode_image_to_jpeg(self, msg: Image) -> Optional[bytes]:
        if not HAS_CV2 or msg.height == 0 or msg.width == 0:
            return None
        try:
            enc = msg.encoding.lower()
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ('bgr8', 'rgb8'):
                img = arr.reshape((msg.height, msg.step))[:, :msg.width * 3].reshape((msg.height, msg.width, 3))
                if enc == 'rgb8':
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif enc == 'mono8':
                gray = arr.reshape((msg.height, msg.step))[:, :msg.width]
                img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            else:
                return None

            ok, jpg = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
            if ok:
                return jpg.tobytes()
        except Exception:
            pass
        return None

    def _cam_raw_cb(self, msg: Image):
        jpg = self._encode_image_to_jpeg(msg)
        if jpg is not None:
            with self._lock:
                self.latest_raw_jpeg = jpg
                self.last_cam_time = time.monotonic()

    def _cam_dbg_cb(self, msg: Image):
        jpg = self._encode_image_to_jpeg(msg)
        if jpg is not None:
            with self._lock:
                self.latest_debug_jpeg = jpg
                self.last_debug_cam_time = time.monotonic()

    def _imu_cb(self, msg: Imu):
        now = time.monotonic()
        with self._lock:
            self.last_imu_time = now
            self.telemetry['imu_ax'] = round(msg.linear_acceleration.x, 2)
            self.telemetry['imu_ay'] = round(msg.linear_acceleration.y, 2)
            self.telemetry['imu_az'] = round(msg.linear_acceleration.z, 2)
            self.telemetry['imu_gx'] = round(msg.angular_velocity.x, 3)
            self.telemetry['imu_gy'] = round(msg.angular_velocity.y, 3)
            self.telemetry['imu_gz'] = round(msg.angular_velocity.z, 3)
            self.telemetry['imu_yaw_rate_deg'] = round(math.degrees(msg.angular_velocity.z), 1)

    def _parse_range_m(self, raw_msg) -> Optional[float]:
        try:
            if isinstance(raw_msg, (bytes, bytearray, memoryview)):
                if len(raw_msg) < 16:
                    return None
                _, min_r, max_r, r = struct.unpack('<4f', bytes(raw_msg[-16:]))
            else:
                r = float(raw_msg.range)
                min_r = float(raw_msg.min_range)
                max_r = float(raw_msg.max_range)
            if math.isnan(r) or math.isinf(r) or r < min_r or r > max_r:
                return None
            return round(r, 2)
        except Exception:
            return None

    def _us_left_cb(self, msg: Range):
        val = self._parse_range_m(msg)
        with self._lock:
            self.last_us_left_time = time.monotonic()
            self.telemetry['us_left_m'] = val
            self._refresh_us_obstacle()

    def _us_right_cb(self, msg: Range):
        val = self._parse_range_m(msg)
        with self._lock:
            self.last_us_right_time = time.monotonic()
            self.telemetry['us_right_m'] = val
            self._refresh_us_obstacle()

    def _refresh_us_obstacle(self):
        l_val = self.telemetry['us_left_m']
        r_val = self.telemetry['us_right_m']
        dist = float(self.telemetry.get('obstacle_stop_distance_m', 0.25))
        l_blk = (l_val is not None and l_val < dist)
        r_blk = (r_val is not None and r_val < dist)
        self.telemetry['obstacle'] = bool(l_blk or r_blk)

    def _record_history_tick(self):
        now = time.monotonic()
        with self._lock:
            dt = max(0.01, min(0.5, now - self._last_history_tick_time))
            self._last_history_tick_time = now

            if (now - self.last_cmd_mux_time) > 0.8 and (
                self.telemetry['cmd_mux_lin'] != 0.0 or self.telemetry['cmd_mux_ang'] != 0.0
            ):
                self.telemetry['cmd_mux_lin'] = 0.0
                self.telemetry['cmd_mux_ang'] = 0.0
                self._recompute_wheel_kinematics()
            if (now - self.last_cmd_line_time) > 0.8:
                self.telemetry['cmd_line_lin'] = 0.0
                self.telemetry['cmd_line_ang'] = 0.0
            if (now - self.last_cmd_joy_time) > 0.8:
                self.telemetry['cmd_joy_lin'] = 0.0
                self.telemetry['cmd_joy_ang'] = 0.0

            self._update_motors_fallback_or_timeout(now, dt)

            t_rel = round(now - self.start_time, 3)
            self.telemetry['server_time_s'] = t_rel
            t = self.telemetry
            self.history.append({
                't': t_rel,
                'cmd_mux_lin': t['cmd_mux_lin'],
                'cmd_mux_ang': t['cmd_mux_ang'],
                'speed_lin': t['speed_lin'],
                'speed_ang': t['speed_ang'],
                'vel_error_lin': t['vel_error_lin'],
                'vel_error_ang': t['vel_error_ang'],
                'cmd_wheel_left_rad_s': t['cmd_wheel_left_rad_s'],
                'cmd_wheel_right_rad_s': t['cmd_wheel_right_rad_s'],
                'real_wheel_left_rad_s': t['real_wheel_left_rad_s'],
                'real_wheel_right_rad_s': t['real_wheel_right_rad_s'],
                'cmd_wheel_left_m_s': t['cmd_wheel_left_m_s'],
                'cmd_wheel_right_m_s': t['cmd_wheel_right_m_s'],
                'real_wheel_left_m_s': t['real_wheel_left_m_s'],
                'real_wheel_right_m_s': t['real_wheel_right_m_s'],
                'cmd_line_lin': t['cmd_line_lin'],
                'cmd_line_ang': t['cmd_line_ang'],
                'cmd_joy_lin': t['cmd_joy_lin'],
                'cmd_joy_ang': t['cmd_joy_ang'],
                'line_error': t['line_error'],
                'line_cy': t['line_cy'],
                'line_visible': 1 if t['line_visible'] else 0,
                'odom_x': t['odom_x'],
                'odom_y': t['odom_y'],
                'odom_yaw_deg': t['odom_yaw_deg'],
                'battery_v': t['battery_v'],
                'crc_errors': t['crc_errors'],
                'obstacle': 1 if t['obstacle'] else 0,
                'us_left_m': t['us_left_m'],
                'us_right_m': t['us_right_m'],
                'imu_ax': t['imu_ax'],
                'imu_ay': t['imu_ay'],
                'imu_az': t['imu_az'],
                'imu_gx': t['imu_gx'],
                'imu_gy': t['imu_gy'],
                'imu_gz': t['imu_gz'],
                'imu_yaw_rate_deg': t['imu_yaw_rate_deg'],
                'fan_on': 1 if t['fan_on'] else 0,
                'led_on': 1 if t['led_on'] else 0,
                'target_lin_raw': t['target_lin_raw'],
                'motion_accel': t['motion_accel'],
                'motion_jerk': t['motion_jerk'],
                'm_l_target_rpm': t['m_l_target_rpm'],
                'm_l_actual_rpm': t['m_l_actual_rpm'],
                'm_l_current_a': t['m_l_current_a'],
                'm_l_voltage_v': t['m_l_voltage_v'],
                'm_l_temp_c': t['m_l_temp_c'],
                'm_l_duty_pct': t['m_l_duty_pct'],
                'm_l_power_w': t['m_l_power_w'],
                'm_l_torque_nm': t['m_l_torque_nm'],
                'm_l_iaccum': t['m_l_iaccum'],
                'm_r_target_rpm': t['m_r_target_rpm'],
                'm_r_actual_rpm': t['m_r_actual_rpm'],
                'm_r_current_a': t['m_r_current_a'],
                'm_r_voltage_v': t['m_r_voltage_v'],
                'm_r_temp_c': t['m_r_temp_c'],
                'm_r_duty_pct': t['m_r_duty_pct'],
                'm_r_power_w': t['m_r_power_w'],
                'm_r_torque_nm': t['m_r_torque_nm'],
                'm_r_iaccum': t['m_r_iaccum'],
            })

    def get_history_snapshot(self, limit: int = 0) -> Dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            items = list(self.history)
            if limit > 0:
                items = items[-limit:]
            return {
                'server_time_s': round(now - self.start_time, 3),
                'samples': items,
            }

    @staticmethod
    def _load_deploy_info() -> Dict[str, Any]:
        candidates = (
            os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static', 'deploy_info.json'),
            '/workspace/src/agv_dashboard/agv_dashboard/static/deploy_info.json',
            '/workspace/deploy_info.json',
        )
        for path in candidates:
            try:
                if os.path.isfile(path):
                    with open(path, 'r', encoding='utf-8-sig') as f:
                        data = json.load(f)
                        if isinstance(data, dict):
                            return data
            except Exception:
                pass
        return {}

    def _rosout_cb(self, msg: RosoutLog):
        lvl_map = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
        lvl = lvl_map.get(int(msg.level), 'INFO')
        t_rel = round(time.monotonic() - self.start_time, 2)
        node_name = str(msg.name or 'ros2')
        text = str(msg.msg or '').strip()
        if not text:
            return
        with self._lock:
            self._log_seq += 1
            self.rosout_logs.append({
                'id': self._log_seq,
                't': t_rel,
                'level': lvl,
                'level_num': int(msg.level),
                'node': node_name,
                'msg': text,
            })

    def get_logs_snapshot(self, since: int = 0, limit: int = 200) -> Dict[str, Any]:
        with self._lock:
            if since > 0:
                entries = [e for e in self.rosout_logs if e['id'] > since]
            else:
                entries = list(self.rosout_logs)
            if limit > 0 and len(entries) > limit:
                entries = entries[-limit:]
            return {
                'latest_id': self._log_seq,
                'hostname': self.robot_hostname,
                'entries': entries,
            }

    def get_status_snapshot(self) -> Dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            snap = dict(self.telemetry)
            snap['motors'] = copy.deepcopy(self.motors_state)
            snap['localization'] = copy.deepcopy(self.telemetry['localization'])
            snap['mission'] = copy.deepcopy(self.telemetry['mission'])
            snap['map_data'] = copy.deepcopy(self.telemetry['map_data'])
            snap['last_marker'] = copy.deepcopy(self.telemetry['last_marker'])
            snap['server_time_s'] = round(now - self.start_time, 3)
            snap['uptime_s'] = round(now - self.start_time, 1)
            snap['robot_hostname'] = self.robot_hostname
            snap['deploy_info'] = self.deploy_info
            snap['log_latest_id'] = self._log_seq
            snap['camera_active'] = (now - self.last_cam_time) < 2.5
            snap['debug_cam_active'] = (now - self.last_debug_cam_time) < 2.5
            snap['imu_active'] = (now - self.last_imu_time) < 2.5
            snap['us_active'] = (
                (now - self.last_us_left_time) < 2.5
                or (now - self.last_us_right_time) < 2.5
            )
            snap['joy_override_active'] = (
                (now - self.last_cmd_joy_time) < 0.6
                or (now - self.last_web_teleop_time) < 0.6
            )
            motors_live = (
                (now - self.last_motors_time) < 2.5
                or (
                    self.motors_state.get('driver_mode') == 'gazebo_sim_emulated'
                    and bool(self.motors_state.get('both_connected'))
                )
            )
            snap['nodes_active'] = {
                'line_detector': (now - self.last_line_time) < 2.5,
                'line_follower': (now - self.last_cmd_line_time) < 2.5 or (now - self.last_state_time) < 2.5,
                'twist_mux': (now - self.last_cmd_mux_time) < 2.5,
                'sparkmax_driver': motors_live,
                'odom': (now - self.last_odom_time) < 2.5,
                'joint_states': (now - self.last_joint_time) < 2.5,
                'serial_bridge': bool(self.telemetry['serial_connected']) or (now - self.last_hw_time) < 2.5,
                'rpi_sensors': (now - self.last_imu_time) < 2.5 or (now - self.last_relay_status_time) < 2.5,
                'ultrasonics': snap['us_active'],
                'camera': snap['camera_active'] or snap['debug_cam_active'],
                'agv_localizer': (now - self.last_loc_time) < 2.5 or (now - self.last_map_time) < 5.0,
                'mission_manager': (now - self.last_mission_time) < 2.5,
            }
            return snap

    def get_camera_jpeg(self, prefer_raw: bool = False) -> Optional[bytes]:
        now = time.monotonic()
        with self._lock:
            if prefer_raw:
                return self.latest_raw_jpeg
            if self.latest_debug_jpeg is not None and (now - self.last_debug_cam_time) < 3.0:
                return self.latest_debug_jpeg
            return self.latest_raw_jpeg

    def handle_user_command(self, action: str, params: dict) -> dict:
        action = action.lower()
        if action == 'start':
            msg = String()
            msg.data = 'START'
            self.pub_cmd.publish(msg)
            with self._lock:
                msn = self.telemetry.get('mission') or {}
                m_state = str(msn.get('state') or '').upper()
                is_manual_paused = (
                    m_state == 'PAUSED_MANUAL'
                    or bool(msn.get('manual_paused'))
                    or bool(msn.get('paused'))
                )
            if is_manual_paused:
                self._publish_json_cmd(self.pub_mission_cmd, {'action': 'resume'})
            return {'status': 'ok', 'message': 'START publicado'}

        elif action == 'stop':
            msg = String()
            msg.data = 'STOP'
            self.pub_cmd.publish(msg)
            with self._lock:
                msn = self.telemetry.get('mission') or {}
                m_state = str(msn.get('state') or 'IDLE').upper()
                has_active = bool(msn.get('active_mission')) or (
                    m_state not in ('IDLE', 'COMPLETED', 'ABORTED_ESTOP', '')
                )
            if has_active:
                self._publish_json_cmd(self.pub_mission_cmd, {'action': 'pause'})
            return {'status': 'ok', 'message': 'STOP publicado'}

        elif action in ('emergency', 'estop'):
            t = Twist()
            self.pub_emergency.publish(t)
            s = String()
            s.data = 'STOP'
            self.pub_cmd.publish(s)
            self._publish_json_cmd(self.pub_mission_cmd, {'action': 'cancel'})
            return {'status': 'ok', 'message': 'EMERGÊNCIA 255 acionada'}

        elif action == 'reset':
            if self.cli_reset.wait_for_service(timeout_sec=0.4):
                req = Trigger.Request()
                self.cli_reset.call_async(req)
                return {'status': 'ok', 'message': 'Solicitação de rearme transmitida ao ESP32'}
            # Fallback para simulação (sem serial_bridge): envia RESET via /agv/command
            s = String()
            s.data = 'RESET'
            self.pub_cmd.publish(s)
            return {'status': 'ok', 'message': 'Rearme enviado ao supervisor (modo simulação)'}

        elif action == 'teleop':
            v = float(params.get('linear', 0.0))
            w = float(params.get('angular', 0.0))
            force_zero = bool(params.get('force_zero', False))
            is_moving = (abs(v) > 1e-4) or (abs(w) > 1e-4)

            if is_moving:
                t = Twist()
                t.linear.x = v
                t.angular.z = w
                self.pub_teleop.publish(t)
                with self._lock:
                    self._teleop_was_active = True
                    self.last_web_teleop_time = time.monotonic()
                return {'status': 'ok', 'active': True, 'message': 'Comando teleop publicado'}

            # Analógico/botão solto (v == 0 e w == 0):
            # Nunca publicar zero continuamente em /cmd_vel_joy, para não manter
            # a prioridade 100 travada no twist_mux bloqueando o autônomo (prio 30).
            with self._lock:
                was_active = self._teleop_was_active
                self._teleop_was_active = False
                is_auto_running = (self.telemetry.get('state') == 'EM_MOVIMENTO')

            if force_zero or (was_active and not is_auto_running):
                t = Twist()
                self.pub_teleop.publish(t)
                return {
                    'status': 'ok',
                    'active': False,
                    'message': 'Parada única publicada; canal /cmd_vel_joy liberado',
                }

            return {
                'status': 'ok',
                'active': False,
                'message': 'Joystick em neutro; modo autônomo livre no twist_mux',
            }

        elif action == 'relay':
            target = str(params.get('target', '')).lower()
            state = params.get('state', None)
            with self._lock:
                if target == 'fan':
                    new_state = (not self.telemetry['fan_on']) if state is None else bool(state)
                    self.telemetry['fan_on'] = new_state
                elif target == 'led':
                    new_state = (not self.telemetry['led_on']) if state is None else bool(state)
                    self.telemetry['led_on'] = new_state
                else:
                    return {'status': 'error', 'message': f'Relé desconhecido: {target}'}
                fan_on = bool(self.telemetry['fan_on'])
                led_on = bool(self.telemetry['led_on'])

            cmd_msg = String()
            cmd_msg.data = json.dumps({
                'target': target,
                'state': bool(new_state),
                'fan': fan_on,
                'led': led_on,
            })
            self.pub_relay_cmd.publish(cmd_msg)
            label = 'Ventoinha (K1)' if target == 'fan' else 'Fita LED 12V (K2)'
            return {
                'status': 'ok',
                'target': target,
                'state': bool(new_state),
                'fan_on': fan_on,
                'led_on': led_on,
                'message': f"{label} {'LIGADA' if new_state else 'DESLIGADA'}",
            }

        elif action == 'motion_profile':
            presets = {
                'SUAVE_CARGA': {
                    'motion_curve_type': 's_curve',
                    'motion_base_speed': 0.20,
                    'motion_max_accel': 0.25,
                    'motion_max_decel': 0.45,
                    'motion_max_jerk': 0.80,
                },
                'PADRAO': {
                    'motion_curve_type': 's_curve',
                    'motion_base_speed': 0.35,
                    'motion_max_accel': 0.50,
                    'motion_max_decel': 0.80,
                    'motion_max_jerk': 2.00,
                },
                'TURBO': {
                    'motion_curve_type': 'trapezoidal',
                    'motion_base_speed': 0.55,
                    'motion_max_accel': 1.00,
                    'motion_max_decel': 1.40,
                    'motion_max_jerk': 5.00,
                },
                'PRECISAO': {
                    'motion_curve_type': 's_curve',
                    'motion_base_speed': 0.14,
                    'motion_max_accel': 0.18,
                    'motion_max_decel': 0.40,
                    'motion_max_jerk': 0.60,
                },
            }
            payload: Dict[str, Any] = {}
            with self._lock:
                if 'profile' in params and params['profile'] is not None:
                    prof = str(params['profile']).upper()
                    self.telemetry['motion_profile'] = prof
                    payload['profile'] = prof
                    if prof in presets:
                        for k, v in presets[prof].items():
                            self.telemetry[k] = v
                if 'curve_type' in params and params['curve_type'] is not None:
                    ct = str(params['curve_type']).lower()
                    if ct in ('s_curve', 'trapezoidal', 'direto'):
                        self.telemetry['motion_curve_type'] = ct
                        payload['curve_type'] = ct
                for key, t_key in (
                    ('base_speed', 'motion_base_speed'),
                    ('max_accel', 'motion_max_accel'),
                    ('max_decel', 'motion_max_decel'),
                    ('max_jerk', 'motion_max_jerk'),
                ):
                    if key in params and params[key] is not None:
                        val = round(float(params[key]), 3)
                        self.telemetry[t_key] = val
                        payload[key] = val
                if 'profile' not in payload:
                    self.telemetry['motion_profile'] = 'PERSONALIZADO'
                    payload['profile'] = 'PERSONALIZADO'

                snap_profile = {
                    'motion_profile': self.telemetry['motion_profile'],
                    'motion_curve_type': self.telemetry['motion_curve_type'],
                    'motion_base_speed': self.telemetry['motion_base_speed'],
                    'motion_max_accel': self.telemetry['motion_max_accel'],
                    'motion_max_decel': self.telemetry['motion_max_decel'],
                    'motion_max_jerk': self.telemetry['motion_max_jerk'],
                }

            cmd_msg = String()
            cmd_msg.data = json.dumps(payload)
            self.pub_motion_profile.publish(cmd_msg)
            return {'status': 'ok', **snap_profile, 'message': f"Perfil {snap_profile['motion_profile']} aplicado"}

        elif action == 'line_mode':
            mode = str(params.get('mode', '')).strip().lower()
            if mode not in ('white_line', 'dark_line', 'hsv'):
                return {'status': 'error', 'message': f'Modo de linha inválido: {mode}'}
            with self._lock:
                self.telemetry['line_mode'] = mode
            cmd_msg = String()
            cmd_msg.data = json.dumps({'mode': mode})
            self.pub_line_mode.publish(cmd_msg)
            labels = {
                'white_line': 'Linha Branca (Padrão)',
                'dark_line': 'Linha Preta',
                'hsv': 'HSV',
            }
            return {
                'status': 'ok',
                'line_mode': mode,
                'message': f'Modo de linha alterado para {labels[mode]}',
            }

        elif action == 'obstacle_config':
            try:
                raw_dist = params.get('stop_distance_m', self.telemetry.get('obstacle_stop_distance_m', 0.25))
                dist = max(0.05, min(2.50, round(float(raw_dist), 2)))
            except (TypeError, ValueError):
                return {'status': 'error', 'message': 'Distância de obstáculo inválida'}

            with self._lock:
                self.telemetry['obstacle_stop_distance_m'] = dist
                if 'stop_on_obstacle' in params and params['stop_on_obstacle'] is not None:
                    self.telemetry['stop_on_obstacle'] = bool(params['stop_on_obstacle'])
                stop_enabled = bool(self.telemetry['stop_on_obstacle'])
                self._refresh_us_obstacle()

            payload = {
                'stop_distance_m': dist,
                'stop_on_obstacle': stop_enabled,
            }
            cmd_msg = String()
            cmd_msg.data = json.dumps(payload)
            self.pub_obstacle_config.publish(cmd_msg)
            cm = int(round(dist * 100))
            state_lbl = 'Parada Auto ATIVA' if stop_enabled else 'Parada Auto DESLIGADA'
            return {
                'status': 'ok',
                'obstacle_stop_distance_m': dist,
                'stop_on_obstacle': stop_enabled,
                'message': f'Obstáculo configurado: {cm} cm ({state_lbl})',
            }

        elif action == 'clear_motor_faults':
            with self._lock:
                for side_key in ('left', 'right'):
                    self.motors_state[side_key]['sticky_faults_mask'] = 0
                    self.motors_state[side_key]['sticky_faults'] = []
            if self.cli_clear_motor_faults.wait_for_service(timeout_sec=0.4):
                req = Trigger.Request()
                self.cli_clear_motor_faults.call_async(req)
                return {
                    'status': 'ok',
                    'message': 'Sticky Faults limpos nos 2 SPARK MAX (CAN ID 1 & 2)',
                }
            return {
                'status': 'ok',
                'simulated': True,
                'message': 'Sticky Faults limpos (modo simulação / sem driver USB)',
            }

        elif action == 'identify_motor':
            side = str(params.get('side', 'left') or 'left').lower()
            if side not in ('left', 'right'):
                return {'status': 'error', 'message': f'Lado inválido para identify_motor: {side}'}
            cli = self.cli_identify_left if side == 'left' else self.cli_identify_right
            label = 'Esquerdo (CAN ID 1)' if side == 'left' else 'Direito (CAN ID 2)'
            if cli.wait_for_service(timeout_sec=0.4):
                req = Trigger.Request()
                cli.call_async(req)
                return {
                    'status': 'ok',
                    'side': side,
                    'message': f'Comando Identify LED enviado ao SPARK MAX {label}',
                }
            return {
                'status': 'ok',
                'side': side,
                'simulated': True,
                'message': f'Identify LED {label} acionado (modo simulação)',
            }

        elif action == 'mission_dispatch':
            pickup = str(params.get('pickup') or '').strip()
            dropoff = str(params.get('dropoff') or '').strip()
            if not pickup or not dropoff:
                return {'status': 'error', 'message': 'Selecione estações de coleta e entrega'}
            wait_mode = str(params.get('wait_mode') or 'manual').strip().lower()
            if wait_mode not in ('manual', 'timer'):
                wait_mode = 'manual'
            try:
                dwell_sec = max(1.0, min(120.0, float(params.get('dwell_sec', 5.0) or 5.0)))
            except (TypeError, ValueError):
                dwell_sec = 5.0
            return_to_base = bool(params.get('return_to_base', False))
            payload = {
                'action': 'dispatch',
                'pickup': pickup,
                'dropoff': dropoff,
                'wait_mode': wait_mode,
                'dwell_sec': dwell_sec,
                'return_to_base': return_to_base,
            }
            self._publish_json_cmd(self.pub_mission_cmd, payload)
            return {
                'status': 'ok',
                'message': f'Missão enviada: {pickup} → {dropoff}',
            }

        elif action in ('mission_confirm', 'mission_pause', 'mission_resume', 'mission_cancel', 'mission_clear_queue'):
            cmd_map = {
                'mission_confirm': ('confirm', 'Parada confirmada; prosseguindo missão'),
                'mission_pause': ('pause', 'Missão pausada'),
                'mission_resume': ('resume', 'Missão retomada'),
                'mission_cancel': ('cancel', 'Missão cancelada'),
                'mission_clear_queue': ('clear_queue', 'Fila de missões limpa'),
            }
            sub_action, ok_msg = cmd_map[action]
            self._publish_json_cmd(self.pub_mission_cmd, {'action': sub_action})
            return {'status': 'ok', 'message': ok_msg}

        elif action == 'set_initial_node':
            node_id = str(params.get('node_id') or '').strip()
            if not node_id:
                return {'status': 'error', 'message': 'Informe o node_id inicial'}
            self._publish_json_cmd(self.pub_loc_cmd, {'action': 'set_node', 'node_id': node_id})
            with self._lock:
                if (time.monotonic() - self.last_loc_time) > 2.5:
                    self.telemetry['localization']['current_node'] = node_id
                    for n in self.telemetry['map_data'].get('nodes', []):
                        if n.get('id') == node_id:
                            self.telemetry['localization']['x'] = float(n.get('x', 0.0))
                            self.telemetry['localization']['y'] = float(n.get('y', 0.0))
                            break
            return {'status': 'ok', 'message': f'Posição inicial sincronizada em {node_id}'}

        elif action == 'map_select':
            map_name = str(params.get('map_name') or '').strip()
            if not map_name:
                return {'status': 'error', 'message': 'Nome do mapa não informado'}
            self._publish_json_cmd(self.pub_map_cmd, {'action': 'select', 'map_name': map_name})
            with self._lock:
                offline = (time.monotonic() - self.last_map_time) > 2.5
                if offline and map_name in self._maps_fallback_cache:
                    selected = copy.deepcopy(self._maps_fallback_cache[map_name])
                    selected['available_maps'] = sorted(self._maps_fallback_cache.keys())
                    selected['source'] = 'fallback'
                    selected['live'] = False
                    self.telemetry['map_data'] = selected
                self.telemetry['localization']['map_name'] = map_name
            return {'status': 'ok', 'map_name': map_name, 'message': f'Mapa selecionado: {map_name}'}

        elif action == 'map_save':
            raw_map = params.get('map')
            if not isinstance(raw_map, dict):
                return {'status': 'error', 'message': 'Objeto map inválido'}
            norm_map = self._normalize_map_dict(raw_map, fallback_name=str(raw_map.get('name') or 'pista_real'))
            map_name = norm_map['name']
            self._publish_json_cmd(self.pub_map_cmd, {'action': 'save', 'map': norm_map})
            saved_yaml = False
            safe_name = all(c.isalnum() or c in ('_', '-') for c in map_name)
            if HAS_YAML and self._maps_dir and safe_name and os.path.isdir(self._maps_dir):
                try:
                    fpath = os.path.join(self._maps_dir, f'{map_name}.yaml')
                    with open(fpath, 'w', encoding='utf-8') as f:
                        yaml.safe_dump(norm_map, f, sort_keys=False, allow_unicode=True)
                    saved_yaml = True
                except Exception:
                    saved_yaml = False
            with self._lock:
                self._maps_fallback_cache[map_name] = copy.deepcopy(norm_map)
                offline = (time.monotonic() - self.last_map_time) > 2.5
                if offline:
                    updated = copy.deepcopy(norm_map)
                    updated['available_maps'] = sorted(self._maps_fallback_cache.keys())
                    updated['source'] = 'fallback'
                    updated['live'] = False
                    self.telemetry['map_data'] = updated
            suffix = ' (YAML local atualizado)' if saved_yaml else ''
            return {'status': 'ok', 'saved_yaml': saved_yaml, 'message': f'Mapa {map_name} salvo{suffix}'}

        elif action == 'map_learn_start':
            map_name = str(params.get('map_name') or self.telemetry['map_data'].get('name') or 'pista_real').strip()
            self._publish_json_cmd(self.pub_loc_cmd, {'action': 'learn_start', 'map_name': map_name})
            return {'status': 'ok', 'message': f'Auto-calibração de pista iniciada ({map_name})'}

        elif action == 'map_learn_stop':
            save_flag = bool(params.get('save', True))
            self._publish_json_cmd(self.pub_loc_cmd, {'action': 'learn_stop', 'save': save_flag})
            msg_txt = 'Auto-calibração finalizada e salva' if save_flag else 'Auto-calibração encerrada sem salvar'
            return {'status': 'ok', 'message': msg_txt}

        elif action == 'map_mark_intersection':
            self._publish_json_cmd(self.pub_loc_cmd, {'action': 'learn_mark_intersection'})
            return {'status': 'ok', 'message': 'Interseção virtual marcada no ponto atual'}

        return {'status': 'error', 'message': f'Ação desconhecida: {action}'}

    def _start_http_server(self):
        node_ref = self
        candidates = [
            os.path.join(os.path.dirname(os.path.abspath(__file__)), 'static'),
            '/workspace/install/agv_dashboard/share/agv_dashboard/static',
            '/workspace/src/agv_dashboard/agv_dashboard/static',
        ]
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.insert(1, os.path.join(get_package_share_directory('agv_dashboard'), 'static'))
        except Exception:
            pass
        static_dir = next(
            (d for d in candidates if os.path.isfile(os.path.join(d, 'index.html'))),
            candidates[0],
        )

        class CustomHandler(http.server.SimpleHTTPRequestHandler):
            def __init__(self, *args, **kwargs):
                super().__init__(*args, directory=static_dir, **kwargs)

            def do_GET(self):
                parsed = urllib.parse.urlsplit(self.path)
                route = parsed.path
                query = urllib.parse.parse_qs(parsed.query)
                prefer_raw = (query.get('raw', ['0'])[0] == '1')

                if route == '/api/status':
                    payload = json.dumps(node_ref.get_status_snapshot()).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(payload)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    self.wfile.write(payload)
                    return

                if route == '/api/telemetry_history':
                    try:
                        limit = int(query.get('limit', ['0'])[0])
                    except ValueError:
                        limit = 0
                    payload = json.dumps(node_ref.get_history_snapshot(limit=limit)).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(payload)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    self.wfile.write(payload)
                    return

                if route == '/api/logs':
                    try:
                        since = int(query.get('since', ['0'])[0])
                    except ValueError:
                        since = 0
                    try:
                        limit = int(query.get('limit', ['200'])[0])
                    except ValueError:
                        limit = 200
                    payload = json.dumps(node_ref.get_logs_snapshot(since=since, limit=limit)).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Content-Length', str(len(payload)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    self.wfile.write(payload)
                    return

                if route == '/api/camera_frame.jpg':
                    jpg = node_ref.get_camera_jpeg(prefer_raw=prefer_raw)
                    if jpg is None:
                        self.send_response(404)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                    return

                if route == '/api/camera_stream':
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    try:
                        while rclpy.ok():
                            jpg = node_ref.get_camera_jpeg(prefer_raw=prefer_raw)
                            if jpg is not None:
                                header = (
                                    b'--frame\r\n'
                                    b'Content-Type: image/jpeg\r\n'
                                    + f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii')
                                )
                                self.wfile.write(header + jpg + b'\r\n')
                                self.wfile.flush()
                            time.sleep(0.066)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    return

                super().do_GET()

            def do_POST(self):
                parsed = urllib.parse.urlsplit(self.path)
                if parsed.path == '/api/command':
                    content_length = int(self.headers.get('Content-Length', 0))
                    body = self.rfile.read(content_length).decode('utf-8')
                    try:
                        data = json.loads(body)
                        action = data.get('action', '')
                        res = node_ref.handle_user_command(action, data)
                        payload = json.dumps(res).encode('utf-8')
                        self.send_response(200)
                        self.send_header('Content-Type', 'application/json')
                        self.send_header('Content-Length', str(len(payload)))
                        self.send_header('Access-Control-Allow-Origin', '*')
                        self.end_headers()
                        self.wfile.write(payload)
                    except Exception as e:
                        self.send_response(400)
                        self.end_headers()
                        self.wfile.write(str(e).encode('utf-8'))
                    return
                self.send_response(404)
                self.end_headers()

            def log_message(self, format, *args):
                # Silencia logs de GET estático no terminal
                return

        def run_server():
            with ThreadingHTTPServer(('0.0.0.0', self.port), CustomHandler) as httpd:
                httpd.serve_forever()

        t = threading.Thread(target=run_server, daemon=True)
        t.start()


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
