#!/usr/bin/env python3
"""
Nó Gerenciador de Missões Logísticas, Roteamento Dijkstra e Controle de Aproximação do AGV.

Responsabilidades:
1. Consome mapa topológico (/agv/map_data) e localização híbrida (/agv/localization_status).
2. Calcula rotas ótimas via Dijkstra ponderado por distance_m (suportando múltiplas etapas:
   atual -> pickup -> dropoff -> base).
3. Opera máquina de estados finitos (FSM) de missões logísticas:
   IDLE, NAV_TO_PICKUP, AT_PICKUP_WAITING, NAV_TO_DROPOFF, AT_DROPOFF_WAITING,
   RETURNING_BASE, PAUSED_OBSTACLE, PAUSED_MANUAL, ABORTED_ESTOP, COMPLETED.
4. Coordena /agv/command ('START'/'STOP'), /agv/branch_hint ('LEFT'/'RIGHT'/'CENTER')
   na janela de bifurcação e /agv/mission_speed_scale (desaceleração suave < 0.55 m).
5. Publica /agv/mission_status a 5 Hz + imediato em toda transição de estado.
"""

import heapq
import json
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String


NAV_STATES = ('NAV_TO_PICKUP', 'NAV_TO_DROPOFF', 'RETURNING_BASE')
WAIT_STATES = ('AT_PICKUP_WAITING', 'AT_DROPOFF_WAITING')
ESTOP_SAFETY_STATES = (
    'HARDWARE_ESTOP_ACTIVE',
    'ESTOP_CLEARED_PENDING_RESET',
    'WATCHDOG_TIMEOUT',
    'DRIVER_FAULT',
)


def _normalize_angle(angle: float) -> float:
    """Normaliza ângulo em radianos para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # Mapa e grafo topológico
        self.map_name = ''
        self.nodes_by_id = {}
        self.adjacency = {}
        self.base_node_id = None
        self.approach_slowdown_m = 0.55
        self.approach_speed_scale = 0.45

        # Entradas de telemetria
        self.loc_status = {}
        self.line_follower_state = 'IDLE'
        self.obstacle_detected = False
        self.hw_safety_state = 'INIT'

        # Estado da FSM e fila de missões
        self.state = 'IDLE'
        self.pre_obstacle_state = None
        self.pre_pause_state = None
        self.manual_paused = False
        self.active_mission = None
        self.mission_queue = []
        self._mission_seq = 1

        self.planned_path = []
        self.planned_edges = []
        self._triggered_turn_nodes = set()
        self.stage_target = None
        self.dist_to_target_m = 0.0
        self.active_branch_hint = 'CENTER'
        self.current_speed_scale = 1.0
        self.wait_mode = 'manual'
        self.wait_remaining_s = 0.0
        self.last_error = ''

        self._last_tick_mono = time.monotonic()
        self._last_start_cmd_mono = 0.0
        self._last_uturn_mono = -1e9
        self._last_self_cmd = None
        self._last_self_cmd_mono = 0.0
        self._self_cmd_echo_window_s = 0.25
        self._last_published_hint = None
        self._last_published_scale = None
        self._triggered_turn_nodes = set()

        # Publishers
        self.mission_status_pub = self.create_publisher(String, '/agv/mission_status', 10)
        self.command_pub = self.create_publisher(String, '/agv/command', 10)
        self.branch_hint_pub = self.create_publisher(String, '/agv/branch_hint', 10)
        self.speed_scale_pub = self.create_publisher(Float32, '/agv/mission_speed_scale', 10)
        self.maneuver_pub = self.create_publisher(String, '/agv/maneuver_command', 10)

        # Subscribers
        self.loc_sub = self.create_subscription(
            String, '/agv/localization_status', self.localization_callback, 10
        )
        self.map_sub = self.create_subscription(
            String, '/agv/map_data', self.map_data_callback, 10
        )
        self.mission_cmd_sub = self.create_subscription(
            String, '/agv/mission_command', self.mission_command_callback, 10
        )
        self.state_sub = self.create_subscription(
            String, '/agv/state', self.agv_state_callback, 10
        )
        self.agv_cmd_sub = self.create_subscription(
            String, '/agv/command', self.agv_command_callback, 10
        )
        self.obstacle_sub = self.create_subscription(
            Bool, '/agv/obstacle_detected', self.obstacle_callback, 10
        )
        self.hw_status_sub = self.create_subscription(
            String, '/agv/hardware_status', self.hw_status_callback, 10
        )

        # Loop principal da FSM a 5 Hz
        self.timer = self.create_timer(0.2, self._tick)

        self.get_logger().info('MissionManagerNode iniciado | Estado: IDLE | Loop: 5 Hz')
        self.publish_mission_status()

    # ------------------------------------------------------------------
    # Utilitários de publicação e roteamento
    # ------------------------------------------------------------------

    def _send_agv_command(self, cmd: str, force: bool = False):
        cmd_upper = cmd.strip().upper()
        now = time.monotonic()
        if cmd_upper == 'START' and not force:
            if (now - self._last_start_cmd_mono) < 0.45:
                return
            self._last_start_cmd_mono = now
        elif cmd_upper == 'START':
            self._last_start_cmd_mono = now

        self._last_self_cmd = cmd_upper
        self._last_self_cmd_mono = now
        msg = String()
        msg.data = cmd_upper
        self.command_pub.publish(msg)

    def _is_self_command_echo(self, cmd_upper: str, window_s: float = None) -> bool:
        win = self._self_cmd_echo_window_s if window_s is None else window_s
        if self._last_self_cmd != cmd_upper:
            return False
        return (time.monotonic() - self._last_self_cmd_mono) <= win

    def _publish_zero_speed_scale(self):
        self.current_speed_scale = 0.0
        self._last_published_scale = 0.0
        msg = Float32()
        msg.data = 0.0
        self.speed_scale_pub.publish(msg)

    def _publish_branch_hint(self, hint: str, force: bool = False):
        hint_clean = hint if hint in ('CENTER', 'LEFT', 'RIGHT') else 'CENTER'
        self.active_branch_hint = hint_clean
        if force or hint_clean != self._last_published_hint:
            self._last_published_hint = hint_clean
            msg = String()
            msg.data = hint_clean
            self.branch_hint_pub.publish(msg)

    def _publish_speed_scale(self, scale: float, force: bool = False):
        clamped = max(0.25, min(1.0, float(scale)))
        self.current_speed_scale = clamped
        if force or self._last_published_scale is None or abs(clamped - self._last_published_scale) > 1e-3:
            self._last_published_scale = clamped
            msg = Float32()
            msg.data = clamped
            self.speed_scale_pub.publish(msg)

    def _is_estop_active(self) -> bool:
        if self.hw_safety_state in ESTOP_SAFETY_STATES:
            return True
        if self.line_follower_state in ('HARDWARE_ESTOP_ACTIVE', 'RECOVERY_PENDING'):
            return True
        return False

    def _dijkstra(self, start_id: str, goal_id: str, robot_yaw=None):
        """Encontra menor caminho ponderado por distance_m entre start_id e goal_id."""
        if not start_id or not goal_id:
            return float('inf'), [], []
        if start_id not in self.nodes_by_id or goal_id not in self.nodes_by_id:
            return float('inf'), [], []
        if start_id == goal_id:
            return 0.0, [start_id], []

        parsed_yaw = None
        if robot_yaw is not None:
            try:
                val = float(robot_yaw)
                if math.isfinite(val):
                    parsed_yaw = val
            except (TypeError, ValueError):
                parsed_yaw = None

        dist = {start_id: 0.0}
        prev_node = {}
        prev_edge = {}
        heap = [(0.0, start_id)]
        visited = set()

        while heap:
            cur_dist, u = heapq.heappop(heap)
            if u in visited:
                continue
            visited.add(u)
            if u == goal_id:
                break

            for edge in self.adjacency.get(u, []):
                v = str(edge.get('to', '')).strip()
                if not v or v in visited:
                    continue
                w = max(0.01, float(edge.get('distance_m', 1.0)))
                if u == start_id and parsed_yaw is not None:
                    vec = self._edge_tangent(edge, edge.get('from'), v, from_end=False)
                    if vec is not None:
                        e_yaw = math.atan2(vec[1], vec[0])
                        if abs(_normalize_angle(e_yaw - parsed_yaw)) > 2.05:
                            w += 0.8
                cand = cur_dist + w
                if cand < dist.get(v, float('inf')):
                    dist[v] = cand
                    prev_node[v] = u
                    prev_edge[v] = edge
                    heapq.heappush(heap, (cand, v))

        if goal_id not in dist:
            return float('inf'), [], []

        node_path = []
        edge_path = []
        cur = goal_id
        while cur != start_id:
            node_path.append(cur)
            edge_path.append(prev_edge[cur])
            cur = prev_node[cur]
        node_path.append(start_id)
        node_path.reverse()
        edge_path.reverse()
        return dist[goal_id], node_path, edge_path

    # ------------------------------------------------------------------
    # Callbacks de tópicos
    # ------------------------------------------------------------------

    def map_data_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warn(f'JSON inválido em /agv/map_data: {exc}')
            return

        nodes = data.get('nodes') or []
        edges = data.get('edges') or []
        self.map_name = str(data.get('name', ''))
        self.approach_slowdown_m = max(0.10, float(data.get('approach_slowdown_m', 0.55)))
        self.approach_speed_scale = max(0.25, min(1.0, float(data.get('approach_speed_scale', 0.45))))

        self.nodes_by_id = {}
        self.base_node_id = None
        for node in nodes:
            nid = str(node.get('id', '')).strip()
            if not nid:
                continue
            self.nodes_by_id[nid] = node
            if self.base_node_id is None and str(node.get('role', '')).lower() == 'base':
                self.base_node_id = nid
        if self.base_node_id is None and nodes:
            self.base_node_id = str(nodes[0].get('id', '')).strip() or None

        self.adjacency = {}
        explicit_pairs = set()
        for edge in edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            if u and v:
                self.adjacency.setdefault(u, []).append(edge)
                explicit_pairs.add((u, v))

        for edge in edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            if u and v and (v, u) not in explicit_pairs:
                wps = edge.get('waypoints') or []
                rev_edge = {
                    'from': v,
                    'to': u,
                    'reversed': True,
                    'waypoints': list(reversed(wps)) if isinstance(wps, (list, tuple)) else [],
                    'branch_hint': 'CENTER',
                    'branch_window_m': 0.0,
                    'distance_m': edge.get('distance_m', 1.0),
                }
                self.adjacency.setdefault(v, []).append(rev_edge)
                explicit_pairs.add((v, u))

    def localization_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                self.loc_status = data
        except Exception:
            return

    def agv_state_callback(self, msg: String):
        new_state = msg.data.strip().upper()
        prev_state = self.line_follower_state
        self.line_follower_state = new_state

        if (
            new_state == 'REMOTE_STOP_REQUESTED'
            and prev_state != 'REMOTE_STOP_REQUESTED'
            and self.state in NAV_STATES
            and not self._is_self_command_echo('STOP')
        ):
            self._pause_mission_manual(
                send_stop=False,
                reason='estado REMOTE_STOP_REQUESTED externo',
            )

    def agv_command_callback(self, msg: String):
        cmd = msg.data.strip().upper()
        if not cmd:
            return
        if self._is_self_command_echo(cmd):
            return

        if cmd in ('STOP', 'IDLE', 'PAUSE'):
            self._pause_mission_manual(
                send_stop=False,
                reason=f'comando externo {cmd} em /agv/command',
            )
        elif cmd in ('START', 'GO', 'RUN'):
            if self.manual_paused and self.active_mission is not None and not self._is_estop_active():
                self._handle_resume()

    def obstacle_callback(self, msg: Bool):
        self.obstacle_detected = bool(msg.data)

    def hw_status_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.hw_safety_state = str(data.get('safety_state', 'UNKNOWN')).upper()
        except Exception:
            return

    def mission_command_callback(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f'JSON inválido em /agv/mission_command: {exc}')
            return

        action = str(cmd.get('action', '')).strip().lower()

        if action == 'dispatch':
            self._handle_dispatch(cmd)
        elif action == 'confirm':
            self._handle_confirm()
        elif action == 'pause':
            self._handle_pause()
        elif action == 'resume':
            self._handle_resume()
        elif action == 'cancel':
            self._handle_cancel()
        elif action == 'clear_queue':
            self.mission_queue.clear()
            self.get_logger().info('Fila de missões limpa.')
            self.publish_mission_status()
        else:
            self.get_logger().warn(f'Ação desconhecida em /agv/mission_command: "{action}"')

    # ------------------------------------------------------------------
    # Manipuladores de comandos da FSM
    # ------------------------------------------------------------------

    def _handle_dispatch(self, cmd: dict):
        pickup = str(cmd.get('pickup', '')).strip()
        dropoff = str(cmd.get('dropoff', '')).strip()
        if not pickup or not dropoff:
            self.last_error = 'Campos pickup e dropoff são obrigatórios em dispatch.'
            self.get_logger().warn(self.last_error)
            self.publish_mission_status()
            return

        if self.nodes_by_id and (pickup not in self.nodes_by_id or dropoff not in self.nodes_by_id):
            self.last_error = f'Nó inválido no mapa "{self.map_name}": pickup={pickup}, dropoff={dropoff}.'
            self.get_logger().warn(self.last_error)
            self.publish_mission_status()
            return

        wait_mode = str(cmd.get('wait_mode', 'manual')).strip().lower()
        if wait_mode not in ('manual', 'timer'):
            wait_mode = 'manual'
        dwell_raw = cmd.get('dwell_sec', cmd.get('dwell_time_sec', 5.0))
        try:
            dwell_sec = max(0.0, float(dwell_raw))
        except (TypeError, ValueError):
            dwell_sec = 5.0
        return_to_base = bool(cmd.get('return_to_base', False))

        mission = {
            'id': self._mission_seq,
            'pickup': pickup,
            'dropoff': dropoff,
            'wait_mode': wait_mode,
            'dwell_sec': dwell_sec,
            'return_to_base': return_to_base,
        }
        self._mission_seq += 1
        self.mission_queue.append(mission)
        self.last_error = ''
        self.get_logger().info(
            f'Missão #{mission["id"]} enfileirada: {pickup} -> {dropoff} '
            f'(wait={wait_mode}, dwell={dwell_sec:.1f}s, base={return_to_base})'
        )

        if (
            self.state in ('IDLE', 'COMPLETED', 'ABORTED_ESTOP', 'PAUSED_MANUAL')
            and self.active_mission is None
            and not self._is_estop_active()
        ):
            self.manual_paused = False
            if self.state in ('ABORTED_ESTOP', 'PAUSED_MANUAL'):
                self.state = 'IDLE'
            self._try_start_next_mission()
        self.publish_mission_status()

    def _handle_confirm(self):
        if self.state in WAIT_STATES:
            self.get_logger().info(f'Confirmação manual recebida em {self.state}.')
            self._advance_from_waiting()
            self.publish_mission_status()
        else:
            self.get_logger().warn(f'Comando confirm ignorado no estado {self.state}.')

    def _pause_mission_manual(self, send_stop: bool = True, reason: str = 'pausa manual'):
        if self.state == 'PAUSED_MANUAL':
            self.manual_paused = True
            self._publish_zero_speed_scale()
            if send_stop:
                self._send_agv_command('STOP', force=True)
            self.publish_mission_status()
            return

        if self.state in NAV_STATES or self.state in WAIT_STATES:
            self.pre_pause_state = self.state
        elif self.state == 'PAUSED_OBSTACLE':
            self.pre_pause_state = self.pre_obstacle_state or 'NAV_TO_PICKUP'
            self.pre_obstacle_state = None
        else:
            return

        self.manual_paused = True
        self.state = 'PAUSED_MANUAL'
        self._publish_zero_speed_scale()
        if send_stop:
            self._send_agv_command('STOP', force=True)
        self.get_logger().info(
            f'Missão pausada ({reason}): {self.pre_pause_state} -> PAUSED_MANUAL.'
        )
        self.publish_mission_status()

    def _handle_pause(self):
        self._pause_mission_manual(send_stop=True, reason='comando pause')

    def _handle_resume(self):
        if not self.manual_paused:
            return
        if self._is_estop_active():
            self.get_logger().warn('Retomada ignorada: E-Stop ativo.')
            return

        self.manual_paused = False
        if self.state == 'PAUSED_MANUAL' and self.pre_pause_state:
            self.state = self.pre_pause_state
        self.pre_pause_state = None

        if self.state in NAV_STATES:
            self._update_nav_guidance()
            if not self.obstacle_detected and not self._is_estop_active():
                if self.planned_edges:
                    self._check_and_trigger_uturn(
                        self.planned_edges[0], angle_threshold=2.05, cooldown_s=2.0
                    )
                self._send_agv_command('START', force=True)
        elif self.state in WAIT_STATES:
            self._publish_speed_scale(1.0, force=True)
            self._send_agv_command('STOP', force=True)

        self.get_logger().info(f'Missão retomada em {self.state}.')
        self.publish_mission_status()

    def _handle_cancel(self):
        self._send_agv_command('STOP', force=True)
        self._publish_branch_hint('CENTER', force=True)
        self._publish_speed_scale(1.0, force=True)
        self.active_mission = None
        self.pre_obstacle_state = None
        self.pre_pause_state = None
        self.manual_paused = False
        self.planned_path = []
        self.planned_edges = []
        self._triggered_turn_nodes = set()
        self.stage_target = None
        self.dist_to_target_m = 0.0
        self.wait_remaining_s = 0.0
        self.last_error = ''
        self.state = 'IDLE'
        self.get_logger().info('Missão ativa cancelada; FSM retornou para IDLE.')
        self.publish_mission_status()

    # ------------------------------------------------------------------
    # Transições internas da FSM
    # ------------------------------------------------------------------

    def _resolve_start_node(self, target_node: str = None):
        """Resolve o nó inicial mais próximo quando o AGV está entre dois nós."""
        current_node = self.loc_status.get('current_node')
        next_node = self.loc_status.get('next_node')
        curr_valid = bool(current_node and current_node in self.nodes_by_id)
        next_valid = bool(next_node and next_node in self.nodes_by_id)
        if not curr_valid and not next_valid:
            return None

        if curr_valid and next_valid:
            d_curr = self._node_distance_2d(current_node, float('inf'))
            d_next = self._node_distance_2d(next_node, float('inf'))
            if math.isfinite(d_curr) and math.isfinite(d_next):
                chosen = next_node if d_next < d_curr else current_node
            else:
                try:
                    progress = float(self.loc_status.get('edge_progress', 0.0))
                except (TypeError, ValueError):
                    progress = 0.0
                chosen = next_node if progress >= 0.5 else current_node
        else:
            chosen = current_node if curr_valid else next_node

        if (
            target_node
            and chosen == target_node
            and not self._is_physically_at_node(target_node, tol_m=0.35)
        ):
            other = next_node if chosen == current_node else current_node
            if other and other in self.nodes_by_id and other != target_node:
                return other

        return chosen

    def _find_adj_edge(self, from_id: str, to_id: str):
        for edge in self.adjacency.get(from_id, []):
            if str(edge.get('to', '')).strip() == to_id:
                return edge
        return None

    def _edge_turn_penalty(self, edge: dict, robot_yaw) -> float:
        if edge is None or robot_yaw is None:
            return 0.0
        vec = self._edge_tangent(edge, edge.get('from'), edge.get('to'), from_end=False)
        if vec is None:
            return 0.0
        e_yaw = math.atan2(vec[1], vec[0])
        return 0.8 if abs(_normalize_angle(e_yaw - robot_yaw)) > 2.05 else 0.0

    def _plan_route_from_pose(self, target_node: str):
        """Planeja a rota a partir da posição real do AGV na aresta atual (forward vs backward)."""
        if not target_node or target_node not in self.nodes_by_id:
            return None
        if self._is_physically_at_node(target_node, tol_m=0.35):
            return None

        u = self.loc_status.get('current_node')
        v = self.loc_status.get('next_node')
        if not u or not v or u == v or u not in self.nodes_by_id or v not in self.nodes_by_id:
            return None
        edge_uv = self._find_adj_edge(u, v)
        if edge_uv is None:
            return None

        edge_len = max(0.01, float(edge_uv.get('distance_m', 1.0)))
        if 'distance_on_edge_m' in self.loc_status:
            try:
                dist_from_u = max(0.0, min(edge_len, float(self.loc_status.get('distance_on_edge_m', 0.0))))
            except (TypeError, ValueError):
                dist_from_u = 0.0
        elif 'remaining_m' in self.loc_status:
            try:
                rem = max(0.0, min(edge_len, float(self.loc_status.get('remaining_m', 0.0))))
                dist_from_u = max(0.0, edge_len - rem)
            except (TypeError, ValueError):
                dist_from_u = 0.0
        else:
            du = self._node_distance_2d(u, float('inf'))
            dv = self._node_distance_2d(v, float('inf'))
            if math.isfinite(du) and math.isfinite(dv) and (du + dv) > 1e-6:
                dist_from_u = edge_len * (du / (du + dv))
            else:
                dist_from_u = 0.0
        dist_to_v = max(0.0, edge_len - dist_from_u)

        loc_yaw = self._get_loc_yaw()
        candidates = []

        fwd_pen = self._edge_turn_penalty(edge_uv, loc_yaw)
        if v == target_node:
            candidates.append((dist_to_v + fwd_pen, [u, v], [edge_uv]))
        else:
            v_vec = self._edge_tangent(edge_uv, u, v, from_end=True)
            v_yaw = math.atan2(v_vec[1], v_vec[0]) if v_vec is not None else loc_yaw
            fwd_d, fwd_nodes, fwd_edges = self._dijkstra(v, target_node, robot_yaw=v_yaw)
            if fwd_nodes and (len(fwd_nodes) < 2 or fwd_nodes[1] != u):
                candidates.append((dist_to_v + fwd_pen + fwd_d, [u] + fwd_nodes, [edge_uv] + fwd_edges))

        edge_vu = self._find_adj_edge(v, u)
        if edge_vu is not None:
            bwd_pen = self._edge_turn_penalty(edge_vu, loc_yaw)
            if u == target_node:
                candidates.append((dist_from_u + bwd_pen, [v, u], [edge_vu]))
            else:
                u_vec = self._edge_tangent(edge_vu, v, u, from_end=True)
                u_yaw = math.atan2(u_vec[1], u_vec[0]) if u_vec is not None else loc_yaw
                bwd_d, bwd_nodes, bwd_edges = self._dijkstra(u, target_node, robot_yaw=u_yaw)
                if bwd_nodes and (len(bwd_nodes) < 2 or bwd_nodes[1] != v):
                    candidates.append((dist_from_u + bwd_pen + bwd_d, [v] + bwd_nodes, [edge_vu] + bwd_edges))

        if not candidates:
            return None
        return min(candidates, key=lambda item: item[0])

    def _try_start_next_mission(self):
        if not self.mission_queue or self._is_estop_active():
            return

        localized = bool(self.loc_status.get('localized', False))
        start_node = self._resolve_start_node(self.mission_queue[0]['pickup'])
        if not localized or not start_node or start_node not in self.nodes_by_id:
            self.last_error = 'Aguardando localização do AGV (tag ArUco ou set_node).'
            return

        mission = self.mission_queue.pop(0)
        self.active_mission = mission
        self.manual_paused = False
        self.pre_pause_state = None
        self.pre_obstacle_state = None
        self.last_error = ''

        preplanned = self._plan_route_from_pose(mission['pickup'])
        route_label = (
            ' -> '.join(preplanned[1])
            if preplanned and preplanned[1]
            else start_node
        )
        self.get_logger().info(
            f'Iniciando Missão #{mission["id"]} a partir de {route_label} -> {mission["pickup"]}'
        )
        self._start_stage(
            start_node,
            mission['pickup'],
            'NAV_TO_PICKUP',
            'AT_PICKUP_WAITING',
            preplanned=preplanned,
        )

    def _start_stage(self, from_node: str, target_node: str, nav_state: str, arrived_state: str, preplanned=None):
        self._triggered_turn_nodes = set()
        if preplanned is not None and preplanned[1]:
            total_dist, node_path, edge_path = preplanned
        else:
            if from_node == target_node:
                if self._is_physically_at_node(target_node, tol_m=0.35):
                    if arrived_state == 'COMPLETED':
                        self._enter_completed()
                    else:
                        self._enter_waiting(arrived_state)
                    return
                next_node = self.loc_status.get('next_node')
                if next_node and next_node in self.nodes_by_id and next_node != target_node:
                    from_node = next_node

            total_dist, node_path, edge_path = self._dijkstra(
                from_node, target_node, robot_yaw=self.loc_status.get('yaw')
            )
        if not node_path:
            self.last_error = f'Sem rota topológica de "{from_node}" até "{target_node}".'
            self.get_logger().error(self.last_error)
            self._send_agv_command('STOP', force=True)
            self._publish_branch_hint('CENTER', force=True)
            self._publish_speed_scale(1.0, force=True)
            self.active_mission = None
            self.planned_path = []
            self.planned_edges = []
            self.stage_target = None
            self.state = 'IDLE'
            return

        self.manual_paused = False
        self.planned_path = node_path
        self.planned_edges = edge_path
        self.stage_target = target_node
        self.dist_to_target_m = total_dist
        self.state = nav_state
        self._publish_speed_scale(1.0, force=True)
        self._update_nav_guidance()
        if not self.obstacle_detected and not self._is_estop_active():
            self._send_agv_command('START', force=True)
            if self.planned_edges:
                self._check_and_trigger_uturn(
                    self.planned_edges[0], angle_threshold=2.05, cooldown_s=2.0
                )

    def _enter_waiting(self, wait_state: str):
        self._send_agv_command('STOP', force=True)
        self._publish_branch_hint('CENTER', force=True)
        self._publish_speed_scale(1.0, force=True)
        self.planned_path = []
        self.planned_edges = []
        self._triggered_turn_nodes = set()
        self.dist_to_target_m = 0.0
        self.wait_mode = self.active_mission['wait_mode'] if self.active_mission else 'manual'
        if self.wait_mode == 'timer' and self.active_mission:
            self.wait_remaining_s = float(self.active_mission['dwell_sec'])
        else:
            self.wait_remaining_s = 0.0
        self.state = wait_state
        self.get_logger().info(
            f'Chegou em {self.stage_target} | Estado: {self.state} (wait_mode={self.wait_mode})'
        )

    def _enter_completed(self):
        self._send_agv_command('STOP', force=True)
        self._publish_branch_hint('CENTER', force=True)
        self._publish_speed_scale(1.0, force=True)
        self.planned_path = []
        self.planned_edges = []
        self._triggered_turn_nodes = set()
        self.stage_target = None
        self.pre_pause_state = None
        self.manual_paused = False
        self.dist_to_target_m = 0.0
        self.wait_remaining_s = 0.0
        self.state = 'COMPLETED'
        if self.active_mission:
            self.get_logger().info(f'Missão #{self.active_mission["id"]} concluída (COMPLETED).')
        self.active_mission = None

    def _advance_from_waiting(self):
        if not self.active_mission:
            self.state = 'IDLE'
            return
        current_node = self.stage_target or self.loc_status.get('current_node')
        if self.state == 'AT_PICKUP_WAITING':
            self._start_stage(
                current_node,
                self.active_mission['dropoff'],
                'NAV_TO_DROPOFF',
                'AT_DROPOFF_WAITING',
            )
        elif self.state == 'AT_DROPOFF_WAITING':
            if self.active_mission.get('return_to_base') and self.base_node_id:
                self._start_stage(
                    current_node,
                    self.base_node_id,
                    'RETURNING_BASE',
                    'COMPLETED',
                )
            else:
                self._enter_completed()

    def _resolve_node_dict(self, node_ref):
        if isinstance(node_ref, dict):
            return node_ref
        if node_ref is None:
            return None
        return self.nodes_by_id.get(str(node_ref).strip())

    @staticmethod
    def _unit_vector(dx: float, dy: float):
        mag = math.hypot(dx, dy)
        if mag <= 1e-6:
            return None
        return (dx / mag, dy / mag)

    def _edge_tangent(self, edge: dict, start_ref, end_ref, from_end: bool = False):
        wps = edge.get('waypoints') if isinstance(edge, dict) else None
        if isinstance(wps, (list, tuple)) and len(wps) >= 2:
            indices = range(len(wps) - 2, -1, -1) if from_end else range(len(wps) - 1)
            for i in indices:
                try:
                    dx = float(wps[i + 1][0]) - float(wps[i][0])
                    dy = float(wps[i + 1][1]) - float(wps[i][1])
                except (TypeError, ValueError, IndexError):
                    continue
                vec = self._unit_vector(dx, dy)
                if vec is not None:
                    return vec
        n_start = self._resolve_node_dict(start_ref)
        n_end = self._resolve_node_dict(end_ref)
        if n_start and n_end:
            return self._unit_vector(
                float(n_end.get('x', 0.0)) - float(n_start.get('x', 0.0)),
                float(n_end.get('y', 0.0)) - float(n_start.get('y', 0.0)),
            )
        return None

    def _compute_edge_turn_hint(self, prev_edge, next_edge, from_node, to_node) -> str:
        """Infere LEFT/RIGHT/CENTER pelo produto vetorial das tangentes de entrada e saída."""
        if not isinstance(prev_edge, dict) or not isinstance(next_edge, dict):
            return 'CENTER'
        v_in = self._edge_tangent(
            prev_edge,
            prev_edge.get('from'),
            from_node if from_node is not None else prev_edge.get('to'),
            from_end=True,
        )
        v_out = self._edge_tangent(
            next_edge,
            from_node if from_node is not None else next_edge.get('from'),
            to_node if to_node is not None else next_edge.get('to'),
            from_end=False,
        )
        if v_in is None or v_out is None:
            return 'CENTER'
        cross = v_in[0] * v_out[1] - v_in[1] * v_out[0]
        if cross > 0.25:
            return 'LEFT'
        if cross < -0.25:
            return 'RIGHT'
        return 'CENTER'

    def _edge_turn_hint_or_explicit(self, prev_edge, next_edge, junction_node=None, next_to_node=None) -> str:
        """Retorna LEFT/RIGHT/CENTER priorizando geometria para arestas reversas ou sem hint."""
        if not isinstance(prev_edge, dict) or not isinstance(next_edge, dict):
            return 'CENTER'
        explicit = str(next_edge.get('branch_hint', 'CENTER')).strip().upper()
        if explicit in ('LEFT', 'RIGHT') and not prev_edge.get('reversed') and not next_edge.get('reversed'):
            return explicit
        return self._compute_edge_turn_hint(
            prev_edge,
            next_edge,
            junction_node if junction_node is not None else next_edge.get('from'),
            next_to_node if next_to_node is not None else next_edge.get('to'),
        )

    def _edge_initial_tangent(self, edge: dict):
        """Retorna vetor tangente unitário inicial da aresta no sentido from -> to."""
        if not isinstance(edge, dict):
            return None
        return self._edge_tangent(edge, edge.get('from'), edge.get('to'), from_end=False)

    def _check_and_trigger_uturn(
        self, edge: dict, angle_threshold: float = 2.05, cooldown_s: float = 4.5
    ) -> bool:
        """Verifica se o robô está na contramão da aresta e aciona TURN_180."""
        if (
            not self.loc_status.get('localized')
            or 'yaw' not in self.loc_status
            or edge is None
        ):
            return False

        v_init = self._edge_initial_tangent(edge)
        if v_init is None:
            return False

        desired_yaw = _normalize_angle(math.atan2(v_init[1], v_init[0]))
        try:
            loc_yaw = float(self.loc_status.get('yaw', 0.0))
        except (TypeError, ValueError):
            return False

        delta = _normalize_angle(desired_yaw - loc_yaw)
        now = time.monotonic()
        if abs(delta) > angle_threshold and (now - self._last_uturn_mono) > cooldown_s:
            self._last_uturn_mono = now
            maneuver = String()
            maneuver.data = json.dumps({
                'type': 'TURN_180',
                'dir': 1.0 if delta >= 0.0 else -1.0,
                'target_yaw': round(desired_yaw, 4),
            })
            self.maneuver_pub.publish(maneuver)
            self.get_logger().info(
                f'[MANOBRA] TURN_180 acionado (delta={math.degrees(delta):.1f}°, '
                f'target_yaw={desired_yaw:.2f})'
            )
            return True
        return False

    def _get_loc_yaw(self):
        """Retorna yaw atual da localização em radianos, ou None se indisponível."""
        raw_yaw = self.loc_status.get('yaw') if isinstance(self.loc_status, dict) else None
        if raw_yaw is None:
            return None
        try:
            val = float(raw_yaw)
            return val if math.isfinite(val) else None
        except (TypeError, ValueError):
            return None

    def _compute_junction_turn_delta(self, junction_id: str, out_edge: dict):
        """Retorna (out_yaw, turn_delta) entre yaw atual e tangente inicial da aresta de saída."""
        jnode = self.nodes_by_id.get(junction_id) or {}
        v_out = self._edge_tangent(out_edge, junction_id, out_edge.get('to'), from_end=False)
        out_yaw = (
            math.atan2(v_out[1], v_out[0])
            if v_out is not None
            else float(jnode.get('yaw', 0.0))
        )
        out_yaw = _normalize_angle(out_yaw)
        loc_yaw = self._get_loc_yaw()
        turn_delta = _normalize_angle(out_yaw - loc_yaw) if loc_yaw is not None else None
        return out_yaw, turn_delta

    def _publish_turn_90_maneuver(self, junction_id: str, turn_hint: str, out_edge: dict):
        """Publica comando TURN_90 com skip_creep=True em /agv/maneuver_command."""
        self._triggered_turn_nodes.add(junction_id)
        out_yaw, turn_delta = self._compute_junction_turn_delta(junction_id, out_edge)
        if turn_delta is not None:
            turn_dir = 1.0 if turn_delta >= 0.0 else -1.0
            turn_rad = round(max(0.75, min(1.75, abs(turn_delta))), 4)
        else:
            turn_dir = 1.0 if turn_hint == 'LEFT' else -1.0
            turn_rad = 1.52
        maneuver = String()
        maneuver.data = json.dumps({
            'type': 'TURN_90',
            'side': turn_hint,
            'skip_creep': True,
            'target_yaw': round(out_yaw, 4),
            'turn_rad': turn_rad,
            'dir': turn_dir,
        })
        self.maneuver_pub.publish(maneuver)
        self.get_logger().info(
            f'[CURVA 90] Gatilho métrico em {junction_id} -> {turn_hint} '
            f'(target_yaw={out_yaw:.2f}, turn_rad={turn_rad:.2f}, dir={turn_dir:+.0f})'
        )

    def _node_distance_2d(self, node_id: str, fallback_m: float) -> float:
        """Calcula distância euclidiana 2D entre a pose atual do robô e um nó do mapa."""
        rx = self.loc_status.get('x')
        ry = self.loc_status.get('y')
        node_obj = self.nodes_by_id.get(node_id) or {}
        if (
            rx is not None
            and ry is not None
            and node_obj.get('x') is not None
            and node_obj.get('y') is not None
        ):
            try:
                return math.hypot(float(rx) - float(node_obj['x']), float(ry) - float(node_obj['y']))
            except (TypeError, ValueError):
                pass
        return fallback_m

    def _is_physically_at_node(self, node_id: str, tol_m: float = 0.32) -> bool:
        """Verifica chegada física ao nó via distância 2D real (com fallback topológico)."""
        if not node_id:
            return False
        d_2d = self._node_distance_2d(node_id, float('inf'))
        if math.isfinite(d_2d):
            return d_2d <= tol_m
        try:
            dist_on_edge = float(self.loc_status.get('distance_on_edge_m', 0.0))
        except (TypeError, ValueError):
            dist_on_edge = 0.0
        return self.loc_status.get('current_node') == node_id and dist_on_edge <= tol_m

    def _update_nav_guidance(self):
        """Calcula hint de bifurcação e fator de velocidade para a etapa ativa."""
        current_node = self.loc_status.get('current_node')
        next_node = self.loc_status.get('next_node')
        remaining_m = float(self.loc_status.get('remaining_m', 0.0))

        # Replaneja caso o robô tenha lido um nó fora da rota prevista
        if (
            current_node
            and current_node in self.nodes_by_id
            and self.stage_target
            and current_node not in self.planned_path
        ):
            total_dist, node_path, edge_path = self._dijkstra(
                current_node, self.stage_target, robot_yaw=self.loc_status.get('yaw')
            )
            if node_path:
                self.planned_path = node_path
                self.planned_edges = edge_path
                self.dist_to_target_m = total_dist

        desired_hint = 'CENTER'
        dist_to_target = 0.0

        if current_node and current_node in self.planned_path:
            idx = self.planned_path.index(current_node)
            if idx < len(self.planned_edges):
                curr_edge = self.planned_edges[idx]
                edge_dist = max(0.0, float(curr_edge.get('distance_m', 0.0)))
                if next_node == curr_edge.get('to'):
                    rem_on_edge = max(0.0, min(edge_dist, remaining_m))
                    dist_on_edge = max(0.0, edge_dist - rem_on_edge)
                else:
                    rem_on_edge = edge_dist
                    dist_on_edge = 0.0

                if (
                    dist_on_edge >= 0.15
                    and not self.obstacle_detected
                    and not self._is_estop_active()
                ):
                    self._check_and_trigger_uturn(
                        curr_edge, angle_threshold=2.25, cooldown_s=5.0
                    )

                tail_dist = sum(
                    max(0.0, float(e.get('distance_m', 0.0)))
                    for e in self.planned_edges[idx + 1:]
                )
                dist_to_target = rem_on_edge + tail_dist

                curr_node_obj = self.nodes_by_id.get(current_node) or {}
                curr_is_junction = (
                    str(curr_node_obj.get('role', '')).lower() == 'junction'
                    or len(self.adjacency.get(current_node, [])) >= 2
                )
                edge_hint = str(curr_edge.get('branch_hint', 'CENTER')).strip().upper()
                branch_window_m = float(curr_edge.get('branch_window_m', 0.0))
                if idx > 0 and curr_is_junction:
                    edge_hint = self._edge_turn_hint_or_explicit(
                        self.planned_edges[idx - 1],
                        curr_edge,
                        curr_node_obj,
                        self.nodes_by_id.get(str(curr_edge.get('to', '')).strip()),
                    )
                hold_post_junction = False
                if edge_hint in ('LEFT', 'RIGHT'):
                    if curr_is_junction:
                        if (
                            idx > 0
                            and current_node not in self._triggered_turn_nodes
                            and not self.obstacle_detected
                            and not self._is_estop_active()
                        ):
                            d_curr_2d = self._node_distance_2d(current_node, dist_on_edge)
                            if d_curr_2d <= 0.35:
                                self._publish_turn_90_maneuver(current_node, edge_hint, curr_edge)

                        post_junction_window_m = max(branch_window_m, 1.20) if branch_window_m > 0.0 else 1.20
                        cleared_post_junction = False
                        if current_node in self._triggered_turn_nodes:
                            _, turn_delta = self._compute_junction_turn_delta(current_node, curr_edge)
                            aligned = (turn_delta is not None and abs(turn_delta) < 0.45)
                            if aligned or dist_on_edge > 0.40:
                                cleared_post_junction = True
                        if not cleared_post_junction and dist_on_edge <= post_junction_window_m:
                            desired_hint = edge_hint
                            hold_post_junction = True
                    elif branch_window_m <= 0.0 or dist_on_edge <= branch_window_m:
                        desired_hint = edge_hint

                # Pré-ativação e gatilho métrico 2D antes de interseções intermediárias
                if idx + 1 < len(self.planned_edges):
                    upcoming_edge = self.planned_edges[idx + 1]
                    junction_id = self.planned_path[idx + 1]
                    upcoming_to_id = str(upcoming_edge.get('to', '')).strip()
                    upcoming_node_obj = self.nodes_by_id.get(junction_id) or {}
                    turn_hint = self._edge_turn_hint_or_explicit(
                        curr_edge,
                        upcoming_edge,
                        upcoming_node_obj,
                        self.nodes_by_id.get(upcoming_to_id),
                    )
                    d_2d = self._node_distance_2d(junction_id, rem_on_edge)
                    if turn_hint in ('LEFT', 'RIGHT'):
                        if (
                            d_2d <= 0.35
                            and junction_id not in self._triggered_turn_nodes
                            and not self.obstacle_detected
                            and not self._is_estop_active()
                        ):
                            self._publish_turn_90_maneuver(junction_id, turn_hint, upcoming_edge)

                        cleared_upcoming = False
                        if junction_id in self._triggered_turn_nodes:
                            _, turn_delta = self._compute_junction_turn_delta(junction_id, upcoming_edge)
                            if turn_delta is not None and abs(turn_delta) < 0.45:
                                cleared_upcoming = True
                        if d_2d <= 1.10 and not cleared_upcoming:
                            desired_hint = turn_hint
                        elif cleared_upcoming and not hold_post_junction:
                            desired_hint = 'CENTER'
                    elif d_2d <= 1.10 and not hold_post_junction:
                        desired_hint = 'CENTER'
            else:
                dist_to_target = (
                    self._node_distance_2d(self.stage_target, max(0.0, remaining_m))
                    if self.stage_target
                    else max(0.0, remaining_m)
                )
        else:
            dist_to_target = max(0.0, remaining_m)

        self.dist_to_target_m = dist_to_target
        self._publish_branch_hint(desired_hint)

        speed_scale = (
            self.approach_speed_scale
            if dist_to_target < self.approach_slowdown_m
            else 1.0
        )
        self._publish_speed_scale(speed_scale)

    # ------------------------------------------------------------------
    # Loop periódico da FSM (5 Hz)
    # ------------------------------------------------------------------

    def _tick(self):
        now = time.monotonic()
        dt = max(0.0, min(1.0, now - self._last_tick_mono))
        self._last_tick_mono = now

        # 1. Supervisão prioritária de E-Stop
        if self._is_estop_active():
            if self.state not in ('IDLE', 'COMPLETED', 'ABORTED_ESTOP'):
                self.get_logger().warn('E-Stop detectado durante missão! Abortando para ABORTED_ESTOP.')
                self.state = 'ABORTED_ESTOP'
                self.active_mission = None
                self.pre_obstacle_state = None
                self.pre_pause_state = None
                self.manual_paused = False
                self.planned_path = []
                self.planned_edges = []
                self.stage_target = None
                self.wait_remaining_s = 0.0
                self._send_agv_command('STOP', force=True)
                self._publish_branch_hint('CENTER', force=True)
                self._publish_speed_scale(1.0, force=True)
            self.publish_mission_status()
            return

        if self.state == 'ABORTED_ESTOP':
            self.publish_mission_status()
            return

        # 2. Pausa manual tem prioridade sobre navegação e espera
        if self.state == 'PAUSED_MANUAL' or self.manual_paused:
            if self.line_follower_state == 'EM_MOVIMENTO':
                self._send_agv_command('STOP', force=True)
            self.publish_mission_status()
            return

        # 3. Inicia próxima missão se IDLE/COMPLETED e houver fila
        if (
            self.state in ('IDLE', 'COMPLETED')
            and self.mission_queue
            and not self._is_estop_active()
            and not self.manual_paused
        ):
            self._try_start_next_mission()

        # 4. Retomada automática após obstáculo
        elif self.state == 'PAUSED_OBSTACLE':
            if not self.obstacle_detected and not self._is_estop_active():
                self.state = self.pre_obstacle_state or 'NAV_TO_PICKUP'
                self.pre_obstacle_state = None
                self.get_logger().info(f'Obstáculo removido! Retomando {self.state}.')
                if not self.manual_paused:
                    self._send_agv_command('START', force=True)

        # 5. Navegação ativa
        elif self.state in NAV_STATES:
            if self.manual_paused:
                pass
            elif self.obstacle_detected:
                self.pre_obstacle_state = self.state
                self.state = 'PAUSED_OBSTACLE'
                self._send_agv_command('STOP', force=True)
                self.get_logger().info(
                    f'Obstáculo detectado durante {self.pre_obstacle_state}; entrando em PAUSED_OBSTACLE.'
                )
            else:
                localized = bool(self.loc_status.get('localized', False))
                arrived = False
                if localized and self.stage_target:
                    arrived = self._is_physically_at_node(self.stage_target, tol_m=0.32)

                if arrived:
                    if self.state == 'NAV_TO_PICKUP':
                        self._enter_waiting('AT_PICKUP_WAITING')
                    elif self.state == 'NAV_TO_DROPOFF':
                        self._enter_waiting('AT_DROPOFF_WAITING')
                    elif self.state == 'RETURNING_BASE':
                        self._enter_completed()
                else:
                    self._update_nav_guidance()
                    if self.line_follower_state != 'EM_MOVIMENTO':
                        self._send_agv_command('START')

        # 6. Espera em estação (manual ou temporizada)
        elif self.state in WAIT_STATES:
            if not self.manual_paused and self.wait_mode == 'timer':
                self.wait_remaining_s = max(0.0, self.wait_remaining_s - dt)
                if self.wait_remaining_s <= 0.0:
                    self.get_logger().info(f'Dwell timer concluído em {self.state}; avançando.')
                    self._advance_from_waiting()

        # Publica status da missão a 5 Hz
        self.publish_mission_status()

    def publish_mission_status(self):
        """Publica o estado completo da missão em /agv/mission_status."""
        msg = String()
        msg.data = json.dumps({
            'state': self.state,
            'paused': self.manual_paused,
            'manual_paused': self.manual_paused,
            'active_mission': self.active_mission,
            'queue': list(self.mission_queue),
            'queue_length': len(self.mission_queue),
            'planned_path': self.planned_path,
            'current_target': self.stage_target,
            'stage_target': self.stage_target,
            'remaining_to_target_m': round(self.dist_to_target_m, 2),
            'active_branch_hint': self.active_branch_hint,
            'speed_scale': round(self.current_speed_scale, 2),
            'wait_mode': self.wait_mode,
            'wait_remaining_s': round(max(0.0, self.wait_remaining_s), 1),
            'error': self.last_error,
            'last_error': self.last_error,
        })
        self.mission_status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
