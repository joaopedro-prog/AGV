#!/usr/bin/env python3
"""
Nó de Localização Híbrida (ArUco + Odometria) e Auto-Mapeamento Topológico do AGV.

Responsabilidades:
1. Carrega e gerencia mapas topológicos YAML (nodes + edges) em maps_dir.
2. Realiza snap imediato (confiança 1.0) ao detectar uma tag ArUco pertencente ao mapa.
3. Integra incrementos euclidianos de /odom entre nós, interpolando (x, y, yaw)
   para movimentação contínua no Dashboard Web HMI.
4. Suporta modo Auto-Mapeamento (learn_start / learn_stop) medindo distâncias reais
   percorridas por /odom entre tags ArUco e salvando o mapa YAML resultante.
5. Publica /agv/localization_status (10 Hz) e /agv/map_data (1 Hz + sob demanda).
"""

import json
import math
import os
import re
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


VALID_BRANCH_HINTS = ('CENTER', 'LEFT', 'RIGHT')


def _normalize_angle(angle: float) -> float:
    """Normaliza ângulo em radianos para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _safe_float(value, default: float = 0.0) -> float:
    """Converte valor para float finito, retornando default caso contrário."""
    if value is None:
        return default
    try:
        parsed = float(value)
        return parsed if math.isfinite(parsed) else default
    except (TypeError, ValueError):
        return default


def _export_nodes(nodes) -> list:
    """Copia lista de nós garantindo o campo float tag_yaw_ref (default 0.0)."""
    exported = []
    for node in (nodes or []):
        if not isinstance(node, dict):
            continue
        item = dict(node)
        item['tag_yaw_ref'] = _safe_float(item.get('tag_yaw_ref'), 0.0)
        exported.append(item)
    return exported


def _polyline_length(pts) -> float:
    """Calcula o comprimento total de uma lista de pontos [[x, y], ...]."""
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    return total


def _unit_vector(dx: float, dy: float):
    """Retorna vetor unitário (ux, uy) ou (None, None) se nulo."""
    mag = math.hypot(dx, dy)
    if mag <= 1e-6:
        return None, None
    return dx / mag, dy / mag


def _edge_initial_tangent(edge: dict, nodes_by_id: dict):
    """Retorna vetor unitário tangente inicial da aresta."""
    wps = _normalize_waypoints(edge.get('waypoints')) if edge else []
    for i in range(len(wps) - 1):
        ux, uy = _unit_vector(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
        if ux is not None:
            return ux, uy
    u_node = nodes_by_id.get(str(edge.get('from', '')).strip()) if edge else None
    v_node = nodes_by_id.get(str(edge.get('to', '')).strip()) if edge else None
    if u_node and v_node:
        return _unit_vector(
            float(v_node.get('x', 0.0)) - float(u_node.get('x', 0.0)),
            float(v_node.get('y', 0.0)) - float(u_node.get('y', 0.0)),
        )
    return None, None


def _edge_final_tangent(edge: dict, nodes_by_id: dict):
    """Retorna vetor unitário tangente final da aresta."""
    wps = _normalize_waypoints(edge.get('waypoints')) if edge else []
    for i in range(len(wps) - 2, -1, -1):
        ux, uy = _unit_vector(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
        if ux is not None:
            return ux, uy
    u_node = nodes_by_id.get(str(edge.get('from', '')).strip()) if edge else None
    v_node = nodes_by_id.get(str(edge.get('to', '')).strip()) if edge else None
    if u_node and v_node:
        return _unit_vector(
            float(v_node.get('x', 0.0)) - float(u_node.get('x', 0.0)),
            float(v_node.get('y', 0.0)) - float(u_node.get('y', 0.0)),
        )
    return None, None


def _classify_turn_cross(v_in, v_out) -> str:
    """Classifica direção de saída em interseção usando produto vetorial 2D."""
    if v_in[0] is None or v_out[0] is None:
        return 'CENTER'
    cross = v_in[0] * v_out[1] - v_in[1] * v_out[0]
    if cross > 0.25:
        return 'LEFT'
    if cross < -0.25:
        return 'RIGHT'
    return 'CENTER'


def _normalize_waypoints(raw_wps):
    """Converte uma sequência de pontos em lista [[x, y], ...] de floats finitos."""
    if not isinstance(raw_wps, (list, tuple)):
        return []
    pts = []
    for pt in raw_wps:
        if isinstance(pt, (list, tuple)) and len(pt) >= 2:
            try:
                px = float(pt[0])
                py = float(pt[1])
                if math.isfinite(px) and math.isfinite(py):
                    pts.append([px, py])
            except (TypeError, ValueError):
                continue
    return pts


def _point_line_distance(pt, start, end) -> float:
    """Distância perpendicular de um ponto ao segmento [start, end]."""
    x0, y0 = pt
    x1, y1 = start
    x2, y2 = end
    dx = x2 - x1
    dy = y2 - y1
    denom = math.hypot(dx, dy)
    if denom <= 1e-9:
        return math.hypot(x0 - x1, y0 - y1)
    return abs(dy * x0 - dx * y0 + x2 * y1 - y2 * x1) / denom


def _rdp_simplify(points, epsilon: float = 0.06):
    """Simplificação Ramer-Douglas-Peucker preservando curvas e extremidades."""
    if len(points) <= 2:
        return list(points)
    max_dist = -1.0
    max_idx = 0
    start = points[0]
    end = points[-1]
    for idx in range(1, len(points) - 1):
        d = _point_line_distance(points[idx], start, end)
        if d > max_dist:
            max_dist = d
            max_idx = idx
    if max_dist > epsilon:
        left = _rdp_simplify(points[:max_idx + 1], epsilon)
        right = _rdp_simplify(points[max_idx:], epsilon)
        return left[:-1] + right
    return [start, end]


def _simplify_waypoints(points, epsilon: float = 0.06):
    """Simplifica polyline de odometria e remove duplicatas consecutivas."""
    pts = _normalize_waypoints(points)
    if len(pts) <= 2:
        return [[round(p[0], 2), round(p[1], 2)] for p in pts]
    simplified = _rdp_simplify(pts, epsilon=epsilon)
    cleaned = []
    for p in simplified:
        rp = [round(p[0], 2), round(p[1], 2)]
        if not cleaned or math.hypot(rp[0] - cleaned[-1][0], rp[1] - cleaned[-1][1]) >= 0.02:
            cleaned.append(rp)
    end_pt = [round(pts[-1][0], 2), round(pts[-1][1], 2)]
    if len(cleaned) == 1:
        cleaned.append(end_pt)
    elif cleaned:
        cleaned[-1] = end_pt
    return cleaned


def _sanitize_map_name(raw_name: str) -> str:
    """Normaliza nome de mapa impedindo caracteres inválidos ou path traversal."""
    base = str(raw_name or '').strip()
    for ext in ('.yaml', '.yml'):
        if base.lower().endswith(ext):
            base = base[:-len(ext)]
    cleaned = re.sub(r'[^a-zA-Z0-9_-]+', '_', base).strip('_')
    return cleaned or 'pista_real'


def _default_maps_dir() -> str:
    """Resolve o diretório padrão de mapas do pacote agv_brain."""
    try:
        share_dir = get_package_share_directory('agv_brain')
        candidate = os.path.join(share_dir, 'config', 'maps')
        if os.path.isdir(candidate):
            return candidate
    except Exception:
        pass
    local_candidate = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'config', 'maps')
    )
    return local_candidate


class AgvLocalizerNode(Node):
    def __init__(self):
        super().__init__('agv_localizer')

        default_dir = _default_maps_dir()
        self.declare_parameter('map_name', 'armazem_logistico')
        self.declare_parameter('maps_dir', default_dir)

        param_maps_dir = str(self.get_parameter('maps_dir').value).strip()
        self.maps_dir = param_maps_dir if param_maps_dir else default_dir
        os.makedirs(self.maps_dir, exist_ok=True)

        initial_map = _sanitize_map_name(str(self.get_parameter('map_name').value))

        # Estado do mapa ativo
        self.map_name = initial_map
        self.map_description = ''
        self.map_aruco_dict = 'DICT_4X4_50'
        self.map_floorplan = None
        self.approach_slowdown_m = 0.55
        self.approach_speed_scale = 0.45
        self.nodes = []
        self.edges = []
        self.nodes_by_id = {}
        self.node_by_aruco = {}
        self.outgoing_edges = {}
        self.edge_lookup = {}

        # Estado de localização híbrida
        self.branch_hint = 'CENTER'
        self.localized = False
        self.current_node = None
        self.next_node = None
        self.distance_on_edge_m = 0.0
        self.edge_progress = 0.0
        self.remaining_m = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_marker_id = None
        self.confidence = 0.0
        self.has_map_odom_tf = False
        self.tf_tx = 0.0
        self.tf_ty = 0.0
        self.tf_dtheta = 0.0
        self.off_track_m = 0.0
        self.bi_edges = []
        self.bi_outgoing_edges = {}
        self.bi_edge_lookup = {}

        # Rastreamento de odometria
        self._last_odom_xy = None
        self._last_odom_yaw = None
        self._last_wp_odom_yaw = None

        # Estado de auto-mapeamento
        self.learning_active = False
        self.learn_map_name = 'pista_real'
        self.learn_description = ''
        self.learned_nodes = []
        self.learned_edges = []
        self.learned_by_aruco = {}
        self.learn_last_node_id = None
        self.learn_odom_dist = 0.0
        self.learn_edge_dist = 0.0
        self.learned_total_dist = 0.0
        self.learn_origin_odom = None
        self.learn_origin_yaw = 0.0
        self.learn_current_waypoints = []
        self.learn_wp_dist = 0.0
        self._learn_intersection_seq = 0
        self._loc_tick_count = 0

        # Publishers
        self.loc_status_pub = self.create_publisher(String, '/agv/localization_status', 10)
        self.map_data_pub = self.create_publisher(String, '/agv/map_data', 10)

        # Subscribers
        self.marker_sub = self.create_subscription(
            String, '/agv/marker_detected', self.marker_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.branch_hint_sub = self.create_subscription(
            String, '/agv/branch_hint', self.branch_hint_callback, 10
        )
        self.loc_cmd_sub = self.create_subscription(
            String, '/agv/localization_command', self.localization_command_callback, 10
        )
        self.map_cmd_sub = self.create_subscription(
            String, '/agv/map_command', self.map_command_callback, 10
        )

        # Carrega mapa inicial (se não existir, faz fallback ao primeiro disponível)
        if not self._load_map(initial_map):
            avail = self._list_available_maps()
            if avail:
                self._load_map(avail[0])

        # Timers periódicos
        self.loc_timer = self.create_timer(0.1, self._loc_timer_callback)  # 10 Hz (+ 5 Hz map_data em calibração)
        self.map_timer = self.create_timer(1.0, self._map_timer_callback)  # 1 Hz fora de calibração

        self.get_logger().info(
            f'AgvLocalizerNode iniciado | maps_dir={self.maps_dir} | mapa={self.map_name} '
            f'({len(self.nodes)} nós, {len(self.edges)} arestas)'
        )
        self.publish_map_data()

    def _list_available_maps(self):
        """Lista os mapas YAML disponíveis em maps_dir."""
        if not os.path.isdir(self.maps_dir):
            return []
        names = []
        for entry in sorted(os.listdir(self.maps_dir)):
            if entry.lower().endswith(('.yaml', '.yml')):
                names.append(os.path.splitext(entry)[0])
        return names

    def _reset_localization_state(self):
        """Reinicia o estado de localização ao trocar de mapa."""
        self.localized = False
        self.current_node = None
        self.next_node = None
        self.distance_on_edge_m = 0.0
        self.edge_progress = 0.0
        self.remaining_m = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.confidence = 0.0
        self.has_map_odom_tf = False
        self.tf_tx = 0.0
        self.tf_ty = 0.0
        self.tf_dtheta = 0.0
        self.off_track_m = 0.0

    def _apply_map_dict(self, data: dict, fallback_name: str):
        """Indexa nós, arestas e metadados de um dicionário de mapa."""
        self.map_name = _sanitize_map_name(data.get('name') or fallback_name)
        self.map_description = str(data.get('description') or '')
        self.map_aruco_dict = str(data.get('aruco_dict') or 'DICT_4X4_50')
        raw_floorplan = data.get('floorplan')
        self.map_floorplan = dict(raw_floorplan) if isinstance(raw_floorplan, dict) else None
        self.approach_slowdown_m = float(data.get('approach_slowdown_m', 0.55))
        self.approach_speed_scale = float(data.get('approach_speed_scale', 0.45))
        self.nodes = [dict(n) for n in (data.get('nodes') or []) if isinstance(n, dict)]
        self.edges = []
        for raw_edge in (data.get('edges') or []):
            if not isinstance(raw_edge, dict):
                continue
            edge = dict(raw_edge)
            if 'waypoints' in edge:
                wps = _normalize_waypoints(edge.get('waypoints'))
                if wps:
                    edge['waypoints'] = wps
                else:
                    edge.pop('waypoints', None)
            self.edges.append(edge)

        self.nodes_by_id = {}
        self.node_by_aruco = {}
        for node in self.nodes:
            nid = str(node.get('id', '')).strip()
            if not nid:
                continue
            self.nodes_by_id[nid] = node
            aruco_val = node.get('aruco_id')
            if aruco_val is not None and str(aruco_val).strip().lower() not in ('', 'none', 'null'):
                try:
                    self.node_by_aruco[int(aruco_val)] = node
                except (TypeError, ValueError):
                    pass

        self.outgoing_edges = {}
        self.edge_lookup = {}
        self.bi_edges = []
        self.bi_outgoing_edges = {}
        self.bi_edge_lookup = {}
        for edge in self.edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            if not u or not v:
                continue
            self.outgoing_edges.setdefault(u, []).append(edge)
            self.edge_lookup[(u, v)] = edge
            self.bi_edges.append(edge)
            self.bi_outgoing_edges.setdefault(u, []).append(edge)
            self.bi_edge_lookup[(u, v)] = edge

        for edge in self.edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            if not u or not v or (v, u) in self.bi_edge_lookup:
                continue
            wps = _normalize_waypoints(edge.get('waypoints'))
            rev_edge = {
                'from': v,
                'to': u,
                'distance_m': edge.get('distance_m', 1.0),
                'branch_hint': 'CENTER',
                'branch_window_m': 0.0,
                'reversed': True,
            }
            if wps:
                rev_edge['waypoints'] = list(reversed(wps))
            self.bi_edges.append(rev_edge)
            self.bi_outgoing_edges.setdefault(v, []).append(rev_edge)
            self.bi_edge_lookup[(v, u)] = rev_edge

        for node in self.nodes:
            nid = str(node.get('id', '')).strip()
            raw_yaw = node.get('yaw')
            parsed_yaw = None
            if raw_yaw is not None:
                try:
                    val = float(raw_yaw)
                    if math.isfinite(val):
                        parsed_yaw = _normalize_angle(val)
                except (TypeError, ValueError):
                    pass
            if parsed_yaw is None and nid:
                out_edges = self.outgoing_edges.get(nid, [])
                if out_edges:
                    ux, uy = _edge_initial_tangent(out_edges[0], self.nodes_by_id)
                    if ux is not None:
                        parsed_yaw = round(_normalize_angle(math.atan2(uy, ux)), 4)
            node['yaw'] = float(parsed_yaw if parsed_yaw is not None else 0.0)
            node['tag_yaw_ref'] = _safe_float(node.get('tag_yaw_ref'), 0.0)

        self._reset_localization_state()

    def _load_map(self, map_name: str) -> bool:
        """Carrega um mapa YAML de maps_dir usando yaml.safe_load."""
        safe_name = _sanitize_map_name(map_name)
        path = os.path.join(self.maps_dir, f'{safe_name}.yaml')
        if not os.path.isfile(path):
            alt_path = os.path.join(self.maps_dir, f'{safe_name}.yml')
            if os.path.isfile(alt_path):
                path = alt_path
            else:
                self.get_logger().warn(f'Mapa não encontrado: {path}')
                return False

        try:
            with open(path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f) or {}
            if not isinstance(data, dict):
                raise ValueError('Conteúdo YAML deve ser um mapeamento')
            self._apply_map_dict(data, safe_name)
            return True
        except Exception as exc:
            self.get_logger().error(f'Falha ao carregar mapa {path}: {exc}')
            return False

    def _save_map_yaml(self, map_dict: dict, map_name: str) -> bool:
        """Salva um mapa em YAML via yaml.safe_dump em maps_dir."""
        safe_name = _sanitize_map_name(map_name)
        os.makedirs(self.maps_dir, exist_ok=True)
        path = os.path.join(self.maps_dir, f'{safe_name}.yaml')
        payload = {
            'name': safe_name,
            'description': str(map_dict.get('description', '')),
            'aruco_dict': str(map_dict.get('aruco_dict', 'DICT_4X4_50')),
            'approach_slowdown_m': float(map_dict.get('approach_slowdown_m', 0.55)),
            'approach_speed_scale': float(map_dict.get('approach_speed_scale', 0.45)),
            'nodes': _export_nodes(map_dict.get('nodes')),
            'edges': list(map_dict.get('edges') or []),
        }
        if isinstance(map_dict.get('floorplan'), dict):
            payload['floorplan'] = map_dict['floorplan']
        try:
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(payload, f, sort_keys=False, allow_unicode=True)
            self.get_logger().info(f'Mapa salvo em {path}')
            return True
        except Exception as exc:
            self.get_logger().error(f'Falha ao salvar mapa {path}: {exc}')
            return False

    def _edge_alignment_key(self, edge: dict):
        """Chave de ordenação por alinhamento da tangente inicial da aresta com self.yaw."""
        ux, uy = _edge_initial_tangent(edge, self.nodes_by_id)
        if ux is not None:
            edge_yaw = math.atan2(uy, ux)
            ang_err = round(abs(_normalize_angle(edge_yaw - self.yaw)), 3)
        else:
            ang_err = math.pi
        is_reversed = 1 if edge.get('reversed') else 0
        is_non_center = 0 if str(edge.get('branch_hint', 'CENTER')).strip().upper() == 'CENTER' else 1
        return (ang_err, is_reversed, is_non_center)

    def _choose_next_edge(self, from_node_id: str, exclude_to: str = None):
        """Escolhe a aresta de saída compatível com branch_hint e alinhada a self.yaw."""
        edges = self.bi_outgoing_edges.get(from_node_id, [])
        if not edges:
            return None

        in_edge = self.bi_edge_lookup.get((exclude_to, from_node_id)) if exclude_to else None
        if exclude_to and len(edges) > 1:
            filtered = [e for e in edges if str(e.get('to', '')).strip() != exclude_to]
            if filtered:
                edges = filtered

        if len(edges) == 1:
            return edges[0]

        if self.branch_hint in ('LEFT', 'RIGHT'):
            if in_edge is not None:
                v_in = _edge_final_tangent(in_edge, self.nodes_by_id)
                if v_in[0] is not None:
                    dyn_matching = []
                    for edge in edges:
                        v_out = _edge_initial_tangent(edge, self.nodes_by_id)
                        if v_out[0] is not None and _classify_turn_cross(v_in, v_out) == self.branch_hint:
                            dyn_matching.append(edge)
                    if dyn_matching:
                        return min(dyn_matching, key=self._edge_alignment_key)

            matching = [
                edge for edge in edges
                if str(edge.get('branch_hint', 'CENTER')).strip().upper() == self.branch_hint
            ]
            if matching:
                return min(matching, key=self._edge_alignment_key)

        return min(edges, key=self._edge_alignment_key)

    def _update_map_odom_tf(self):
        """Calcula transformada rígida 2D map <- odom a partir da pose atual e última odometria."""
        if self._last_odom_xy is None or self._last_odom_yaw is None:
            return
        ox, oy = self._last_odom_xy
        oyaw = self._last_odom_yaw
        dtheta = _normalize_angle(self.yaw - oyaw)
        c, s = math.cos(dtheta), math.sin(dtheta)
        self.tf_dtheta = dtheta
        self.tf_tx = self.x - (ox * c - oy * s)
        self.tf_ty = self.y - (ox * s + oy * c)
        self.has_map_odom_tf = True

    def _edge_polyline(self, edge: dict):
        """Retorna sequência de pontos [[x, y], ...] da aresta orientada."""
        pts = _normalize_waypoints(edge.get('waypoints'))
        if len(pts) >= 2:
            return pts
        u_node = self.nodes_by_id.get(str(edge.get('from', '')).strip())
        v_node = self.nodes_by_id.get(str(edge.get('to', '')).strip())
        if u_node and v_node:
            return [
                [float(u_node.get('x', 0.0)), float(u_node.get('y', 0.0))],
                [float(v_node.get('x', 0.0)), float(v_node.get('y', 0.0))],
            ]
        return []

    def _project_pose_onto_map(self):
        """Projeta (self.x, self.y, self.yaw) nas arestas diretas e reversas do mapa."""
        if not self.localized or not self.bi_edges:
            return

        prev_u = self.current_node
        prev_v = self.next_node
        best = None

        for edge in self.bi_edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            pts = self._edge_polyline(edge)
            if len(pts) < 2:
                continue

            total_len = _polyline_length(pts)
            if total_len <= 1e-6:
                continue

            best_seg = None
            acc_len = 0.0
            for i in range(len(pts) - 1):
                ax, ay = pts[i]
                bx, by = pts[i + 1]
                dx = bx - ax
                dy = by - ay
                seg_len = math.hypot(dx, dy)
                if seg_len <= 1e-6:
                    continue
                seg_len_sq = seg_len * seg_len
                local_t = max(0.0, min(1.0, ((self.x - ax) * dx + (self.y - ay) * dy) / seg_len_sq))
                px = ax + local_t * dx
                py = ay + local_t * dy
                d_perp = math.hypot(self.x - px, self.y - py)
                t_edge = max(0.0, min(1.0, (acc_len + local_t * seg_len) / total_len))
                seg_yaw = math.atan2(dy, dx)
                ang_err = abs(_normalize_angle(seg_yaw - self.yaw))
                cand_seg = (d_perp, ang_err, t_edge)
                if best_seg is None or (d_perp, ang_err) < (best_seg[0], best_seg[1]):
                    best_seg = cand_seg
                acc_len += seg_len

            if best_seg is None:
                continue

            d_perp, ang_err, t_edge = best_seg
            score = d_perp + 0.15 * ang_err
            if d_perp <= 0.35:
                if u == prev_u and v == prev_v:
                    score -= 0.08
                elif u == prev_v or u == prev_u:
                    score -= 0.04

            edge_dist = max(0.01, _safe_float(edge.get('distance_m'), total_len))
            if best is None or score < best[0]:
                best = (score, d_perp, t_edge, edge_dist, edge)

        if best is None:
            return

        _, best_d_perp, best_t, best_edge_dist, best_edge = best
        self.off_track_m = round(best_d_perp, 3)
        self.current_node = str(best_edge['from']).strip()
        self.next_node = str(best_edge['to']).strip()
        self.edge_progress = best_t
        self.distance_on_edge_m = best_t * best_edge_dist
        self.remaining_m = max(0.0, (1.0 - best_t) * best_edge_dist)
        self.confidence = max(
            0.3,
            round(max(0.0, 1.0 - 0.25 * best_t - min(0.45, best_d_perp * 0.5)), 3),
        )

        if self.next_node:
            nxt = self.nodes_by_id.get(self.next_node)
            if nxt is not None and nxt.get('aruco_id') is None:
                dist_to_next = math.hypot(
                    self.x - float(nxt.get('x', 0.0)),
                    self.y - float(nxt.get('y', 0.0)),
                )
                if dist_to_next <= 0.28:
                    came_from = self.current_node
                    self.current_node = self.next_node
                    out_edge = self._choose_next_edge(self.current_node, exclude_to=came_from)
                    if out_edge:
                        self.next_node = str(out_edge['to']).strip()
                        out_dist = max(0.01, _safe_float(out_edge.get('distance_m'), 0.0))
                        self.edge_progress = 0.0
                        self.distance_on_edge_m = 0.0
                        self.remaining_m = max(0.0, out_dist)
                    else:
                        self.next_node = None
                        self.edge_progress = 0.0
                        self.distance_on_edge_m = 0.0
                        self.remaining_m = 0.0

    def _update_pose_interpolation(self, update_yaw: bool = True):
        """Interpola (x, y, yaw) por comprimento de arco na polyline da aresta ou linearmente."""
        if not self.localized or not self.current_node:
            return
        curr = self.nodes_by_id.get(self.current_node)
        if not curr:
            return

        x1 = float(curr.get('x', 0.0))
        y1 = float(curr.get('y', 0.0))
        nxt = self.nodes_by_id.get(self.next_node) if self.next_node else None
        if not nxt:
            self.x = x1
            self.y = y1
            return

        t = max(0.0, min(1.0, self.edge_progress))
        edge = self.bi_edge_lookup.get((self.current_node, self.next_node))
        pts = _normalize_waypoints(edge.get('waypoints')) if edge else []

        if len(pts) >= 2:
            segments = []
            total_len = 0.0
            for i in range(len(pts) - 1):
                dx = pts[i + 1][0] - pts[i][0]
                dy = pts[i + 1][1] - pts[i][1]
                seg_len = math.hypot(dx, dy)
                if seg_len > 1e-6:
                    segments.append((pts[i][0], pts[i][1], dx, dy, seg_len))
                    total_len += seg_len

            if segments and total_len > 1e-6:
                target_s = t * total_len
                acc = 0.0
                for idx, (ax, ay, dx, dy, seg_len) in enumerate(segments):
                    if acc + seg_len >= target_s or idx == len(segments) - 1:
                        local_t = max(0.0, min(1.0, (target_s - acc) / seg_len))
                        self.x = ax + local_t * dx
                        self.y = ay + local_t * dy
                        if update_yaw and t > 1e-6:
                            self.yaw = math.atan2(dy, dx)
                        return
                    acc += seg_len

        x2 = float(nxt.get('x', x1))
        y2 = float(nxt.get('y', y1))
        self.x = x1 + t * (x2 - x1)
        self.y = y1 + t * (y2 - y1)
        dx = x2 - x1
        dy = y2 - y1
        if update_yaw and t > 1e-6 and (abs(dx) > 1e-6 or abs(dy) > 1e-6):
            self.yaw = math.atan2(dy, dx)

    def _snap_to_node(self, node_id: str, marker_id=None, tag_yaw_cam=None, preserve_yaw=None):
        """Faz snap imediato da localização para um nó do mapa ativo."""
        node = self.nodes_by_id.get(node_id)
        if not node:
            self.get_logger().warn(f'Nó "{node_id}" não existe no mapa "{self.map_name}".')
            return False

        was_localized = self.localized
        self.localized = True
        self.current_node = node_id
        self.distance_on_edge_m = 0.0
        self.edge_progress = 0.0
        self.confidence = 1.0

        if marker_id is not None:
            self.last_marker_id = int(marker_id)
        elif node.get('aruco_id') is not None:
            self.last_marker_id = int(node['aruco_id'])

        should_preserve = (
            preserve_yaw if preserve_yaw is not None
            else (marker_id is None and tag_yaw_cam is None and node.get('aruco_id') is None and was_localized)
        )
        if should_preserve:
            self.yaw = _normalize_angle(self.yaw)
        else:
            tag_yaw_map = _safe_float(node.get('yaw'), 0.0)
            if tag_yaw_cam is not None:
                tag_yaw_ref = _safe_float(node.get('tag_yaw_ref'), 0.0)
                self.yaw = _normalize_angle(tag_yaw_map + (tag_yaw_ref - float(tag_yaw_cam)))
            else:
                self.yaw = _normalize_angle(tag_yaw_map)

        edge = self._choose_next_edge(node_id)
        if edge:
            self.next_node = str(edge['to'])
            self.remaining_m = max(0.0, float(edge.get('distance_m', 0.0)))
        else:
            self.next_node = None
            self.remaining_m = 0.0

        self._update_pose_interpolation(update_yaw=False)
        self.off_track_m = 0.0
        self._update_map_odom_tf()
        return True

    def _finalize_learned_edge_waypoints(self, end_x: float, end_y: float):
        """Fecha a polyline da aresta atual, simplifica via RDP e reinicia buffer."""
        end_pt = [round(float(end_x), 2), round(float(end_y), 2)]
        raw_pts = list(self.learn_current_waypoints)
        if not raw_pts:
            start_node = next(
                (n for n in self.learned_nodes if n['id'] == self.learn_last_node_id),
                None,
            )
            if start_node is not None:
                raw_pts = [[round(float(start_node['x']), 2), round(float(start_node['y']), 2)]]
            else:
                raw_pts = [end_pt]
        if math.hypot(end_pt[0] - raw_pts[-1][0], end_pt[1] - raw_pts[-1][1]) >= 0.02:
            raw_pts.append(end_pt)
        else:
            raw_pts[-1] = end_pt

        waypoints = _simplify_waypoints(raw_pts, epsilon=0.06)
        self.learn_current_waypoints = [end_pt]
        self.learn_wp_dist = 0.0
        return waypoints

    def _recompute_learned_branch_hints(self):
        """Recalcula branch_hint (LEFT/RIGHT/CENTER) para saídas de interseções aprendidas."""
        learned_by_id = {n['id']: n for n in self.learned_nodes if 'id' in n}
        incoming = {}
        outgoing = {}
        for edge in self.learned_edges:
            u = str(edge.get('from', '')).strip()
            v = str(edge.get('to', '')).strip()
            if not u or not v:
                continue
            outgoing.setdefault(u, []).append(edge)
            incoming.setdefault(v, []).append(edge)

        for node in self.learned_nodes:
            nid = node.get('id')
            out_edges = outgoing.get(nid, [])
            if not out_edges:
                continue
            if node.get('role') != 'junction' and len(out_edges) < 2:
                continue
            in_edges = incoming.get(nid, [])
            if not in_edges:
                continue
            v_in = _edge_final_tangent(in_edges[0], learned_by_id)
            if v_in[0] is None:
                continue
            for out_e in out_edges:
                v_out = _edge_initial_tangent(out_e, learned_by_id)
                if v_out[0] is not None:
                    out_e['branch_hint'] = _classify_turn_cross(v_in, v_out)

    def _find_nearest_learned_node(
        self, rel_x: float, rel_y: float, max_dist_m: float, only_intersections: bool = False
    ):
        """Retorna o nó aprendido mais próximo dentro de < max_dist_m, ou None."""
        nearest = None
        best_dist = float('inf')
        for node in self.learned_nodes:
            if only_intersections and not str(node.get('id', '')).startswith('INT_'):
                continue
            nx = _safe_float(node.get('x'), 0.0)
            ny = _safe_float(node.get('y'), 0.0)
            dist = math.hypot(rel_x - nx, rel_y - ny)
            if dist < max_dist_m and dist < best_dist:
                best_dist = dist
                nearest = node
        return nearest

    def _reuse_existing_learned_node(
        self, existing: dict, oyaw: float, min_edge_dist: float = 0.45
    ):
        """Conecta a aresta atual a um nó já existente sem criar nó ou aresta duplicada."""
        target_id = existing['id']
        if target_id == self.learn_last_node_id:
            return existing

        if self.learn_last_node_id is not None and self.learn_edge_dist > min_edge_dist:
            ex = _safe_float(existing.get('x'), 0.0)
            ey = _safe_float(existing.get('y'), 0.0)
            already_linked = any(
                e.get('from') == self.learn_last_node_id and e.get('to') == target_id
                for e in self.learned_edges
            )
            edge_dist = max(0.10, round(self.learn_edge_dist, 2))
            waypoints = self._finalize_learned_edge_waypoints(ex, ey)
            if not already_linked:
                self.learned_edges.append({
                    'from': self.learn_last_node_id,
                    'to': target_id,
                    'distance_m': edge_dist,
                    'branch_hint': self.branch_hint,
                    'branch_window_m': 0.0,
                    'waypoints': waypoints,
                })
                self._recompute_learned_branch_hints()
            self.learn_last_node_id = target_id
            self.learn_odom_dist = 0.0
            self.learn_edge_dist = 0.0
            self._last_wp_odom_yaw = oyaw
        return existing

    def _create_virtual_intersection(
        self,
        rel_x: float,
        rel_y: float,
        oyaw: float,
        fusion_radius_m: float = 0.70,
        only_intersections: bool = False,
        min_edge_dist: float = 0.45,
    ):
        """Cria nó virtual INT_<n> (ou funde a nó existente no raio especificado)."""
        if fusion_radius_m > 0.0:
            existing = self._find_nearest_learned_node(
                rel_x, rel_y, fusion_radius_m, only_intersections=only_intersections
            )
            if existing is not None:
                return self._reuse_existing_learned_node(
                    existing, oyaw, min_edge_dist=min_edge_dist
                )

        self._learn_intersection_seq += 1
        idx = self._learn_intersection_seq
        existing_ids = {n['id'] for n in self.learned_nodes}
        node_id = f'INT_{idx}'
        while node_id in existing_ids:
            idx += 1
            node_id = f'INT_{idx}'
        self._learn_intersection_seq = idx

        rx = round(float(rel_x), 2)
        ry = round(float(rel_y), 2)
        nyaw = round(_normalize_angle(oyaw), 4)
        node_entry = {
            'id': node_id,
            'name': f'Intersecao {idx}',
            'role': 'junction',
            'aruco_id': None,
            'x': rx,
            'y': ry,
            'yaw': nyaw,
            'dwell_time_sec': 0.0,
        }
        self.learned_nodes.append(node_entry)

        if self.learn_last_node_id is not None:
            edge_dist = max(0.10, round(self.learn_edge_dist, 2))
            waypoints = self._finalize_learned_edge_waypoints(rx, ry)
            self.learned_edges.append({
                'from': self.learn_last_node_id,
                'to': node_id,
                'distance_m': edge_dist,
                'branch_hint': self.branch_hint,
                'branch_window_m': 0.0,
                'waypoints': waypoints,
            })
        else:
            self.learn_current_waypoints = [[round(float(rel_x), 3), round(float(rel_y), 3)]]
            self.learn_wp_dist = 0.0

        self.learn_last_node_id = node_id
        self.learn_odom_dist = 0.0
        self.learn_edge_dist = 0.0
        self._last_wp_odom_yaw = oyaw
        return node_entry

    def _is_near_current_edge_tail(self, vx: float, vy: float, tail_limit_m: float = 0.8) -> bool:
        """Verifica se (vx, vy) está na vizinhança dos últimos tail_limit_m da aresta atual."""
        pts = self.learn_current_waypoints
        if len(pts) < 2:
            return False
        # Exclui os pontos iniciais fora dos últimos 0.8m; se o vértice coincide com o
        # trecho recente atrás do robô (e não apenas o ponto atual), não re-dispara.
        acc = 0.0
        tail_pts = [pts[-1]]
        for i in range(len(pts) - 2, -1, -1):
            seg = math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
            acc += seg
            tail_pts.append(pts[i])
            if acc >= tail_limit_m:
                break
        # Ignora somente o ponto imediatamente atual (índice 0 de tail_pts) e verifica os anteriores
        for px, py in tail_pts[1:]:
            if math.hypot(vx - px, vy - py) < 0.25:
                return True
        return False

    def _detect_auto_intersection(self, rel_x: float, rel_y: float, oyaw: float):
        """Detecta cruzamento real com aresta já aprendida e cria ou funde interseção virtual."""
        if self.learn_last_node_id is None or self.learn_edge_dist <= 1.2 or not self.learned_edges:
            return

        for edge_idx, edge in enumerate(list(self.learned_edges)):
            wps = edge.get('waypoints') or []
            if len(wps) < 2:
                continue
            for vi in range(len(wps) - 1):
                ax, ay = float(wps[vi][0]), float(wps[vi][1])
                bx, by = float(wps[vi + 1][0]), float(wps[vi + 1][1])
                dx = bx - ax
                dy = by - ay
                seg_len_sq = dx * dx + dy * dy
                if seg_len_sq <= 1e-12:
                    continue

                t = max(0.0, min(1.0, ((rel_x - ax) * dx + (rel_y - ay) * dy) / seg_len_sq))
                cx = ax + t * dx
                cy = ay + t * dy
                if math.hypot(rel_x - cx, rel_y - cy) >= 0.35:
                    continue
                if self._is_near_current_edge_tail(cx, cy, tail_limit_m=0.8):
                    continue

                seg_yaw = math.atan2(dy, dx)
                ang_diff = abs(_normalize_angle(oyaw - seg_yaw))
                if not (0.61 < ang_diff < 2.53):
                    continue

                existing = self._find_nearest_learned_node(rel_x, rel_y, 0.70)
                if existing is not None:
                    prev_last = self.learn_last_node_id
                    self._reuse_existing_learned_node(existing, oyaw, min_edge_dist=0.45)
                    if self.learn_last_node_id != prev_last:
                        self.get_logger().info(
                            f'[AUTO-MAPEAMENTO] Cruzamento fundido ao nó existente {existing["id"]}'
                        )
                    return

                node_entry = self._create_virtual_intersection(
                    rel_x, rel_y, oyaw, fusion_radius_m=0.70
                )
                int_id = node_entry['id']
                int_pt = [node_entry['x'], node_entry['y']]

                first_wps = _simplify_waypoints(wps[:vi + 1] + [int_pt], epsilon=0.06)
                second_wps = _simplify_waypoints([int_pt] + wps[vi + 1:], epsilon=0.06)
                edge_a = {
                    'from': edge['from'],
                    'to': int_id,
                    'distance_m': max(0.10, round(_polyline_length(first_wps), 2)),
                    'branch_hint': edge.get('branch_hint', 'CENTER'),
                    'branch_window_m': float(edge.get('branch_window_m', 0.0)),
                    'waypoints': first_wps,
                }
                edge_b = {
                    'from': int_id,
                    'to': edge['to'],
                    'distance_m': max(0.10, round(_polyline_length(second_wps), 2)),
                    'branch_hint': 'CENTER',
                    'branch_window_m': 0.0,
                    'waypoints': second_wps,
                }
                self.learned_edges[edge_idx:edge_idx + 1] = [edge_a, edge_b]

                self._recompute_learned_branch_hints()
                self.get_logger().info(
                    f'[AUTO-MAPEAMENTO] Interseção virtual automática {int_id} em '
                    f'({node_entry["x"]:.2f}, {node_entry["y"]:.2f})'
                )
                return

    def _handle_learning_marker(self, marker_id: int, tag_yaw_cam=None):
        """Registra nós e arestas medidos por odometria durante auto-mapeamento."""
        parsed_tag_yaw_cam = None
        if tag_yaw_cam is not None:
            try:
                val = float(tag_yaw_cam)
                if math.isfinite(val):
                    parsed_tag_yaw_cam = round(val, 4)
            except (TypeError, ValueError):
                pass

        if self.learn_origin_odom is None and self._last_odom_xy is not None:
            self.learn_origin_odom = self._last_odom_xy
            self.learn_origin_yaw = self._last_odom_yaw if self._last_odom_yaw is not None else 0.0

        if self._last_odom_xy is not None and self.learn_origin_odom is not None:
            rel_x = round(self._last_odom_xy[0] - self.learn_origin_odom[0], 2)
            rel_y = round(self._last_odom_xy[1] - self.learn_origin_odom[1], 2)
        else:
            rel_x, rel_y = 0.0, 0.0

        node_yaw = round(
            _normalize_angle(self._last_odom_yaw if self._last_odom_yaw is not None else self.yaw),
            4,
        )

        if marker_id not in self.learned_by_aruco:
            is_first = (len(self.learned_nodes) == 0)
            node_id = 'BASE' if is_first else f'TAG_{marker_id}'
            # Garante ID único mesmo em casos atípicos
            existing_ids = {n['id'] for n in self.learned_nodes}
            if node_id in existing_ids:
                node_id = f'TAG_{marker_id}_{len(self.learned_nodes)}'

            node_entry = {
                'id': node_id,
                'name': 'Base / Ponto Inicial' if is_first else f'Estacao Tag {marker_id}',
                'role': 'base' if is_first else 'pickup',
                'aruco_id': int(marker_id),
                'x': rel_x,
                'y': rel_y,
                'yaw': node_yaw,
                'dwell_time_sec': 5.0,
            }
            if parsed_tag_yaw_cam is not None:
                node_entry['tag_yaw_ref'] = parsed_tag_yaw_cam
            self.learned_nodes.append(node_entry)
            self.learned_by_aruco[marker_id] = node_entry

            if self.learn_last_node_id is not None:
                edge_dist = max(0.10, round(self.learn_edge_dist, 2))
                waypoints = self._finalize_learned_edge_waypoints(rel_x, rel_y)
                self.learned_edges.append({
                    'from': self.learn_last_node_id,
                    'to': node_id,
                    'distance_m': edge_dist,
                    'branch_hint': self.branch_hint,
                    'branch_window_m': 0.0,
                    'waypoints': waypoints,
                })
                self._recompute_learned_branch_hints()
            else:
                self.learn_current_waypoints = [[rel_x, rel_y]]
                self.learn_wp_dist = 0.0

            self.learn_last_node_id = node_id
            self.learn_odom_dist = 0.0
            self.learn_edge_dist = 0.0
            self._last_wp_odom_yaw = self._last_odom_yaw
            self.get_logger().info(
                f'[AUTO-MAPEAMENTO] Novo nó {node_id} (ArUco {marker_id}) em ({rel_x:.2f}, {rel_y:.2f})'
            )
            return

        existing_node = self.learned_by_aruco[marker_id]
        if parsed_tag_yaw_cam is not None and existing_node.get('tag_yaw_ref') is None:
            existing_node['tag_yaw_ref'] = parsed_tag_yaw_cam

        # Se voltou ao primeiro nó fechando o circuito após percorrer o trajeto
        first_node = self.learned_nodes[0]
        if (
            len(self.learned_nodes) >= 2
            and marker_id == first_node['aruco_id']
            and self.learn_last_node_id != first_node['id']
            and self.learn_edge_dist >= 0.30
        ):
            already_linked = any(
                e['from'] == self.learn_last_node_id and e['to'] == first_node['id']
                for e in self.learned_edges
            )
            if not already_linked:
                edge_dist = max(0.10, round(self.learn_edge_dist, 2))
                waypoints = self._finalize_learned_edge_waypoints(
                    float(first_node['x']), float(first_node['y'])
                )
                self.learned_edges.append({
                    'from': self.learn_last_node_id,
                    'to': first_node['id'],
                    'distance_m': edge_dist,
                    'branch_hint': self.branch_hint,
                    'branch_window_m': 0.0,
                    'waypoints': waypoints,
                })
                self._recompute_learned_branch_hints()
                self.learn_last_node_id = first_node['id']
                self.learn_odom_dist = 0.0
                self.learn_edge_dist = 0.0
                self._last_wp_odom_yaw = self._last_odom_yaw
                self.get_logger().info(
                    f'[AUTO-MAPEAMENTO] Circuito fechado para {first_node["id"]} ({edge_dist:.2f}m)'
                )

    def marker_callback(self, msg: String):
        """Processa detecções de tags ArUco vindas de /agv/marker_detected."""
        try:
            payload = json.loads(msg.data)
            marker_id = int(payload['id'])
        except Exception as exc:
            self.get_logger().warn(f'Payload inválido em /agv/marker_detected: {exc}')
            return

        tag_yaw_cam = None
        if payload.get('tag_yaw_cam') is not None:
            try:
                val = float(payload['tag_yaw_cam'])
                if math.isfinite(val):
                    tag_yaw_cam = val
            except (TypeError, ValueError):
                pass

        self.last_marker_id = marker_id

        if self.learning_active:
            self._handle_learning_marker(marker_id, tag_yaw_cam=tag_yaw_cam)
            self.publish_localization_status()
            self.publish_map_data()

        node = self.node_by_aruco.get(marker_id)
        if node is not None:
            node_id = str(node['id'])
            if not self.localized or self.current_node != node_id or self.distance_on_edge_m > 0.0:
                self._snap_to_node(
                    node_id,
                    marker_id=marker_id,
                    tag_yaw_cam=tag_yaw_cam,
                    preserve_yaw=False,
                )
                self.publish_localization_status()

    def odom_callback(self, msg: Odometry):
        """Avança distância percorrida na aresta ativa usando incremento euclidiano de /odom."""
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        qx = float(msg.pose.pose.orientation.x)
        qy = float(msg.pose.pose.orientation.y)
        qz = float(msg.pose.pose.orientation.z)
        qw = float(msg.pose.pose.orientation.w)
        oyaw = _normalize_angle(
            math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        )

        if self._last_odom_xy is None:
            self._last_odom_xy = (ox, oy)
            self._last_odom_yaw = oyaw
            ds = 0.0
        else:
            ds = math.hypot(ox - self._last_odom_xy[0], oy - self._last_odom_xy[1])
            self._last_odom_xy = (ox, oy)
            self._last_odom_yaw = oyaw

        # Proteção contra saltos artificiais de reset de odometria
        if not math.isfinite(ds) or ds > 1.0:
            return

        if self.learning_active:
            if self.learn_origin_odom is None:
                self.learn_origin_odom = (ox, oy)
                self.learn_origin_yaw = oyaw

            rel_x = ox - self.learn_origin_odom[0]
            rel_y = oy - self.learn_origin_odom[1]
            self.x = rel_x
            self.y = rel_y
            self.yaw = oyaw

            self.learned_total_dist += ds
            self.learn_odom_dist += ds
            self.learn_edge_dist += ds

            if not self.learn_current_waypoints:
                self.learn_current_waypoints = [[round(rel_x, 3), round(rel_y, 3)]]
                self._last_wp_odom_yaw = oyaw
                self.learn_wp_dist = 0.0
            else:
                last_wp = self.learn_current_waypoints[-1]
                dist_since_last_wp = math.hypot(rel_x - last_wp[0], rel_y - last_wp[1])
                ref_yaw = self._last_wp_odom_yaw if self._last_wp_odom_yaw is not None else oyaw
                yaw_diff = abs(_normalize_angle(oyaw - ref_yaw))
                self.learn_wp_dist += ds
                if dist_since_last_wp >= 0.15 or yaw_diff >= 0.09:
                    self.learn_current_waypoints.append([round(rel_x, 3), round(rel_y, 3)])
                    self._last_wp_odom_yaw = oyaw
                    self.learn_wp_dist = 0.0

            self._detect_auto_intersection(rel_x, rel_y, oyaw)
            return

        if self.localized:
            if not self.has_map_odom_tf:
                self._update_map_odom_tf()
            c = math.cos(self.tf_dtheta)
            s = math.sin(self.tf_dtheta)
            self.x = self.tf_tx + ox * c - oy * s
            self.y = self.tf_ty + ox * s + oy * c
            self.yaw = _normalize_angle(oyaw + self.tf_dtheta)
            self._project_pose_onto_map()

    def branch_hint_callback(self, msg: String):
        """Atualiza hint de bifurcação e ajusta next_node se recém-saído de um nó."""
        hint = msg.data.strip().upper()
        if hint not in VALID_BRANCH_HINTS:
            return
        self.branch_hint = hint

        if self.localized and self.current_node and self.distance_on_edge_m <= 0.50:
            edge = self._choose_next_edge(self.current_node)
            if edge and str(edge['to']) != self.next_node:
                self.next_node = str(edge['to'])
                edge_dist = max(0.01, float(edge.get('distance_m', 1.0)))
                self.distance_on_edge_m = min(edge_dist, self.distance_on_edge_m)
                self.edge_progress = min(1.0, self.distance_on_edge_m / edge_dist)
                self.remaining_m = max(0.0, edge_dist - self.distance_on_edge_m)
                if not self.has_map_odom_tf:
                    self._update_pose_interpolation()

    def localization_command_callback(self, msg: String):
        """Processa comandos set_node, learn_start, learn_mark_intersection e learn_stop."""
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f'JSON inválido em /agv/localization_command: {exc}')
            return

        action = str(cmd.get('action', '')).strip().lower()
        if action == 'set_node':
            node_id = str(cmd.get('node_id') or cmd.get('node') or '').strip()
            if node_id and self._snap_to_node(node_id, preserve_yaw=False):
                self._update_map_odom_tf()
                self.get_logger().info(f'Localização definida manualmente para nó: {node_id}')
                self.publish_localization_status()

        elif action == 'learn_start':
            target_name = _sanitize_map_name(cmd.get('map_name') or self.map_name or 'pista_real')
            self.learning_active = True
            self.has_map_odom_tf = False
            self.off_track_m = 0.0
            self.learn_map_name = target_name
            self.learn_description = str(
                cmd.get('description') or f'Pista aprendida automaticamente ({target_name})'
            )
            self.learned_nodes = []
            self.learned_edges = []
            self.learned_by_aruco = {}
            self.learn_last_node_id = None
            self.learn_odom_dist = 0.0
            self.learn_edge_dist = 0.0
            self.learned_total_dist = 0.0
            self._learn_intersection_seq = 0
            self.learn_origin_odom = self._last_odom_xy
            self.learn_origin_yaw = self._last_odom_yaw if self._last_odom_yaw is not None else 0.0
            self._last_wp_odom_yaw = self._last_odom_yaw
            self.learn_current_waypoints = []
            self.learn_wp_dist = 0.0
            self.x = 0.0
            self.y = 0.0
            self.yaw = self.learn_origin_yaw
            self.get_logger().info(f'[AUTO-MAPEAMENTO] Iniciado para mapa "{target_name}"')
            self.publish_localization_status()
            self.publish_map_data()

        elif action == 'learn_mark_intersection':
            if not self.learning_active:
                self.get_logger().warn('learn_mark_intersection ignorado: calibração inativa.')
                return
            if self.learn_origin_odom is None and self._last_odom_xy is not None:
                self.learn_origin_odom = self._last_odom_xy
                self.learn_origin_yaw = self._last_odom_yaw if self._last_odom_yaw is not None else 0.0
            if self._last_odom_xy is not None and self.learn_origin_odom is not None:
                rel_x = self._last_odom_xy[0] - self.learn_origin_odom[0]
                rel_y = self._last_odom_xy[1] - self.learn_origin_odom[1]
            else:
                rel_x, rel_y = self.x, self.y
            oyaw = self._last_odom_yaw if self._last_odom_yaw is not None else self.yaw

            prev_ids = {n['id'] for n in self.learned_nodes}
            node_entry = self._create_virtual_intersection(
                rel_x,
                rel_y,
                oyaw,
                fusion_radius_m=0.45,
                only_intersections=True,
                min_edge_dist=0.30,
            )
            self._recompute_learned_branch_hints()
            if node_entry['id'] in prev_ids:
                self.get_logger().info(
                    f'[AUTO-MAPEAMENTO] Interseção manual fundida ao nó existente {node_entry["id"]} '
                    f'em ({node_entry["x"]:.2f}, {node_entry["y"]:.2f})'
                )
            else:
                self.get_logger().info(
                    f'[AUTO-MAPEAMENTO] Interseção virtual marcada: {node_entry["id"]} '
                    f'em ({node_entry["x"]:.2f}, {node_entry["y"]:.2f})'
                )
            self.publish_localization_status()
            self.publish_map_data()

        elif action == 'learn_stop':
            should_save = bool(cmd.get('save', True))
            target_name = _sanitize_map_name(
                cmd.get('map_name') or self.learn_map_name or self.map_name
            )
            if should_save and len(self.learn_current_waypoints) >= 2 and self.learn_last_node_id:
                last_pt = self.learn_current_waypoints[-1]
                for cand in self.learned_nodes:
                    cid = cand['id']
                    if cid == self.learn_last_node_id:
                        continue
                    d_close = math.hypot(last_pt[0] - float(cand['x']), last_pt[1] - float(cand['y']))
                    already_linked = any(
                        e['from'] == self.learn_last_node_id and e['to'] == cid
                        for e in self.learned_edges
                    )
                    if d_close <= 0.45 and not already_linked and self.learn_edge_dist >= 0.30:
                        edge_dist = max(0.10, round(self.learn_edge_dist, 2))
                        waypoints = self._finalize_learned_edge_waypoints(
                            float(cand['x']), float(cand['y'])
                        )
                        self.learned_edges.append({
                            'from': self.learn_last_node_id,
                            'to': cid,
                            'distance_m': edge_dist,
                            'branch_hint': self.branch_hint,
                            'branch_window_m': 0.0,
                            'waypoints': waypoints,
                        })
                        break

            self.learning_active = False
            self.learn_current_waypoints = []
            self.learn_wp_dist = 0.0

            if should_save and len(self.learned_nodes) > 0:
                self._recompute_learned_branch_hints()
                learned_map = {
                    'name': target_name,
                    'description': self.learn_description,
                    'aruco_dict': self.map_aruco_dict,
                    'approach_slowdown_m': self.approach_slowdown_m,
                    'approach_speed_scale': self.approach_speed_scale,
                    'nodes': self.learned_nodes,
                    'edges': self.learned_edges,
                }
                if self._save_map_yaml(learned_map, target_name):
                    self._load_map(target_name)
            elif should_save:
                self.get_logger().warn('[AUTO-MAPEAMENTO] Nenhum nó capturado; arquivo não salvo.')
            self.publish_map_data()
            self.publish_localization_status()

        else:
            self.get_logger().warn(f'Ação desconhecida em /agv/localization_command: "{action}"')

    def map_command_callback(self, msg: String):
        """Processa comandos select e save em /agv/map_command."""
        try:
            cmd = json.loads(msg.data)
            if not isinstance(cmd, dict):
                return
        except Exception as exc:
            self.get_logger().warn(f'JSON inválido em /agv/map_command: {exc}')
            return

        action = str(cmd.get('action', '')).strip().lower()
        if action == 'select':
            target_name = _sanitize_map_name(cmd.get('map_name') or cmd.get('name') or '')
            if self._load_map(target_name):
                self.get_logger().info(f'Mapa ativo alterado para: {self.map_name}')
                self.publish_map_data()
                self.publish_localization_status()

        elif action == 'save':
            map_payload = cmd.get('map') if isinstance(cmd.get('map'), dict) else cmd
            target_name = _sanitize_map_name(
                cmd.get('map_name') or map_payload.get('name') or self.map_name
            )
            if self._save_map_yaml(map_payload, target_name):
                if target_name == self.map_name or bool(cmd.get('select', True)):
                    self._load_map(target_name)
                self.publish_map_data()
                self.publish_localization_status()
        else:
            self.get_logger().warn(f'Ação desconhecida em /agv/map_command: "{action}"')

    def _loc_timer_callback(self):
        """Timer de 10 Hz para status de localização (+ 5 Hz de mapa ao vivo em calibração)."""
        self._loc_tick_count += 1
        self.publish_localization_status()
        if self.learning_active and (self._loc_tick_count % 2 == 0):
            self.publish_map_data()

    def _map_timer_callback(self):
        """Timer de 1 Hz para publicação do mapa ativo fora do modo calibração."""
        if not self.learning_active:
            self.publish_map_data()

    def publish_localization_status(self):
        """Publica o status de localização híbrida em /agv/localization_status (10 Hz)."""
        msg = String()
        msg.data = json.dumps({
            'map_name': self.map_name,
            'localized': self.localized,
            'current_node': self.current_node,
            'next_node': self.next_node,
            'edge_progress': round(self.edge_progress, 4),
            'remaining_m': round(self.remaining_m, 3),
            'x': round(self.x, 3),
            'y': round(self.y, 3),
            'yaw': round(self.yaw, 4),
            'off_track_m': round(self.off_track_m, 3),
            'last_marker_id': self.last_marker_id,
            'confidence': round(self.confidence, 3),
            'learning_active': self.learning_active,
            'learned_nodes_count': len(self.learned_nodes),
            'learned_distance_m': round(self.learned_total_dist, 2),
            'live_track': list(self.learn_current_waypoints) if self.learning_active else [],
        })
        self.loc_status_pub.publish(msg)

    def publish_map_data(self):
        """Publica a definição completa do mapa ativo (ou ao vivo durante calibração)."""
        if self.learning_active:
            payload = {
                'name': self.learn_map_name,
                'description': self.learn_description,
                'aruco_dict': self.map_aruco_dict,
                'approach_slowdown_m': self.approach_slowdown_m,
                'approach_speed_scale': self.approach_speed_scale,
                'nodes': _export_nodes(self.learned_nodes),
                'edges': self.learned_edges,
                'live_track': list(self.learn_current_waypoints),
                'learning_active': True,
                'available_maps': self._list_available_maps(),
            }
        else:
            payload = {
                'name': self.map_name,
                'description': self.map_description,
                'aruco_dict': self.map_aruco_dict,
                'approach_slowdown_m': self.approach_slowdown_m,
                'approach_speed_scale': self.approach_speed_scale,
                'nodes': _export_nodes(self.nodes),
                'edges': self.edges,
                'live_track': [],
                'learning_active': False,
                'available_maps': self._list_available_maps(),
            }
            if self.map_floorplan is not None:
                payload['floorplan'] = self.map_floorplan
        msg = String()
        msg.data = json.dumps(payload)
        self.map_data_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AgvLocalizerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
