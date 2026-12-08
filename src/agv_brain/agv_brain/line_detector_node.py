#!/usr/bin/env python3
"""
Nó de Visão Computacional para Detecção de Linha do AGV (OpenCV + ROS 2).
Otimizado para o perfil de hardware da Raspberry Pi 3B (Quad-Core Cortex-A53).

Responsabilidades:
1. Recebe frames da câmera (/camera/image_raw).
2. Isola Região de Interesse (ROI) compacta no chão à frente do robô (ex: 320x60 px).
3. Normaliza contraste e segmenta a linha preta ou colorida com operações morfológicas rápidas.
4. Calcula centróide e publica o erro lateral normalizado [-1.0..+1.0] em /agv/line_error.
5. Mede o tempo de processamento por quadro e valida o SLO de latência (meta <= 20 ms).
6. Publica HUD gráfico em /agv/line_debug_image para monitoramento remoto.
"""

import json
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


VALID_MODES = ('white_line', 'dark_line', 'hsv')
MODE_HUD_LABELS = {
    'white_line': 'BRANCA',
    'dark_line': 'PRETA',
    'hsv': 'HSV',
}
VALID_BRANCH_HINTS = ('CENTER', 'LEFT', 'RIGHT')
BRANCH_HUD_LABELS = {
    'CENTER': 'CENTRO',
    'LEFT': 'ESQ',
    'RIGHT': 'DIR',
}


def _normalize_angle(angle: float) -> float:
    """Normaliza ângulo em radianos para o intervalo [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class LineDetectorNode(Node):
    def __init__(self):
        super().__init__('line_detector')

        # Parâmetros configuráveis
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('detection_mode', 'white_line')
        self.declare_parameter('white_max_saturation', 75)
        self.declare_parameter('white_min_value', 135)
        self.declare_parameter('white_contrast_margin', 35)
        self.declare_parameter('dark_threshold', 95)
        self.declare_parameter('min_contrast', 20.0)
        self.declare_parameter('hsv_lower', [20, 100, 100])
        self.declare_parameter('hsv_upper', [35, 255, 255])
        self.declare_parameter('roi_top_ratio', 0.50)
        self.declare_parameter('roi_bottom_ratio', 0.85)
        self.declare_parameter('min_contour_area', 40.0)
        self.declare_parameter('max_contour_area_ratio', 0.80)

        # Parâmetros ArUco (DICT_4X4_50)
        self.declare_parameter('enable_aruco', True)
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('aruco_detect_every_n_frames', 1)
        self.declare_parameter('aruco_debounce_sec', 0.6)

        image_topic = self.get_parameter('image_topic').value
        self.publish_debug = self.get_parameter('publish_debug_image').value
        self.bridge = CvBridge()
        self._morph_kernel = np.ones((3, 3), np.uint8)

        # Estado de bifurcação e detecção ArUco
        self.branch_hint = 'CENTER'
        self.last_aruco_id = None
        self._last_marker_pub_time = {}
        self._aruco_frame_counter = 0
        self._aruco_missing_warned = False
        self._aruco_available = False
        self._aruco_mode = None
        self._aruco_detector = None
        self._aruco_dictionary = None
        self._aruco_params = None
        self._init_aruco_detector(str(self.get_parameter('aruco_dict').value))

        # Inscrição na câmera, comando dinâmico de modo e hint de bifurcação
        self.image_sub = self.create_subscription(
            Image, image_topic, self.image_callback, 10
        )
        self.mode_cmd_sub = self.create_subscription(
            String, '/agv/line_mode_command', self.mode_command_callback, 10
        )
        self.branch_hint_sub = self.create_subscription(
            String, '/agv/branch_hint', self.branch_hint_callback, 10
        )

        # Publicações
        self.error_pub = self.create_publisher(Vector3, '/agv/line_error', 10)
        self.debug_pub = self.create_publisher(Image, '/agv/line_debug_image', 10)
        self.mode_status_pub = self.create_publisher(String, '/agv/line_mode_status', 10)
        self.marker_pub = self.create_publisher(String, '/agv/marker_detected', 10)
        self.turn_trigger_pub = self.create_publisher(String, '/agv/turn_trigger', 10)

        # Timer periódico (1 Hz) para publicar o modo ativo
        self.mode_status_timer = self.create_timer(1.0, self.publish_mode_status)

        # Métricas de benchmark para RPi 3B
        self.frame_count = 0
        self.total_proc_time_ms = 0.0

        self.get_logger().info(
            f'LineDetectorNode otimizado para RPi 3B | Escutando: {image_topic} | '
            f'Modo: {self.get_parameter("detection_mode").value} | Meta Latência <= 20ms'
        )
        self.publish_mode_status()

    def _init_aruco_detector(self, dict_name: str):
        """Inicializa detector ArUco compatível com OpenCV 4.5-4.11."""
        if not hasattr(cv2, 'aruco'):
            if not self._aruco_missing_warned:
                self.get_logger().warn(
                    'Módulo cv2.aruco indisponível neste ambiente OpenCV; '
                    'detecção de tags ArUco desativada sem interromper seguidor de linha.'
                )
                self._aruco_missing_warned = True
            self._aruco_available = False
            return

        dict_const = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
        if hasattr(cv2.aruco, 'getPredefinedDictionary') and hasattr(cv2.aruco, 'ArucoDetector'):
            dictionary = cv2.aruco.getPredefinedDictionary(dict_const)
            params = cv2.aruco.DetectorParameters()
            self._aruco_detector = cv2.aruco.ArucoDetector(dictionary, params)
            self._aruco_mode = 'new'
        else:
            self._aruco_dictionary = cv2.aruco.Dictionary_get(dict_const)
            self._aruco_params = cv2.aruco.DetectorParameters_create()
            self._aruco_mode = 'legacy'
        self._aruco_available = True

    def _detect_aruco_markers(self, gray_img: np.ndarray):
        """Executa detecção de marcadores ArUco na API nova (>=4.7) ou legada (4.5/4.6)."""
        if not self._aruco_available:
            return None, None
        if self._aruco_mode == 'new':
            corners, ids, _ = self._aruco_detector.detectMarkers(gray_img)
            return corners, ids
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray_img, self._aruco_dictionary, parameters=self._aruco_params
        )
        return corners, ids

    def branch_hint_callback(self, msg: String):
        """Atualiza o hint ativo de bifurcação (CENTER, LEFT, RIGHT)."""
        hint = msg.data.strip().upper()
        if hint in VALID_BRANCH_HINTS:
            self.branch_hint = hint
        else:
            self.get_logger().warn(f'branch_hint inválido ignorado: "{msg.data}"')

    @staticmethod
    def _strip_cy_norm(strip: np.ndarray, roi_h: int) -> float:
        """Calcula centroide vertical normalizado [0.0..1.0] de uma faixa da máscara."""
        m = cv2.moments(strip)
        if m['m00'] > 0:
            cy_norm = float(m['m01'] / m['m00']) / float(max(1, roi_h))
        else:
            cy_norm = 0.5
        return max(0.0, min(1.0, cy_norm))

    @staticmethod
    def _mask_aruco_tags_in_roi(
        mask: np.ndarray,
        aruco_corners,
        y_start: int,
        pad_px: int = 6,
    ) -> np.ndarray:
        """Mascara (zera) polígonos das tags ArUco na máscara da ROI com margem de segurança."""
        if mask is None or mask.size == 0 or not aruco_corners:
            return mask

        roi_h = mask.shape[0]
        pad = max(0, int(pad_px))
        y_offset = float(y_start)

        for corner in aruco_corners:
            pts = np.asarray(corner, dtype=np.float32).reshape((-1, 2))
            if pts.shape[0] < 3 or not np.all(np.isfinite(pts)):
                continue
            pts_roi = pts.copy()
            pts_roi[:, 1] -= y_offset
            min_y = float(np.min(pts_roi[:, 1]))
            max_y = float(np.max(pts_roi[:, 1]))
            if max_y + pad < 0.0 or min_y - pad >= float(roi_h):
                continue

            pts_int = np.round(pts_roi).astype(np.int32)
            cv2.fillPoly(mask, [pts_int], 0)
            if pad > 0:
                cv2.polylines(mask, [pts_int], True, 0, thickness=pad * 2)

        return mask

    def _detect_t_junction_branch(
        self, mask: np.ndarray, roi_h: int, roi_w: int, branch_hint: str
    ):
        """Detecta ramo lateral em interseção em T na direção de branch_hint."""
        if branch_hint not in ('LEFT', 'RIGHT') or mask is None or roi_h <= 0 or roi_w <= 0:
            return False, 0.0, 0.0

        if branch_hint == 'LEFT':
            x0, x1 = 0, max(1, int(roi_w * 0.28))
        else:
            x0, x1 = min(roi_w - 1, int(roi_w * 0.72)), roi_w

        side_strip = mask[:, x0:x1]
        side_ratio = float(cv2.countNonZero(side_strip)) / float(max(1, side_strip.size))
        if side_ratio < 0.15:
            return False, side_ratio, 0.0

        return True, side_ratio, self._strip_cy_norm(side_strip, roi_h)

    def _detect_corner_or_branch(
        self, mask: np.ndarray, roi_h: int, roi_w: int, branch_hint: str
    ):
        """Detecta bifurcação T-90° (LEFT/RIGHT) ou quina seca L-90° (CENTER)."""
        if mask is None or roi_h <= 0 or roi_w <= 0:
            return False, branch_hint, '', 0.0, 0.0

        if branch_hint in ('LEFT', 'RIGHT'):
            detected, side_ratio, cy_norm = self._detect_t_junction_branch(
                mask, roi_h, roi_w, branch_hint
            )
            if detected:
                return True, branch_hint, 'T90', side_ratio, cy_norm
            return False, branch_hint, '', side_ratio, cy_norm

        elif branch_hint == 'CENTER':
            top_strip = mask[:max(1, int(roi_h * 0.25)), :]
            top_ratio = float(cv2.countNonZero(top_strip)) / float(max(1, top_strip.size))
            bottom_strip = mask[max(0, roi_h - max(1, int(roi_h * 0.25))):, :]
            bottom_ratio = float(cv2.countNonZero(bottom_strip)) / float(max(1, bottom_strip.size))
            if top_ratio < 0.02 and bottom_ratio >= 0.05:
                left_strip = mask[:, :max(1, int(roi_w * 0.28))]
                right_strip = mask[:, min(roi_w - 1, int(roi_w * 0.72)):]
                l_ratio = float(cv2.countNonZero(left_strip)) / float(max(1, left_strip.size))
                r_ratio = float(cv2.countNonZero(right_strip)) / float(max(1, right_strip.size))
                if l_ratio >= 0.14 and r_ratio < 0.02:
                    return True, 'LEFT', 'L90', l_ratio, self._strip_cy_norm(left_strip, roi_h)
                if r_ratio >= 0.14 and l_ratio < 0.02:
                    return True, 'RIGHT', 'L90', r_ratio, self._strip_cy_norm(right_strip, roi_h)

        return False, branch_hint, '', 0.0, 0.0

    def _select_line_contour(
        self,
        valid_contours,
        roi_w: int,
        branch_hint: str,
        mask=None,
        roi_h: int = 0,
        t_detected: bool = False,
    ):
        """Seleciona o contorno e centróide respeitando bifurcações (LEFT/RIGHT/CENTER)."""
        if not valid_contours:
            return None

        largest_c, _ = max(valid_contours, key=lambda item: item[1])

        if branch_hint in ('LEFT', 'RIGHT') and len(valid_contours) >= 2:
            candidates = []
            for c, _ in valid_contours:
                m = cv2.moments(c)
                if m['m00'] > 0:
                    cx = m['m10'] / m['m00']
                    cy = m['m01'] / m['m00']
                    candidates.append((c, cx, cy))
            if candidates:
                key_fn = min if branch_hint == 'LEFT' else max
                chosen_c, cx_f, cy_f = key_fn(candidates, key=lambda item: item[1])
                return int(cx_f), int(cy_f), chosen_c

        # Contorno único muito largo (abertura em Y gradual, sem barra em T): recorta metade esquerda ou direita
        if branch_hint in ('LEFT', 'RIGHT') and not t_detected:
            bx, by, bw, bh = cv2.boundingRect(largest_c)
            if bw > roi_w * 0.32 and bw > 2 and bh > 0:
                sub_mask = np.zeros((bh, bw), dtype=np.uint8)
                shifted = largest_c - np.array([[[bx, by]]])
                cv2.drawContours(sub_mask, [shifted], -1, 255, -1)
                mid_local = bw // 2
                if branch_hint == 'LEFT':
                    half_mask = sub_mask[:, :mid_local + 1]
                    offset_x = bx
                else:
                    half_mask = sub_mask[:, mid_local:]
                    offset_x = bx + mid_local
                m_half = cv2.moments(half_mask)
                if m_half['m00'] > 0:
                    cx_roi = int(offset_x + m_half['m10'] / m_half['m00'])
                    cy_roi = int(by + m_half['m01'] / m_half['m00'])
                    return cx_roi, cy_roi, largest_c

        moments = cv2.moments(largest_c)
        if moments['m00'] > 0:
            cx_roi = int(moments['m10'] / moments['m00'])
            cy_roi = int(moments['m01'] / moments['m00'])
            return cx_roi, cy_roi, largest_c
        return None

    def publish_mode_status(self):
        """Publica o modo de detecção ativo em /agv/line_mode_status."""
        current_mode = str(self.get_parameter('detection_mode').value)
        status_msg = String()
        status_msg.data = json.dumps({'mode': current_mode})
        self.mode_status_pub.publish(status_msg)

    def mode_command_callback(self, msg: String):
        """Processa troca dinâmica de modo via /agv/line_mode_command (JSON ou string)."""
        raw = msg.data.strip()
        if not raw:
            return

        new_mode = raw
        if raw.startswith('{'):
            try:
                payload = json.loads(raw)
                new_mode = str(payload.get('mode', '')).strip()
            except (json.JSONDecodeError, AttributeError) as exc:
                self.get_logger().warn(f'Comando de modo JSON inválido: {raw} ({exc})')
                return

        new_mode = new_mode.lower()
        if new_mode not in VALID_MODES:
            self.get_logger().warn(
                f'Modo "{new_mode}" inválido. Modos válidos: {", ".join(VALID_MODES)}'
            )
            return

        current_mode = str(self.get_parameter('detection_mode').value)
        if new_mode != current_mode:
            self.set_parameters([Parameter('detection_mode', Parameter.Type.STRING, new_mode)])
            self.get_logger().info(f'Modo de detecção alterado: {current_mode} -> {new_mode}')

        self.publish_mode_status()

    def _segment_white_line(
        self,
        blurred: np.ndarray,
        roi_h: int,
        roi_w: int,
        min_contrast: float,
        white_max_sat: int,
        white_min_val: int,
        white_margin: int,
    ):
        """Segmenta fita branca em pisos variados combinando filtro HSV neutro e limiar relativo."""
        gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
        min_val, max_val, _, _ = cv2.minMaxLoc(gray)
        if (max_val - min_val) < min_contrast:
            return np.zeros((roi_h, roi_w), dtype=np.uint8), False

        # Filtro de cor neutra e brilho mínimo no espaço HSV (rejeita marrom/madeira e piso preto)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        hsv_mask = cv2.inRange(
            hsv,
            (0, 0, max(0, min(255, white_min_val))),
            (180, max(0, min(255, white_max_sat)), 255),
        )

        # Limiar relativo à mediana do piso na ROI (rejeita piso cinza claro/normal)
        rel_thresh = max(white_min_val, min(235, int(np.median(gray) + white_margin)))
        _, gray_mask = cv2.threshold(gray, rel_thresh, 255, cv2.THRESH_BINARY)

        # Interseção das máscaras + remoção de reflexos pontuais e fechamento de falhas
        mask = cv2.bitwise_and(hsv_mask, gray_mask)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morph_kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._morph_kernel)
        return mask, True

    def image_callback(self, msg: Image):
        t_start = time.perf_counter()

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'Falha no cv_bridge: {exc}')
            return

        height, width, _ = frame.shape

        mode = str(self.get_parameter('detection_mode').value)
        if mode not in VALID_MODES:
            mode = 'white_line'
        white_max_sat = int(self.get_parameter('white_max_saturation').value)
        white_min_val = int(self.get_parameter('white_min_value').value)
        white_margin = int(self.get_parameter('white_contrast_margin').value)
        dark_thresh = int(self.get_parameter('dark_threshold').value)
        min_contrast = float(self.get_parameter('min_contrast').value)
        hsv_lower = np.array(self.get_parameter('hsv_lower').value, dtype=np.uint8)
        hsv_upper = np.array(self.get_parameter('hsv_upper').value, dtype=np.uint8)
        roi_top = float(self.get_parameter('roi_top_ratio').value)
        roi_bottom = float(self.get_parameter('roi_bottom_ratio').value)
        min_area = float(self.get_parameter('min_contour_area').value)
        max_area_ratio = float(self.get_parameter('max_contour_area_ratio').value)

        # 1. Detecção de tags ArUco na imagem completa ANTES da análise de linha/curvas
        enable_aruco = bool(self.get_parameter('enable_aruco').value)
        every_n = max(1, int(self.get_parameter('aruco_detect_every_n_frames').value))
        debounce_sec = max(0.0, float(self.get_parameter('aruco_debounce_sec').value))
        self._aruco_frame_counter += 1

        aruco_corners = None
        aruco_ids = None
        if enable_aruco and self._aruco_available and (self._aruco_frame_counter % every_n == 0):
            gray_full = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            aruco_corners, aruco_ids = self._detect_aruco_markers(gray_full)

        # 2. Recorte da Região de Interesse (ROI) compacta no chão
        y_start = max(0, min(height - 2, int(height * roi_top)))
        y_end = max(y_start + 1, min(height, int(height * roi_bottom)))
        roi = frame[y_start:y_end, :]
        roi_h, roi_w, _ = roi.shape
        roi_total_area = float(roi_h * roi_w)

        # Filtro rápido 3x3 (mais leve na CPU que 5x5)
        blurred = cv2.GaussianBlur(roi, (3, 3), 0)

        # 3. Segmentação da linha + operação morfológica 3x3 leve
        if mode == 'white_line':
            mask, has_contrast = self._segment_white_line(
                blurred, roi_h, roi_w, min_contrast,
                white_max_sat, white_min_val, white_margin,
            )
        elif mode == 'hsv':
            hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, hsv_lower, hsv_upper)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morph_kernel)
            has_contrast = True
        else:
            gray = cv2.cvtColor(blurred, cv2.COLOR_BGR2GRAY)
            min_val, max_val, _, _ = cv2.minMaxLoc(gray)
            contrast = max_val - min_val

            if contrast < min_contrast:
                mask = np.zeros((roi_h, roi_w), dtype=np.uint8)
                has_contrast = False
            else:
                has_contrast = True
                gray_norm = cv2.normalize(gray, None, 0, 255, cv2.NORM_MINMAX)
                thresh = dark_thresh if dark_thresh > 0 else 85
                _, mask = cv2.threshold(gray_norm, thresh, 255, cv2.THRESH_BINARY_INV)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._morph_kernel)

        # Mascara tags ArUco dentro da ROI antes de extrair contornos e curvas T90/L90
        if has_contrast and aruco_corners is not None and len(aruco_corners) > 0:
            self._mask_aruco_tags_in_roi(mask, aruco_corners, y_start, pad_px=6)

        # 4. Detecção de curvas T90/L90 e contornos
        line_found = False
        line_angle_cam = 0.0
        error_norm = 0.0
        error_px = 0.0
        cx_global = width // 2
        cy_global = (y_start + y_end) // 2
        best_contour = None
        max_allowed_area = roi_total_area * max_area_ratio
        active_hint = self.branch_hint
        t_detected = False
        turn_kind = ''

        contours = []
        if has_contrast:
            t_detected, detected_side, turn_kind, side_ratio, cy_norm = (
                self._detect_corner_or_branch(mask, roi_h, roi_w, active_hint)
            )
            if t_detected:
                active_hint = detected_side
                trigger_msg = String()
                trigger_msg.data = json.dumps({
                    'side': detected_side,
                    'kind': turn_kind,
                    'ratio': round(side_ratio, 3),
                    'cy_norm': round(cy_norm, 3),
                    'ts': round(time.time(), 3),
                })
                self.turn_trigger_pub.publish(trigger_msg)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if has_contrast and contours:
            valid_contours = []
            for c in contours:
                a = cv2.contourArea(c)
                if min_area <= a <= max_allowed_area:
                    valid_contours.append((c, a))

            selected = self._select_line_contour(
                valid_contours,
                roi_w,
                active_hint,
                mask=mask,
                roi_h=roi_h,
                t_detected=t_detected,
            )
            if selected is not None:
                cx_roi, cy_roi, best_contour = selected
                cx_global = cx_roi
                cy_global = y_start + cy_roi

                center_x = width * 0.5
                error_px = float(cx_global - center_x)
                error_norm = float(error_px / center_x)
                line_found = True

                m_line = cv2.moments(best_contour)
                mu_diff = m_line['mu20'] - m_line['mu02']
                if abs(mu_diff) > 1e-6 or abs(m_line['mu11']) > 1e-6:
                    line_angle_cam = 0.5 * math.atan2(2.0 * m_line['mu11'], mu_diff)

        # Publicação das tags ArUco detectadas (já com line_angle_cam calculado)
        if aruco_ids is not None and len(aruco_ids) > 0:
            now_mono = time.monotonic()
            now_ts = time.time()
            for corner, raw_id in zip(aruco_corners, aruco_ids.flatten()):
                marker_id = int(raw_id)
                self.last_aruco_id = marker_id
                last_pub = self._last_marker_pub_time.get(marker_id, -1e9)
                if (now_mono - last_pub) >= debounce_sec:
                    self._last_marker_pub_time[marker_id] = now_mono
                    pts = corner.reshape((4, 2))
                    tl, tr = pts[0], pts[1]
                    dx = float(tr[0] - tl[0])
                    dy = float(tr[1] - tl[1])
                    tag_yaw_cam = float(_normalize_angle(math.atan2(-dy, dx)))
                    cx_norm = float(np.mean(pts[:, 0])) / float(width)
                    cy_norm = float(np.mean(pts[:, 1])) / float(height)
                    area = float(cv2.contourArea(pts.astype(np.float32)))
                    marker_msg = String()
                    marker_msg.data = json.dumps({
                        'id': marker_id,
                        'cx_norm': round(cx_norm, 4),
                        'cy_norm': round(cy_norm, 4),
                        'area': round(area, 1),
                        'tag_yaw_cam': round(tag_yaw_cam, 4),
                        'line_angle_cam': round(line_angle_cam, 4),
                        'ts': round(now_ts, 3),
                    })
                    self.marker_pub.publish(marker_msg)

        # 5. Publicação do erro de linha
        err_msg = Vector3()
        err_msg.x = float(error_norm) if line_found else 0.0
        err_msg.y = float(error_px) if line_found else 0.0
        err_msg.z = 1.0 if line_found else 0.0
        self.error_pub.publish(err_msg)

        # 6. Avaliação de Latência do Quadro (Meta <= 20 ms)
        proc_time_ms = (time.perf_counter() - t_start) * 1000.0
        self.frame_count += 1
        self.total_proc_time_ms += proc_time_ms

        if self.frame_count % 100 == 0:
            avg_ms = self.total_proc_time_ms / self.frame_count
            if avg_ms > 20.0:
                self.get_logger().warn(
                    f'[SLO ALERTA] Latência média de visão: {avg_ms:.2f} ms > 20 ms na RPi 3B!'
                )

        # 7. Construção do HUD gráfico para RViz/Dashboard
        if self.publish_debug:
            debug_frame = frame.copy()
            if aruco_ids is not None and len(aruco_ids) > 0:
                if hasattr(cv2, 'aruco') and hasattr(cv2.aruco, 'drawDetectedMarkers'):
                    cv2.aruco.drawDetectedMarkers(debug_frame, aruco_corners, aruco_ids)
                else:
                    for corner, raw_id in zip(aruco_corners, aruco_ids.flatten()):
                        pts = corner.reshape((4, 2)).astype(np.int32)
                        cv2.polylines(debug_frame, [pts], True, (0, 255, 255), 2)
                        cv2.putText(
                            debug_frame, f'ID:{int(raw_id)}',
                            (int(pts[0][0]), max(15, int(pts[0][1]) - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2
                        )

            box_color = (0, 255, 0) if line_found else (0, 0, 255)
            cv2.rectangle(debug_frame, (0, y_start), (width - 1, y_end - 1), box_color, 2)
            cv2.line(debug_frame, (width // 2, y_start), (width // 2, y_end), (255, 200, 0), 2)

            mode_label = MODE_HUD_LABELS.get(mode, mode.upper())
            hint_label = BRANCH_HUD_LABELS.get(active_hint, 'CENTRO')
            tag_label = f'#{self.last_aruco_id}' if self.last_aruco_id is not None else '--'
            turn_label = 'L-90°' if turn_kind == 'L90' else 'T-90°'
            t_hud = f' | {turn_label} {hint_label}' if t_detected and active_hint in ('LEFT', 'RIGHT') else ''

            if line_found and best_contour is not None:
                shifted_contour = best_contour + np.array([[[0, y_start]]])
                cv2.drawContours(debug_frame, [shifted_contour], -1, (0, 255, 0), 2)
                cv2.circle(debug_frame, (cx_global, cy_global), 6, (0, 0, 255), -1)
                cv2.line(debug_frame, (width // 2, cy_global), (cx_global, cy_global), (0, 255, 255), 2)
                status_text = (
                    f"[{mode_label}] Erro:{error_norm:+.2f} | Dir: {hint_label}{t_hud} "
                    f"| Tag: {tag_label} | {proc_time_ms:.1f}ms"
                )
                text_color = (0, 255, 0)
            else:
                status_text = (
                    f"[{mode_label}] BUSCANDO | Dir: {hint_label}{t_hud} "
                    f"| Tag: {tag_label} | {proc_time_ms:.1f}ms"
                )
                text_color = (0, 0, 255)

            cv2.rectangle(debug_frame, (0, 0), (width, 36), (0, 0, 0), -1)
            cv2.putText(
                debug_frame, status_text, (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX, 0.52, text_color, 2
            )

            debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LineDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
