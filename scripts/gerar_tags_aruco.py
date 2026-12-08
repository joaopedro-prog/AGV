#!/usr/bin/env python3
"""
Gerador de Tags ArUco (DICT_4X4_50) para Impressão em Folha A4 (Pista Real do AGV).

Gera:
  1) Imagens individuais PNG de cada estação/bifurcação em docs/hardware/aruco_tags/
  2) Uma folha A4 (300 DPI) pronta para impressão em docs/hardware/aruco_tags/folha_tags_aruco_a4.png

Uso:
  python scripts/gerar_tags_aruco.py
  python scripts/gerar_tags_aruco.py --size-cm 7.0
"""

import argparse
import os
import cv2
import numpy as np


DEFAULT_TAGS = [(i, "") for i in range(1, 13)]


def _get_aruco_dict():
    aruco = cv2.aruco
    if hasattr(aruco, "getPredefinedDictionary"):
        return aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    return aruco.Dictionary_get(aruco.DICT_4X4_50)


def _draw_marker(dictionary, marker_id: int, size_px: int) -> np.ndarray:
    aruco = cv2.aruco
    if hasattr(aruco, "generateImageMarker"):
        return aruco.generateImageMarker(dictionary, marker_id, size_px)
    img = np.zeros((size_px, size_px), dtype=np.uint8)
    aruco.drawMarker(dictionary, marker_id, size_px, img, 1)
    return img


def _save_png(path: str, img: np.ndarray) -> None:
    """Grava PNG com suporte a caminhos UTF-8/acentos no Windows."""
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise RuntimeError(f"Falha ao codificar PNG: {path}")
    buf.tofile(path)


def generate_printable_tags(out_dir: str, tag_size_cm: float = 6.0) -> str:
    os.makedirs(out_dir, exist_ok=True)
    dictionary = _get_aruco_dict()

    dpi = 300
    px_per_cm = dpi / 2.54
    tag_px = int(round(tag_size_cm * px_per_cm))
    quiet_px = int(round(tag_px * 0.16))
    card_w = tag_px + 2 * quiet_px
    card_h = card_w + 75

    # Folha A4: 21.0 x 29.7 cm @ 300 DPI
    a4_w = int(round(21.0 * px_per_cm))
    a4_h = int(round(29.7 * px_per_cm))
    sheet = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)

    margin_x = 100
    margin_y = 210
    gap_x = 80
    gap_y = 45
    cols = max(1, (a4_w - 2 * margin_x + gap_x) // (card_w + gap_x))

    cv2.putText(
        sheet,
        f"ELETRON AGV - TAGS ARUCO (DICT_4X4_50) - {tag_size_cm:.1f}x{tag_size_cm:.1f} cm",
        (margin_x, 120),
        cv2.FONT_HERSHEY_SIMPLEX,
        1.15,
        (20, 20, 20),
        3,
    )
    cv2.putText(
        sheet,
        "Imprima em escala 100% (Sem ajuste), plastifique e cole ao lado da fita branca.",
        (margin_x, 175),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (70, 70, 70),
        2,
    )

    page_idx = 1
    col = 0
    row = 0

    for tag_id, label in DEFAULT_TAGS:
        marker = _draw_marker(dictionary, tag_id, tag_px)
        card = np.full((card_h, card_w, 3), 255, dtype=np.uint8)
        marker_bgr = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
        card[quiet_px:quiet_px + tag_px, quiet_px:quiet_px + tag_px] = marker_bgr

        # Borda de corte guia
        cv2.rectangle(card, (0, 0), (card_w - 1, card_h - 1), (180, 180, 180), 2)
        id_text = f"ID {tag_id}"
        (tw, _), _ = cv2.getTextSize(id_text, cv2.FONT_HERSHEY_SIMPLEX, 1.15, 3)
        cv2.putText(
            card,
            id_text,
            (max(quiet_px, (card_w - tw) // 2), quiet_px + tag_px + 50),
            cv2.FONT_HERSHEY_SIMPLEX,
            1.15,
            (0, 0, 0),
            3,
        )
        if label:
            cv2.putText(
                card,
                label[:28],
                (quiet_px, quiet_px + tag_px + 80),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.58,
                (60, 60, 60),
                2,
            )

        indiv_path = os.path.join(out_dir, f"aruco_id_{tag_id:02d}.png")
        _save_png(indiv_path, card)

        x = margin_x + col * (card_w + gap_x)
        y = margin_y + row * (card_h + gap_y)
        if y + card_h > a4_h - 80:
            sheet_path = os.path.join(out_dir, f"folha_tags_aruco_a4_p{page_idx}.png")
            _save_png(sheet_path, sheet)
            page_idx += 1
            sheet = np.full((a4_h, a4_w, 3), 255, dtype=np.uint8)
            col = 0
            row = 0
            x = margin_x
            y = margin_y

        sheet[y:y + card_h, x:x + card_w] = card
        col += 1
        if col >= cols:
            col = 0
            row += 1

    sheet_name = "folha_tags_aruco_a4.png" if page_idx == 1 else f"folha_tags_aruco_a4_p{page_idx}.png"
    sheet_path = os.path.join(out_dir, sheet_name)
    _save_png(sheet_path, sheet)
    return sheet_path


def main():
    parser = argparse.ArgumentParser(description="Gera tags ArUco DICT_4X4_50 para impressão.")
    parser.add_argument("--size-cm", type=float, default=6.0, help="Tamanho do lado do código ArUco em cm")
    parser.add_argument(
        "--out-dir",
        default=os.path.join(os.path.dirname(os.path.dirname(__file__)), "docs", "hardware", "aruco_tags"),
        help="Diretório de saída dos PNGs",
    )
    args = parser.parse_args()
    sheet_path = generate_printable_tags(args.out_dir, args.size_cm)
    print(f"Tags ArUco e folha A4 geradas em: {args.out_dir}")
    print(f"Folha principal: {sheet_path}")


if __name__ == "__main__":
    main()
