"""
Erzeugt alle Marker als PNG und als druckfertige A4-Seiten (300 dpi).

    python tools/generate_markers.py

Ergebnis im Ordner markers/:
  - marker_<id>.png          einzelne Marker
  - sheet_<n>.png            A4-Seiten zum Drucken (Groesse stimmt bei 100 % Druck!)
Nach dem Drucken mit dem Lineal pruefen: das schwarze Quadrat muss
MARKER_SIZE_CM gross sein.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2
import numpy as np

import config as cfg
from core.detection import get_dictionary

DPI = 300
PX_PER_CM = DPI / 2.54


def marker_image(dictionary, mid, px):
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, mid, px)
    return cv2.aruco.drawMarker(dictionary, mid, px)


def label_for(mid):
    if mid == cfg.ID_PETOI:
        return "PETOI (obere Kante = vorne)"
    if mid == cfg.ID_POCKETBOT:
        return "POCKETBOT"
    if mid == cfg.SOURCE_CYLINDER_ID:
        return "ZYLINDER (wird getragen)"
    if mid == cfg.TARGET_CYLINDER_ID:
        return "ZIEL-ZYLINDER"
    if mid in cfg.CORNER_MARKERS:
        x, y = cfg.CORNER_MARKERS[mid]
        return f"ECKE ({x:.0f}, {y:.0f}) cm"
    return "Zylinder"


def main():
    out = "markers"
    os.makedirs(out, exist_ok=True)
    d = get_dictionary(cfg.ARUCO_DICT)
    ids = [cfg.ID_PETOI, cfg.ID_POCKETBOT, *cfg.CYLINDER_IDS[:4], *cfg.CORNER_MARKERS.keys()]
    size_px = int(round(cfg.MARKER_SIZE_CM * PX_PER_CM))
    tiles = []
    for mid in ids:
        m = marker_image(d, mid, size_px)
        pad = int(1.0 * PX_PER_CM)              # 1 cm weisser Rand (wichtig!)
        m = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(os.path.join(out, f"marker_{mid}.png"), m)
        tile = cv2.copyMakeBorder(m, 0, int(0.8 * PX_PER_CM), 0, 0, cv2.BORDER_CONSTANT, value=255)
        cv2.putText(tile, f"ID {mid}: {label_for(mid)}", (pad, tile.shape[0] - int(0.25 * PX_PER_CM)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2, cv2.LINE_AA)
        cv2.rectangle(tile, (0, 0), (tile.shape[1] - 1, tile.shape[0] - 1), 180, 1)  # Schnittlinie
        tiles.append(tile)

    # A4-Seiten fuellen
    A4 = (int(29.7 * PX_PER_CM), int(21.0 * PX_PER_CM))   # Hoehe, Breite
    margin = int(1.0 * PX_PER_CM)
    sheets, page = [], None
    x = y = row_h = 0
    for tile in tiles:
        h, w = tile.shape
        if page is None:
            page = np.full(A4, 255, np.uint8)
            x, y, row_h = margin, margin, 0
        if x + w > A4[1] - margin:
            x, y, row_h = margin, y + row_h + margin // 2, 0
        if y + h > A4[0] - margin:
            sheets.append(page)
            page = np.full(A4, 255, np.uint8)
            x, y, row_h = margin, margin, 0
        page[y:y + h, x:x + w] = tile
        x += w + margin // 2
        row_h = max(row_h, h)
    if page is not None:
        sheets.append(page)
    for k, s in enumerate(sheets, 1):
        fn = os.path.join(out, f"sheet_{k}.png")
        cv2.imwrite(fn, s)
        print("Gespeichert:", fn)
    print(f"\nWICHTIG: Mit 100 % / 'Tatsaechliche Groesse' drucken ({DPI} dpi).")
    print(f"Das schwarze Quadrat muss {cfg.MARKER_SIZE_CM} cm gross sein.")


if __name__ == "__main__":
    main()
