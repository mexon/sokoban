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

import argparse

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
        return "POCKETBOT 1"
    if mid == 11:
        return "POCKETBOT 2"
    if mid == cfg.SOURCE_CYLINDER_ID:
        return "ZYLINDER (wird getragen)"
    if mid == cfg.TARGET_CYLINDER_ID:
        return "ZIEL-ZYLINDER"
    if mid in cfg.CORNER_MARKERS:
        x, y = cfg.CORNER_MARKERS[mid]
        return f"ECKE ({x:.0f}, {y:.0f}) cm"
    return "Zylinder"


def size_for(mid):
    """Groesse des schwarzen Quadrats in cm (pro Objekttyp, siehe config)."""
    sizes = getattr(cfg, "MARKER_SIZES", None)
    if not sizes:
        return cfg.MARKER_SIZE_CM
    if mid == cfg.ID_PETOI:
        return sizes["petoi"]
    if mid == cfg.ID_POCKETBOT or mid in (11, 12):
        return sizes["pocketbot"]
    if mid in cfg.CYLINDER_IDS:
        return sizes["cylinder"]
    return sizes["corner"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--playground", action="store_true",
                    help="Eckpositionen fuer das 10-cm-Linienraster (petoi_rescue.py)")
    args = ap.parse_args()
    if args.playground:
        from petoi_rescue import setup_geometry
        setup_geometry(cfg)
    out = "markers"
    os.makedirs(out, exist_ok=True)
    d = get_dictionary(cfg.ARUCO_DICT)
    ids = [cfg.ID_PETOI, cfg.ID_POCKETBOT, 11, *cfg.CYLINDER_IDS[:4], *cfg.CORNER_MARKERS.keys()]
    tiles = []
    for mid in ids:
        size_cm = size_for(mid)
        m = marker_image(d, mid, int(round(size_cm * PX_PER_CM)))
        pad = int(max(0.5, size_cm / 5) * PX_PER_CM)   # weisser Rand (wichtig, nicht abschneiden!)
        m = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(os.path.join(out, f"marker_{mid}.png"), m)
        tile = cv2.copyMakeBorder(m, 0, int(0.8 * PX_PER_CM), 0, 0, cv2.BORDER_CONSTANT, value=255)
        tile = cv2.copyMakeBorder(tile, 0, 0, 0, max(0, int(9 * PX_PER_CM) - tile.shape[1]),
                                  cv2.BORDER_CONSTANT, value=255)
        cv2.putText(tile, f"ID {mid} ({size_cm:g} cm): {label_for(mid)}",
                    (pad // 2, tile.shape[0] - int(0.25 * PX_PER_CM)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, 0, 2, cv2.LINE_AA)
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
    print("Die Groesse des schwarzen Quadrats steht auf jedem Marker (mit Lineal pruefen).")
    if args.playground:
        print("Eckmarker: Mitte jeweils CORNER_OFFSET_CM diagonal ausserhalb der aeussersten Kreuzung.")


if __name__ == "__main__":
    main()
