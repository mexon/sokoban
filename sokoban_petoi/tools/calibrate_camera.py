"""
Kamerakalibrierung mit einem Schachbrett (entfernt die Linsenverzerrung).

1. Schachbrett ausdrucken (z.B. 9x6 innere Ecken, Feldgroesse 2.5 cm):
   https://github.com/opencv/opencv/blob/4.x/doc/pattern.png
2. python tools/calibrate_camera.py --camera 0 --cols 9 --rows 6 --square 2.5
3. Schachbrett in verschiedenen Positionen/Winkeln vor die Kamera halten,
   jeweils LEERTASTE druecken (15-25 Bilder).
4. Taste c = kalibrieren und speichern -> camera_calib.npz
   Taste q = abbrechen
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2
import numpy as np

import config as cfg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=cfg.CAMERA_INDEX)
    ap.add_argument("--cols", type=int, default=9, help="innere Ecken horizontal")
    ap.add_argument("--rows", type=int, default=6, help="innere Ecken vertikal")
    ap.add_argument("--square", type=float, default=2.5, help="Feldgroesse in cm")
    args = ap.parse_args()

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.CAMERA_RESOLUTION[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.CAMERA_RESOLUTION[1])
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * args.square
    obj_pts, img_pts = [], []
    size = None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, pattern, None)
        vis = frame.copy()
        if found:
            cv2.drawChessboardCorners(vis, pattern, corners, found)
        cv2.putText(vis, f"Bilder: {len(obj_pts)}  (Leertaste = aufnehmen, c = kalibrieren, q = Ende)",
                    (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow("Kalibrierung", vis)
        key = cv2.waitKey(1) & 0xFF
        if key == ord(" ") and found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
            obj_pts.append(objp)
            img_pts.append(corners)
            print(f"Bild {len(obj_pts)} aufgenommen")
        elif key == ord("c"):
            if len(obj_pts) < 8:
                print("Mindestens 8 Bilder aufnehmen!")
                continue
            rms, K, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, size, None, None)
            np.savez(cfg.CALIBRATION_FILE, K=K, dist=dist, rms=rms)
            print(f"Gespeichert: {cfg.CALIBRATION_FILE}  (Reprojektionsfehler {rms:.3f} px)")
            print("Gut ist ein Fehler < 0.5 px.")
            break
        elif key == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
