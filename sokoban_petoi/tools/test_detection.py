"""
Live-Test der Marker-Erkennung mit der echten Kamera (ohne Petoi).

    python tools/test_detection.py --camera 0

Zeigt alle Marker mit Weltkoordinaten. Fuer die Evaluation:
    python tools/test_detection.py --measure 20 --frames 200
misst Mittelwert und Streuung (Zittern) der Position von Marker 20.
Vergleicht den Mittelwert mit dem per Maßband gemessenen Wert -> Genauigkeit.
Ergebnis wird in results/detection_test.csv angehaengt.
"""
import argparse
import csv
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2

import config as cfg
from core.detection import MarkerDetector
from core.mapping import WorldMapper, WorldTracker


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=cfg.CAMERA_INDEX)
    ap.add_argument("--measure", type=int, default=None, help="Marker-ID fuer Genauigkeitsmessung")
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--true-x", type=float, default=None, help="per Maßband gemessen")
    ap.add_argument("--true-y", type=float, default=None)
    args = ap.parse_args()

    sys.path.insert(0, ".")
    from main import RealCamera
    cam = RealCamera(args.camera)
    det = MarkerDetector(cfg.ARUCO_DICT)
    mapper = WorldMapper(cfg)
    tracker = WorldTracker(cfg)
    xs, ys, ths = [], [], []
    frames, t0 = 0, time.time()
    while True:
        frame = cam.read()
        if frame is None:
            break
        frames += 1
        d = det.detect(frame)
        vis = frame.copy()
        for mid, c in d.items():
            cv2.polylines(vis, [c.astype(int)], True, (0, 255, 0), 2)
        if mapper.update(d):
            tracker.update(d, mapper, time.time())
            for mid, c in d.items():
                if mid in cfg.CORNER_MARKERS:
                    continue
                o = tracker.objects[mid]
                p = c.mean(axis=0).astype(int)
                cv2.putText(vis, f"#{mid} ({o.x:.1f}, {o.y:.1f}) {o.theta:.0f}deg", (p[0] + 10, p[1]),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            if args.measure is not None and args.measure in d:
                o = tracker.objects[args.measure]
                xs.append(o.x), ys.append(o.y), ths.append(o.theta)
        else:
            cv2.putText(vis, "Eckmarker 40-43 nicht alle sichtbar", (10, 60),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        fps = frames / (time.time() - t0)
        cv2.putText(vis, f"{len(d)} Marker  {fps:.1f} FPS", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow("Marker-Test", vis)
        if (cv2.waitKey(1) & 0xFF) == ord("q"):
            break
        if args.measure is not None and frames >= args.frames:
            break
    cam.release()
    cv2.destroyAllWindows()

    print("\nErkennungsrate pro Marker:")
    for mid, r in tracker.detection_rates().items():
        print(f"  ID {mid:3d}: {100 * r:5.1f} %")
    if args.measure is not None and len(xs) > 2:
        mx, my = statistics.mean(xs), statistics.mean(ys)
        sx, sy = statistics.stdev(xs), statistics.stdev(ys)
        print(f"\nMarker {args.measure}: x = {mx:.2f} +- {sx:.2f} cm, y = {my:.2f} +- {sy:.2f} cm, "
              f"theta-Streuung {statistics.stdev(ths):.2f} deg, erkannt in {len(xs)}/{frames} Bildern")
        err = ""
        if args.true_x is not None and args.true_y is not None:
            err = ((mx - args.true_x) ** 2 + (my - args.true_y) ** 2) ** 0.5
            print(f"Fehler zur gemessenen Position: {err:.2f} cm")
        os.makedirs("results", exist_ok=True)
        fn = "results/detection_test.csv"
        new = not os.path.exists(fn)
        with open(fn, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["id", "frames", "detected", "mean_x", "mean_y", "std_x", "std_y",
                            "std_theta", "true_x", "true_y", "error_cm"])
            w.writerow([args.measure, frames, len(xs), f"{mx:.2f}", f"{my:.2f}", f"{sx:.2f}", f"{sy:.2f}",
                        f"{statistics.stdev(ths):.2f}", args.true_x, args.true_y,
                        f"{err:.2f}" if err != "" else ""])
        print("Gespeichert in", fn)


if __name__ == "__main__":
    main()
