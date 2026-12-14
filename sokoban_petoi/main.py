"""
Vision-basiertes Sokoban mit Petoi - Hauptprogramm.

Simulation (ohne Hardware):
    python main.py                 # Playground BFS + robot simulation
    python main.py --edit          # Edit initial positions before solving
    python main.py --record        # Auto-record each run (V toggles recording)
    python main.py --mode bfs      # Lightweight plan animation
    python main.py --mode sim      # Original stacking simulation
Echte Kamera, Petoi nur simuliert ausgeben (Dry-Run):
    python main.py --mode real --camera 0
Echte Kamera + echter Petoi:
    python main.py --mode real --camera 0 --port COM5

Tasten: q = Ende, r = Neustart, Leertaste = Pause, s = Screenshot,
        l = Homographie fixieren / freigeben (echte Kamera)
"""
import argparse
import os
import time

import cv2
import numpy as np

import config as cfg
from core.detection import MarkerDetector
from core.interface import UdpPublisher
from core.logger import RunLogger
from core.mapping import WorldMapper, WorldTracker
from core.task import SokobanTask
from core.visualize import compose, draw_camera_overlay, draw_map


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["playground", "bfs", "sim", "real"], default="playground")
    ap.add_argument("--level", help="Playground JSON file with bot, boxes and goals")
    ap.add_argument("--edit", action="store_true", help="Open the rail layout editor before running BFS")
    ap.add_argument("--headless", action="store_true", help="Print the Playground plan without a window")
    ap.add_argument("--max-states", type=int, default=None, help="Override automatic Playground BFS state limit per search")
    ap.add_argument("--camera", type=int, default=cfg.CAMERA_INDEX)
    ap.add_argument("--port", default=cfg.PETOI_PORT, help="serieller Port des Petoi")
    ap.add_argument("--seed", type=int, default=None, help="Zufallsszenario (Simulation)")
    ap.add_argument("--speed", type=float, default=1.0, help="Simulationsgeschwindigkeit")
    ap.add_argument("--no-udp", action="store_true")
    ap.add_argument("--record", action="store_true", help="Video in logs/ speichern")
    return ap.parse_args()


class RealCamera:
    def __init__(self, index):
        self.cap = cv2.VideoCapture(index)
        w, h = cfg.CAMERA_RESOLUTION
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        if not self.cap.isOpened():
            raise RuntimeError(f"Kamera {index} konnte nicht geoeffnet werden")
        self.maps = None
        if os.path.exists(cfg.CALIBRATION_FILE):
            d = np.load(cfg.CALIBRATION_FILE)
            self.K, self.dist = d["K"], d["dist"]
            print(f"Kamerakalibrierung geladen: {cfg.CALIBRATION_FILE}")
        else:
            self.K = None
            print("Keine Kamerakalibrierung gefunden - Bild wird nicht entzerrt.")

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            return None
        if self.K is not None:
            if self.maps is None:
                h, w = frame.shape[:2]
                self.maps = cv2.initUndistortRectifyMap(self.K, self.dist, None, self.K, (w, h), cv2.CV_16SC2)
            frame = cv2.remap(frame, *self.maps, cv2.INTER_LINEAR)
        return frame

    def release(self):
        self.cap.release()


def main():
    args = parse_args()
    if args.edit:
        if args.mode not in ("playground", "bfs") or args.headless or args.port:
            raise SystemExit("--edit requires graphical Playground or BFS mode without --port")
        from playground_bfs import load_level
        from playground_editor import edit
        args.custom = edit(load_level(args.level,args.seed))
        if args.custom is None:
            return
    if args.mode in ("playground", "bfs"):
        if args.port or args.speed <= 0 or (args.max_states is not None and args.max_states < 1):
            raise SystemExit("Playground is simulation only. Omit --port and use positive speed and max-states.")
        if args.mode == "playground":
            from playground_robots import run
        else:
            from playground_view import run
        return run(args)
    sim = None
    if args.mode == "sim":
        from sim.simulator import SimWorld
        sim = SimWorld(cfg, seed=args.seed)
        robot = sim
        camera = None
    else:
        camera = RealCamera(args.camera)
        if args.port:
            from robot.petoi import PetoiRobot
            robot = PetoiRobot(cfg, args.port)
        else:
            from robot.petoi import DryRunRobot
            robot = DryRunRobot(cfg)

    detector = MarkerDetector(cfg.ARUCO_DICT)
    mapper = WorldMapper(cfg)
    tracker = WorldTracker(cfg)
    logger = RunLogger(cfg)
    task = SokobanTask(cfg, robot, logger)
    udp = None if (args.no_udp or not cfg.UDP_ENABLED) else UdpPublisher(cfg)
    writer = None
    paused = False
    t0 = time.time()
    t = 0.0
    out = None

    print(__doc__)
    try:
        while True:
            loop_start = time.time()
            if not paused:
                if sim is not None:
                    sim.step(cfg.SIM_DT)
                    frame = sim.render()
                    t = sim.t
                else:
                    frame = camera.read()
                    if frame is None:
                        print("Kein Kamerabild")
                        break
                    t = time.time() - t0

                detections = detector.detect(frame)
                has_h = mapper.update(detections)
                if has_h:
                    tracker.update(detections, mapper, t)
                    task.step(tracker, t)
                    logger.step(t, task, tracker)
                    if udp:
                        udp.publish(tracker, task, t)
                else:
                    robot.set_motion("stop")

                cam = draw_camera_overlay(cfg, frame, detections, mapper, tracker, task, t)
                extra = []
                if sim is not None:
                    extra.append(f"Sim: Kollisionen {sim.collisions}")
                if args.mode == "real":
                    extra.append(f"Homographie {'fixiert' if mapper.locked else 'live'} (Taste l)")
                out = compose(cam, draw_map(cfg, tracker, task, t), task, t, extra)
                if args.record:
                    if writer is None:
                        h, w = out.shape[:2]
                        writer = cv2.VideoWriter(logger.base + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"),
                                                 1.0 / cfg.SIM_DT if sim else 15.0, (w, h))
                    writer.write(out)

            if out is not None:
                cv2.imshow("Sokoban Petoi", out)
            if sim is not None:
                wait_ms = max(1, int((cfg.SIM_DT / args.speed - (time.time() - loop_start)) * 1000))
            else:
                wait_ms = 1
            key = cv2.waitKey(wait_ms) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                paused = not paused
            if key == ord("s") and out is not None:
                fn = logger.base + f"_shot_{t:.1f}.png"
                cv2.imwrite(fn, out)
                print("Screenshot:", fn)
            if key == ord("l"):
                mapper.locked = not mapper.locked
            if key == ord("r"):
                if sim is not None:
                    sim.load(sim.random_scenario())
                tracker = WorldTracker(cfg)
                task.reset()
    finally:
        extra = {"collisions": sim.collisions, "ground_truth_stacked": sim.ground_truth_success()} if sim else None
        s = logger.summary(t, task, tracker, extra)
        print("Zusammenfassung:", s)
        logger.close()
        if writer is not None:
            writer.release()
        robot.close()
        if camera is not None:
            camera.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
