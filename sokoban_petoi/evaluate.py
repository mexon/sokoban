"""
Automatische Evaluation in der Simulation.

Fuehrt N Durchlaeufe mit zufaelligen Startpositionen aus (ohne Fenster)
und speichert die Ergebnisse in results/evaluation.csv.

    python evaluate.py --runs 20
    python evaluate.py --runs 10 --no-pocketbot-motion
"""
import argparse
import csv
import os
import statistics

import cv2

import config as cfg
from core.detection import MarkerDetector
from core.logger import RunLogger
from core.mapping import WorldMapper, WorldTracker
from core.task import SokobanTask
from core.visualize import compose, draw_camera_overlay, draw_map
from sim.simulator import SimWorld


def run_trial(seed, save_dir, max_time):
    sim = SimWorld(cfg, seed=seed)
    start = list(sim.petoi)
    detector = MarkerDetector(cfg.ARUCO_DICT)
    mapper = WorldMapper(cfg)
    tracker = WorldTracker(cfg)
    logger = RunLogger(cfg, out_dir=save_dir, name=f"trial_{seed:03d}")
    task = SokobanTask(cfg, sim, logger)
    snap_saved = False
    detections = {}
    while sim.t < max_time and not task.finished:
        sim.step(cfg.SIM_DT)
        frame = sim.render()
        detections = detector.detect(frame)
        if mapper.update(detections):
            tracker.update(detections, mapper, sim.t)
            task.step(tracker, sim.t)
            logger.step(sim.t, task, tracker)
        if not snap_saved and task.state == "NAV_PICK":
            img = compose(draw_camera_overlay(cfg, frame, detections, mapper, tracker, task, sim.t),
                          draw_map(cfg, tracker, task, sim.t), task, sim.t)
            cv2.imwrite(os.path.join(save_dir, f"trial_{seed:03d}_plan.png"), img)
            snap_saved = True
    frame = sim.render()
    img = compose(draw_camera_overlay(cfg, frame, detector.detect(frame), mapper, tracker, task, sim.t),
                  draw_map(cfg, tracker, task, sim.t), task, sim.t)
    cv2.imwrite(os.path.join(save_dir, f"trial_{seed:03d}_end.png"), img)
    s = logger.summary(sim.t, task, tracker,
                       {"collisions": sim.collisions, "ground_truth_stacked": sim.ground_truth_success()})
    logger.close()
    rates = tracker.detection_rates()
    return {
        "seed": seed,
        "start_x": round(start[0], 1), "start_y": round(start[1], 1), "start_theta": round(start[2], 1),
        "result": task.state if task.finished else "TIMEOUT",
        "ground_truth_stacked": sim.ground_truth_success(),
        "duration_s": s["duration_s"],
        "replans": task.replans,
        "attempts": task.attempts,
        "collisions": sim.collisions,
        "safety_stops": task.safety_stops,
        "hit_by_pocketbot": sim.pushed_by_pocketbot,
        "det_petoi": round(rates.get(cfg.ID_PETOI, 0), 3),
        "det_pocketbot": round(rates.get(cfg.ID_POCKETBOT, 0), 3),
        "det_source": round(rates.get(cfg.SOURCE_CYLINDER_ID, 0), 3),
        "reason": task.result_reason,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--seed0", type=int, default=1)
    ap.add_argument("--max-time", type=float, default=cfg.TASK_TIMEOUT)
    ap.add_argument("--no-pocketbot-motion", action="store_true")
    ap.add_argument("--grip-fail", type=float, default=None, help="Fehlerwahrscheinlichkeit beim Greifen")
    args = ap.parse_args()
    if args.no_pocketbot_motion:
        cfg.SIM_POCKETBOT_MOVES = False
    if args.grip_fail is not None:
        cfg.SIM_GRIP_FAIL_PROB = args.grip_fail

    out_dir = "results"
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    for k in range(args.runs):
        seed = args.seed0 + k
        print(f"\n===== Durchlauf {k + 1}/{args.runs} (seed {seed}) =====")
        r = run_trial(seed, out_dir, args.max_time)
        print(f"-> {r['result']}  ({r['duration_s']} s, Replans {r['replans']}, "
              f"Versuche {r['attempts']}, Kollisionen {r['collisions']})")
        rows.append(r)

    path = os.path.join(out_dir, "evaluation.csv")
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    ok = [r for r in rows if r["result"] == "SUCCESS"]
    correct = sum(1 for r in rows if (r["result"] == "SUCCESS") == r["ground_truth_stacked"])
    print("\n================ ERGEBNIS ================")
    print(f"Erfolgsrate:            {len(ok)}/{len(rows)} = {100 * len(ok) / len(rows):.0f} %")
    print(f"Status korrekt erkannt: {correct}/{len(rows)}")
    if ok:
        print(f"Dauer (Erfolg):         {statistics.mean(r['duration_s'] for r in ok):.1f} s im Mittel")
    print(f"Replans gesamt:         {sum(r['replans'] for r in rows)}")
    print(f"Kollisionen (Petoi):    {sum(r['collisions'] for r in rows)}")
    print(f"Pocketbot fuhr in Petoi:{sum(r['hit_by_pocketbot'] for r in rows)}")
    print(f"Sicherheitsstopps:      {sum(r['safety_stops'] for r in rows)}")
    print(f"Erkennungsrate Petoi:   {statistics.mean(r['det_petoi'] for r in rows) * 100:.1f} %")
    print(f"Erkennungsrate Pocketb.:{statistics.mean(r['det_pocketbot'] for r in rows) * 100:.1f} %")
    print(f"Ergebnisse gespeichert: {path}")


if __name__ == "__main__":
    main()
