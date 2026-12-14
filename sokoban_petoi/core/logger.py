"""Logging aller Positionen und Ereignisse als CSV (fuer die Evaluation)."""
import csv
import json
import os
import time


class RunLogger:
    def __init__(self, cfg, out_dir="logs", name=None):
        self.cfg = cfg
        os.makedirs(out_dir, exist_ok=True)
        name = name or time.strftime("run_%Y%m%d_%H%M%S")
        self.base = os.path.join(out_dir, name)
        self.f_pos = open(self.base + "_positions.csv", "w", newline="")
        self.w_pos = csv.writer(self.f_pos)
        self.w_pos.writerow(["t", "state", "cmd", "petoi_x", "petoi_y", "petoi_theta",
                             "source_x", "source_y", "target_x", "target_y",
                             "pocketbot_x", "pocketbot_y", "visible_ids"])
        self.f_ev = open(self.base + "_events.csv", "w", newline="")
        self.w_ev = csv.writer(self.f_ev)
        self.w_ev.writerow(["t", "state", "event"])

    def event(self, t, state, msg):
        self.w_ev.writerow([f"{t:.2f}", state, msg])
        self.f_ev.flush()
        print(f"[{t:7.2f}s] {msg}")

    def step(self, t, task, tracker):
        c = self.cfg

        def xy(mid):
            o = tracker.get(mid, t, 0.3)
            return (f"{o.x:.1f}", f"{o.y:.1f}") if o else ("", "")

        p = tracker.get(c.ID_PETOI, t, 0.3)
        vis = " ".join(str(o.id) for o in tracker.visible(t))
        self.w_pos.writerow([f"{t:.2f}", task.state, task.motion,
                             f"{p.x:.1f}" if p else "", f"{p.y:.1f}" if p else "",
                             f"{p.theta:.1f}" if p else "",
                             *xy(c.SOURCE_CYLINDER_ID), *xy(c.TARGET_CYLINDER_ID),
                             *xy(c.ID_POCKETBOT), vis])

    def summary(self, t, task, tracker, extra=None):
        s = {
            "result": task.state,
            "reason": task.result_reason,
            "duration_s": round(t - (task.t_start or 0), 2),
            "replans": task.replans,
            "attempts": task.attempts,
            "safety_stops": task.safety_stops,
            "detection_rate": {str(k): round(v, 3) for k, v in tracker.detection_rates().items()},
        }
        if extra:
            s.update(extra)
        with open(self.base + "_summary.json", "w") as f:
            json.dump(s, f, indent=2)
        return s

    def close(self):
        self.f_pos.close()
        self.f_ev.close()
