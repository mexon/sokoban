"""
Petoi rescue on the rail grid  (German / Ostfalia part of Assignment 3)
=====================================================================

The Pocketbots solve the Sokoban puzzle by pushing. When a cylinder is stuck
(e.g. on the edge or in a corner), the Petoi picks it up and places it on
another rail node. This script does exactly that, with the real camera and
the real Petoi, or in simulation.

Rail coordinates are the same as in Yorick's solver (playground_bfs.py):
half a junction spacing, (0,0) top left of the portrait layout, x 0..6, y 0..8.

Simulation (no hardware):
    python petoi_rescue.py --sim --from 0,0 --to 2,1
    python petoi_rescue.py --sim --eval 10            # evaluation, random starts
Real hardware:
    python petoi_rescue.py --camera 0 --cylinder 20 --to 2,1              # dry run
    python petoi_rescue.py --camera 0 --port COM5 --from 0,0 --to 2,1
Server (the solver sends commands over UDP, see README_GERMAN_PART.md):
    python petoi_rescue.py --camera 0 --port COM5 --server
    python petoi_rescue.py --sim --server

Keys: q = quit, space = pause, s = screenshot, l = unlock/lock homography
"""
import argparse
import csv
import json
import math
import os
import random
import socket
import statistics
import time

import cv2
import numpy as np

import config as cfg
import playground_scale as scale
from core.controller import WaypointFollower
from core.detection import MarkerDetector
from core.interface import UdpPublisher
from core.logger import RunLogger
from core.mapping import ObjectPose, WorldMapper, WorldTracker
from core.planner import build_grid, plan_path
from core.task import SokobanTask
from core.visualize import compose, draw_camera_overlay, draw_map
from playground_bfs import HOME, RAILS
from sim.simulator import SimWorld

VIRTUAL_TARGET = -1     # empty rail node, inserted into the map as target


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------
def rail_to_cm(p):
    return scale.world(tuple(p))


def cm_to_rail(x, y):
    return min(RAILS, key=lambda r: math.dist(rail_to_cm(r), (x, y)))


def is_junction(r):
    return r[0] % 2 == 0 and r[1] % 2 == 0


def setup_geometry(c):
    """Use the playground dimensions (10 cm grid) for the whole system."""
    scale.configure(c)
    c.SIM_PX_PER_CM = 11
    c.SIM_POCKETBOT_MOVES = False          # Pocketbots wait while the Petoi works
    c.TARGET_CYLINDER_ID = VIRTUAL_TARGET
    c.PITCH_CM = scale.PITCH
    c.POCKETBOT_EXTRA_MARGIN = 3.0      # small field: only a little extra room
    c.SAFETY_LOOKAHEAD = 2.5            # Petoi overshoots ~1-2 cm when it stops
    corners = [rail_to_cm(r) for r in ((0, 0), (6, 0), (6, 8), (0, 8))]
    xs, ys = [p[0] for p in corners], [p[1] for p in corners]
    o = c.CORNER_OFFSET_CM
    x0, x1, y0, y1 = min(xs) - o, max(xs) + o, min(ys) - o, max(ys) + o
    c.CORNER_MARKERS = {40: (x0, y0), 41: (x1, y0), 42: (x1, y1), 43: (x0, y1)}


def parse_rail(text):
    a, b = (int(v) for v in text.split(","))
    if (a, b) not in RAILS:
        raise SystemExit(f"{text} is not a rail position (x 0..6, y 0..8, on a line)")
    return a, b


# ---------------------------------------------------------------------------
# Simulation world for the rescue task
# ---------------------------------------------------------------------------
class RescueSim(SimWorld):
    """Simulated camera + Petoi on the rail grid. Marker sizes per object type."""

    def __init__(self, c, scenario):
        c.SOURCE_CYLINDER_ID = scenario["source_id"]
        super().__init__(c, scenario=scenario)
        self.cyl.pop(c.TARGET_CYLINDER_ID, None)
        for cid, node in scenario.get("others", {}).items():
            x, y = rail_to_cm(node)
            self.cyl[cid] = {"x": x, "y": y, "state": "floor", "theta": float(self.rng.uniform(-180, 180))}
        if scenario.get("pocketbot") is None:
            self.pb.update(x=-50.0, y=-50.0)       # off the field

    def _draw_marker(self, img, mid, x, y, th):
        c = self.cfg
        typ = ("petoi" if mid == c.ID_PETOI else "pocketbot" if mid == c.ID_POCKETBOT
               else "cylinder" if mid in c.CYLINDER_IDS else "corner")
        old = c.MARKER_SIZE_CM
        c.MARKER_SIZE_CM = c.MARKER_SIZES[typ]
        try:
            super()._draw_marker(img, mid, x, y, th)
        finally:
            c.MARKER_SIZE_CM = old

    def _poly(self, img, pts_world, color):
        super()._poly(img, pts_world, color)
        if color == (190, 190, 185):
            # the field was just painted: draw the printed rail grid on it,
            # below all robots and cylinders
            for r in RAILS:
                for d in ((1, 0), (0, 1)):
                    q = (r[0] + d[0], r[1] + d[1])
                    if q in RAILS:
                        a, b = self.w2i([rail_to_cm(r), rail_to_cm(q)]).astype(int)
                        cv2.line(img, tuple(a), tuple(b), (40, 40, 40), 2, cv2.LINE_AA)

    def placed_ok(self, cid, dst):
        o = self.cyl[cid]
        return o["state"] == "floor" and math.dist((o["x"], o["y"]), rail_to_cm(dst)) <= self.cfg.STACK_TOL


def random_scenario(rng, n_others=1, with_pocketbot=True):
    edge = [r for r in RAILS if is_junction(r) and (r[0] in (0, 6) or r[1] in (0, 8))]
    inner = [r for r in RAILS if is_junction(r) and 0 < r[0] < 6 and 0 < r[1] < 8]
    src = rng.choice(edge)
    dst = rng.choice(inner)
    used = {src, dst}
    free = [r for r in RAILS if is_junction(r) and r not in used
            and min(abs(r[0] - u[0]) + abs(r[1] - u[1]) for u in used) >= 4]
    rng.shuffle(free)
    others = {}
    for k in range(n_others):
        if free:
            others[21 + k] = free.pop()
    pb = free.pop() if (with_pocketbot and free) else None
    # Petoi starts somewhere outside the printed grid
    c = cfg
    while True:
        x = rng.uniform(15, c.FIELD_W - 15)
        y = rng.uniform(15, c.FIELD_H - 15)
        gx = [rail_to_cm(r) for r in ((0, 0), (6, 8))]
        inside = (min(p[0] for p in gx) - 16 < x < max(p[0] for p in gx) + 16 and
                  min(p[1] for p in gx) - 16 < y < max(p[1] for p in gx) + 16)
        near_corner = any(math.dist((x, y), p) < 22 for p in c.CORNER_MARKERS.values())
        if not inside and not near_corner:
            break
    return {
        "petoi": (x, y, rng.uniform(-180, 180)),
        "source_id": 20,
        "source": rail_to_cm(src),
        "target": (0.0, 0.0),
        "pocketbot": rail_to_cm(pb) if pb else None,
        "others": others,
        "src_rail": src,
        "dst_rail": dst,
        "pb_rail": pb,
    }


def fix_pocketbot(scenario):
    """SimWorld.load needs a pocketbot position; use a parking spot if none."""
    s = dict(scenario)
    if s["pocketbot"] is None:
        s["pocketbot"] = (-50.0, -50.0)
        s["pocketbot_b"] = (-50.0, -50.0)
    return s


# ---------------------------------------------------------------------------
# Runner: camera -> tracker -> task -> Petoi
# ---------------------------------------------------------------------------
class RescueRunner:
    def __init__(self, c, robot, sim=None, camera=None, show=True, logger=None, record=False):
        self.c = c
        self.robot = robot
        self.sim = sim
        self.camera = camera
        self.show = show
        self.detector = MarkerDetector(c.ARUCO_DICT)
        self.mapper = WorldMapper(c)
        self.tracker = WorldTracker(c)
        self.logger = logger
        self.udp = UdpPublisher(c) if c.UDP_ENABLED else None
        self.t0 = time.time()
        self.t = 0.0
        self.frame = None
        self.detections = {}
        self.dst = None
        self.task = None
        self.paused = False
        self.quit = False
        self.record = record
        self.writer = None
        self.last_img = None

    # -- one camera frame -------------------------------------------------
    def tick(self):
        if self.sim is not None:
            self.sim.step(self.c.SIM_DT)
            self.frame = self.sim.render()
            self.t = self.sim.t
        else:
            self.frame = self.camera.read()
            if self.frame is None:
                raise SystemExit("No camera image")
            self.t = time.time() - self.t0
        self.detections = self.detector.detect(self.frame)
        if self.mapper.update(self.detections) and not self.mapper.locked:
            # Lock once: the Petoi will cover corner markers while walking
            self.mapper.locked = True
            print("Homography found and locked (press l to unlock)")
        if self.mapper.H is not None:
            self.tracker.update(self.detections, self.mapper, self.t)
            if self.udp:
                self.udp.publish(self.tracker, self.task or _Idle(), self.t)
        return self.mapper.H is not None

    # -- drawing ------------------------------------------------------------
    def draw(self, status_task):
        if self.mapper.H is None:
            img = self.frame.copy()
            cv2.putText(img, "Corner markers 40-43 not found", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            return img
        cam = draw_camera_overlay(self.c, self.frame, self.detections, self.mapper, self.tracker, status_task, self.t)
        for r in RAILS:
            if is_junction(r):
                p = self.mapper.world_to_img([rail_to_cm(r)])[0].astype(int)
                cv2.circle(cam, tuple(p), 3, (120, 120, 120), -1)
        if self.dst is not None:
            p = self.mapper.world_to_img([rail_to_cm(self.dst)])[0].astype(int)
            cv2.circle(cam, tuple(p), 14, (255, 0, 255), 2)
            cv2.putText(cam, f"drop {self.dst}", (p[0] + 16, p[1] + 5), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 0, 255), 1)
        extra = [f"Mode: {'simulation' if self.sim is not None else 'real camera'}"]
        if self.sim is not None:
            extra.append(f"Sim collisions caused by Petoi: {self.sim.collisions}")
        return compose(cam, draw_map(self.c, self.tracker, status_task, self.t), status_task, self.t, extra)

    def show_frame(self, status_task):
        img = self.draw(status_task)
        self.last_img = img
        if self.record:
            if self.writer is None:
                os.makedirs("logs", exist_ok=True)
                fn = time.strftime("logs/rescue_%Y%m%d_%H%M%S.mp4")
                h, w = img.shape[:2]
                self.writer = cv2.VideoWriter(fn, cv2.VideoWriter_fourcc(*"mp4v"), 10, (w, h))
                print("Recording", fn)
            self.writer.write(img)
        if not self.show:
            return
        cv2.imshow("Petoi rescue", img)
        key = cv2.waitKey(1 if self.sim is None else 20) & 0xFF
        if key == ord("q"):
            self.quit = True
        elif key == ord(" "):
            self.paused = not self.paused
        elif key == ord("l"):
            self.mapper.locked = not self.mapper.locked
        elif key == ord("s"):
            os.makedirs("logs", exist_ok=True)
            fn = f"logs/rescue_shot_{self.t:.1f}.png"
            cv2.imwrite(fn, img)
            print("Screenshot", fn)

    # -- find the cylinder that stands on a rail node ------------------------
    def cylinder_at(self, node):
        x, y = rail_to_cm(node)
        best = None
        for o in self.tracker.objects.values():
            if o.type == "cylinder" and o.id != VIRTUAL_TARGET:
                d = math.dist((o.x, o.y), (x, y))
                if d < self.c.PITCH_CM * 0.4 and (best is None or d < best[0]):
                    best = (d, o.id)
        return best[1] if best else None

    def warm_up(self, seconds=1.0):
        end = self.t + seconds
        while (self.t < end or self.mapper.H is None) and not self.quit:
            self.tick()
            self.show_frame(_Idle())

    # -- the actual rescue --------------------------------------------------
    def rescue(self, dst, cylinder_id=None, src=None):
        """Pick cylinder (by id or by rail node) and place it on rail node dst."""
        c = self.c
        if cylinder_id is None:
            self.warm_up(1.0)
            cylinder_id = self.cylinder_at(src)
            if cylinder_id is None:
                return {"status": "FAILED", "reason": f"no cylinder at {src}"}
        c.SOURCE_CYLINDER_ID = cylinder_id
        self.warm_up(0.5)
        tx, ty = rail_to_cm(dst)
        for o in self.tracker.objects.values():
            if o.id not in (cylinder_id, c.ID_PETOI, VIRTUAL_TARGET) and o.type != "corner" \
                    and math.dist((o.x, o.y), (tx, ty)) < c.PITCH_CM * 0.4:
                return {"status": "FAILED", "cylinder": cylinder_id, "to": list(dst),
                        "reason": f"target node occupied by {o.type} {o.id}", "duration_s": 0.0,
                        "replans": 0, "attempts": 0, "safety_stops": 0}
        self.dst = dst
        task = SokobanTask(c, self.robot, self.logger)
        self.task = task
        tx, ty = rail_to_cm(dst)
        t_start = self.t
        print(f"Rescue: cylinder {cylinder_id} -> rail {dst} = ({tx:.1f}, {ty:.1f}) cm")
        while not task.finished and not self.quit:
            if self.paused:
                self.show_frame(task)
                continue
            if not self.tick():
                self.robot.set_motion("stop")
                self.show_frame(task)
                continue
            # the empty drop node is a virtual "target cylinder"
            self.tracker.objects[VIRTUAL_TARGET] = ObjectPose(VIRTUAL_TARGET, "cylinder", tx, ty, 0.0, self.t)
            task.step(self.tracker, self.t)
            if self.logger:
                self.logger.step(self.t, task, self.tracker)
            self.show_frame(task)
        self.tracker.objects.pop(VIRTUAL_TARGET, None)
        self.robot.set_motion("stop")
        result = {
            "status": task.state if task.finished else "ABORTED",
            "cylinder": cylinder_id,
            "to": list(dst),
            "reason": task.result_reason,
            "duration_s": round(self.t - t_start, 1),
            "replans": task.replans,
            "attempts": task.attempts,
            "safety_stops": task.safety_stops,
        }
        cyl = self.tracker.get(cylinder_id, self.t, 2.0)
        if cyl is not None:
            result["placement_error_cm"] = round(math.dist((cyl.x, cyl.y), (tx, ty)), 2)
        if task.state == "SUCCESS" and c.RETURN_HOME and not self.quit:
            result["home"] = self.return_home(task)
        self.dst = None
        return result

    def return_home(self, task):
        """Walk to the parking spot so the Pocketbots can continue."""
        c = self.c
        home = rail_to_cm(HOME)
        petoi = self.tracker.get(c.ID_PETOI, self.t, c.LOST_TIMEOUT)
        if petoi is None:
            return False
        grid = build_grid(c, task._obstacles(self.tracker), c.ROBOT_RADIUS)
        path = plan_path(grid, (petoi.x, petoi.y), home, c.ROBOT_RADIUS + 4)
        if not path:
            return False
        task.path = path
        task.state = "RETURN_HOME"
        follower = WaypointFollower(c, path)
        start = self.t
        while not follower.done and self.t - start < 90 and not self.quit:
            self.tick()
            petoi = self.tracker.get(c.ID_PETOI, self.t, c.LOST_TIMEOUT)
            cmd = follower.step(petoi) if petoi else "stop"
            task.motion = cmd
            self.robot.set_motion(cmd)
            self.show_frame(task)
        self.robot.set_motion("stop")
        task.path = []
        task.state = "SUCCESS"
        return follower.done

    def close(self):
        if self.writer is not None:
            self.writer.release()
        self.robot.close()
        if self.camera is not None:
            self.camera.release()
        if self.show:
            cv2.destroyAllWindows()


class _Idle:
    """Placeholder task for drawing / publishing while no rescue runs."""
    state = "IDLE"
    status_text = "Waiting for command"
    replans = attempts = safety_stops = 0
    motion = "stop"
    path = []
    goal_pose = None
    grid = None
    target_xy = None
    result_reason = ""


# ---------------------------------------------------------------------------
# UDP command server (for the Sokoban solver)
# ---------------------------------------------------------------------------
def serve(runner):
    """Commands (JSON over UDP to port RESCUE_CMD_PORT):
        {"cmd": "rescue", "from": [0, 0], "to": [2, 1]}
        {"cmd": "rescue", "cylinder": 20, "to": [2, 1]}
        {"cmd": "ping"}
    Reply (to the sender address, or to "reply_port" if given):
        {"status": "SUCCESS", "cylinder": 20, "to": [2, 1], ...}
    """
    c = runner.c
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", c.RESCUE_CMD_PORT))
    sock.setblocking(False)
    print(f"Waiting for rescue commands on UDP port {c.RESCUE_CMD_PORT} ...")
    while not runner.quit:
        runner.tick()
        runner.show_frame(_Idle())
        try:
            data, addr = sock.recvfrom(65535)
        except BlockingIOError:
            continue
        try:
            msg = json.loads(data.decode())
        except ValueError:
            continue
        reply_to = (addr[0], int(msg.get("reply_port", addr[1])))
        if msg.get("cmd") == "ping":
            sock.sendto(json.dumps({"status": "READY"}).encode(), reply_to)
            continue
        if msg.get("cmd") != "rescue" or "to" not in msg:
            sock.sendto(json.dumps({"status": "ERROR", "reason": "unknown command"}).encode(), reply_to)
            continue
        dst = tuple(msg["to"])
        src = tuple(msg["from"]) if "from" in msg else None
        res = runner.rescue(dst, cylinder_id=msg.get("cylinder"), src=src)
        print("Result:", res)
        sock.sendto(json.dumps(res).encode(), reply_to)


# ---------------------------------------------------------------------------
# Evaluation in simulation
# ---------------------------------------------------------------------------
def evaluate(n, seed0, show, record):
    rows = []
    os.makedirs("results", exist_ok=True)
    for k in range(n):
        seed = seed0 + k
        rng = random.Random(seed)
        sc = random_scenario(rng, n_others=1, with_pocketbot=True)
        sim = RescueSim(cfg, fix_pocketbot(sc))
        logger = RunLogger(cfg, out_dir="results", name=f"rescue_{seed:03d}")
        runner = RescueRunner(cfg, sim, sim=sim, show=show, logger=logger, record=record)
        res = runner.rescue(sc["dst_rail"], cylinder_id=20)
        if runner.last_img is not None:
            cv2.imwrite(f"results/rescue_{seed:03d}_end.png", runner.last_img)
        logger.close()
        row = {
            "seed": seed,
            "petoi_start": "%.0f,%.0f,%.0f" % sc["petoi"],
            "from": "%d,%d" % sc["src_rail"],
            "to": "%d,%d" % sc["dst_rail"],
            "pocketbot": "%d,%d" % sc["pb_rail"] if sc["pb_rail"] else "",
            "status": res["status"],
            "ground_truth_ok": sim.placed_ok(20, sc["dst_rail"]),
            "duration_s": res["duration_s"],
            "placement_error_cm": res.get("placement_error_cm", ""),
            "replans": res["replans"],
            "attempts": res["attempts"],
            "safety_stops": res["safety_stops"],
            "collisions": sim.collisions,
            "returned_home": res.get("home", ""),
            "reason": res["reason"],
        }
        rates = runner.tracker.detection_rates()
        for mid, name in ((cfg.ID_PETOI, "det_petoi"), (cfg.ID_POCKETBOT, "det_pocketbot"), (20, "det_cyl")):
            row[name] = round(rates.get(mid, 0.0), 3)
        print(f"[{k + 1}/{n}] {row['from']} -> {row['to']}: {row['status']} "
              f"({row['duration_s']} s, error {row['placement_error_cm']} cm, replans {row['replans']})")
        rows.append(row)
        if runner.quit:
            break
        if show:
            cv2.destroyAllWindows()
    fn = "results/rescue_evaluation.csv"
    with open(fn, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    ok = [r for r in rows if r["status"] == "SUCCESS"]
    agree = sum(1 for r in rows if (r["status"] == "SUCCESS") == r["ground_truth_ok"])
    errs = [r["placement_error_cm"] for r in ok if r["placement_error_cm"] != ""]
    print("\n============ RESCUE EVALUATION ============")
    print(f"Success rate:          {len(ok)}/{len(rows)} = {100 * len(ok) / len(rows):.0f} %")
    print(f"Status matches truth:  {agree}/{len(rows)}")
    if ok:
        print(f"Mean duration:         {statistics.mean(r['duration_s'] for r in ok):.1f} s")
    if errs:
        print(f"Placement error:       mean {statistics.mean(errs):.2f} cm, max {max(errs):.2f} cm")
    print(f"Replans / retries:     {sum(r['replans'] for r in rows)} / {sum(r['attempts'] for r in rows)}")
    print(f"Collisions by Petoi:   {sum(r['collisions'] for r in rows)}")
    print(f"Detection Petoi/Pocketbot/cylinder: "
          f"{100 * statistics.mean(r['det_petoi'] for r in rows):.1f} / "
          f"{100 * statistics.mean(r['det_pocketbot'] for r in rows):.1f} / "
          f"{100 * statistics.mean(r['det_cyl'] for r in rows):.1f} %")
    print("Saved:", fn)
    return rows


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="simulation instead of camera + Petoi")
    ap.add_argument("--camera", type=int, default=cfg.CAMERA_INDEX)
    ap.add_argument("--port", default=cfg.PETOI_PORT, help="serial port of the Petoi (none = dry run)")
    ap.add_argument("--cylinder", type=int, help="marker ID of the cylinder to pick")
    ap.add_argument("--from", dest="src", help="rail node of the cylinder, e.g. 0,0")
    ap.add_argument("--to", help="rail node to place it on, e.g. 2,1")
    ap.add_argument("--server", action="store_true", help="wait for UDP commands from the solver")
    ap.add_argument("--eval", type=int, default=0, help="run N simulated rescues (random starts)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--record", action="store_true")
    args = ap.parse_args()

    setup_geometry(cfg)
    if args.eval:
        evaluate(args.eval, args.seed, not args.headless, args.record)
        return

    sim = camera = None
    if args.sim:
        rng = random.Random(args.seed)
        sc = random_scenario(rng)
        if args.src:
            sc["src_rail"] = parse_rail(args.src)
            sc["source"] = rail_to_cm(sc["src_rail"])
            sc["others"] = {k: v for k, v in sc["others"].items() if v != sc["src_rail"]}
        sim = RescueSim(cfg, fix_pocketbot(sc))
        robot = sim
    else:
        from main import RealCamera
        camera = RealCamera(args.camera)
        if args.port:
            from robot.petoi import PetoiRobot
            robot = PetoiRobot(cfg, args.port)
        else:
            from robot.petoi import DryRunRobot
            robot = DryRunRobot(cfg)

    logger = RunLogger(cfg, name=time.strftime("rescue_%Y%m%d_%H%M%S"))
    runner = RescueRunner(cfg, robot, sim=sim, camera=camera, show=not args.headless,
                          logger=logger, record=args.record)
    try:
        if args.server:
            serve(runner)
        else:
            if not args.to:
                raise SystemExit("--to is required (or use --server / --eval)")
            dst = parse_rail(args.to)
            src = parse_rail(args.src) if args.src else None
            if args.cylinder is None and src is None:
                if sim is None:
                    raise SystemExit("give --cylinder ID or --from node")
                args.cylinder = 20
            res = runner.rescue(dst, cylinder_id=args.cylinder, src=src)
            print("Result:", json.dumps(res))
            if runner.show and not runner.quit:
                print("Press any key in the window to close")
                cv2.imshow("Petoi rescue", runner.last_img)
                cv2.waitKey(0)
    finally:
        logger.close()
        runner.close()


if __name__ == "__main__":
    main()
