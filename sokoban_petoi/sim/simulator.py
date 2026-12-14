"""Simulator: erzeugt ein kuenstliches Kamerabild mit echten ArUco-Markern
und simuliert Petoi, Pocketbot und Zylinder.

Die Bilder laufen durch genau dieselbe Erkennung wie die echte Kamera.
So kann die ganze Pipeline ohne Hardware getestet werden.
"""
import math

import cv2
import numpy as np

from core.detection import get_dictionary


def marker_world_corners(x, y, theta_deg, size):
    """Ecken eines Markers (oben-links, oben-rechts, unten-rechts, unten-links).
    Die obere Kante zeigt in Richtung theta."""
    th = math.radians(theta_deg)
    f = np.array([math.cos(th), math.sin(th)])
    l = np.array([-math.sin(th), math.cos(th)])
    c = np.array([x, y])
    h = size / 2.0
    return np.array([c + h * f + h * l, c + h * f - h * l,
                     c - h * f - h * l, c - h * f + h * l], np.float32)


class SimWorld:
    def __init__(self, cfg, seed=None, scenario=None):
        self.cfg = cfg
        self.rng = np.random.default_rng(seed)
        self.t = 0.0
        self._setup_camera()
        self._marker_cache = {}
        self.dictionary = get_dictionary(cfg.ARUCO_DICT)
        self.collisions = 0
        self.pushed_by_pocketbot = 0
        self._in_collision = False
        self.motion = "stop"
        self.action = None
        self.action_end = 0.0
        if scenario is None:
            scenario = self.random_scenario()
        self.load(scenario)

    # ----------------------------------------------------------- Szenario
    def random_scenario(self):
        c = self.cfg
        W, H = c.FIELD_W, c.FIELD_H
        r = self.rng
        placed = []

        def sample(min_d, margin):
            for _ in range(2000):
                p = (r.uniform(margin, W - margin), r.uniform(margin, H - margin))
                if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= min_d for q in placed):
                    placed.append(p)
                    return p
            raise RuntimeError("Kein Platz im Feld")

        petoi = sample(0, 25)
        src = sample(55, 30)
        tgt = sample(55, 30)
        pb = sample(40, 25)
        pb2 = sample(30, 25) if c.SIM_POCKETBOT_MOVES else pb
        return {
            "petoi": (petoi[0], petoi[1], r.uniform(-180, 180)),
            "source": src,
            "target": tgt,
            "pocketbot": pb,
            "pocketbot_b": pb2,
        }

    def load(self, sc):
        c = self.cfg
        self.petoi = list(sc["petoi"])
        self.cyl = {
            c.SOURCE_CYLINDER_ID: {"x": sc["source"][0], "y": sc["source"][1], "state": "floor",
                                   "theta": float(self.rng.uniform(-180, 180))},
            c.TARGET_CYLINDER_ID: {"x": sc["target"][0], "y": sc["target"][1], "state": "floor",
                                   "theta": float(self.rng.uniform(-180, 180))},
        }
        self.pb = {"x": sc["pocketbot"][0], "y": sc["pocketbot"][1], "theta": 0.0,
                   "a": sc["pocketbot"], "b": sc.get("pocketbot_b", sc["pocketbot"]), "dir": 1}

    # -------------------------------------------------------------- Kamera
    def _setup_camera(self):
        c = self.cfg
        s, m = c.SIM_PX_PER_CM, c.SIM_MARGIN_PX
        self.img_w = int(c.FIELD_W * s + 2 * m)
        self.img_h = int(c.FIELD_H * s + 2 * m)
        k = 0.04 * self.img_w   # leichte Perspektive (Trapez)
        world = np.float32([[0, 0], [c.FIELD_W, 0], [c.FIELD_W, c.FIELD_H], [0, c.FIELD_H]])
        img = np.float32([[m, self.img_h - m], [self.img_w - m, self.img_h - m],
                          [self.img_w - m - k, m], [m + k, m]])
        self.Hw2i = cv2.getPerspectiveTransform(world, img)

    def w2i(self, pts):
        pts = np.asarray(pts, np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.Hw2i).reshape(-1, 2)

    # --------------------------------------------------------- Roboter-API
    def set_motion(self, cmd):
        if self.action is None:
            self.motion = cmd

    def start_action(self, name):
        self.action = name
        self.motion = "stop"
        self.action_end = self.t + self.cfg.SIM_ACTION_TIME

    def busy(self):
        return self.action is not None

    def close(self):
        pass

    def gripper_xy(self):
        x, y, th = self.petoi
        th = math.radians(th)
        return x + self.cfg.GRIP_OFFSET * math.cos(th), y + self.cfg.GRIP_OFFSET * math.sin(th)

    # ------------------------------------------------------------ Physik
    def _finish_action(self):
        c = self.cfg
        gx, gy = self.gripper_xy()
        if self.action == "grip":
            for cid, cy in self.cyl.items():
                if cy["state"] in ("floor",) and math.hypot(cy["x"] - gx, cy["y"] - gy) <= c.SIM_GRIP_TOL:
                    if self.rng.random() > c.SIM_GRIP_FAIL_PROB:
                        cy["state"] = "carried"
                    break
        elif self.action == "release":
            for cid, cy in self.cyl.items():
                if cy["state"] != "carried":
                    continue
                cy["state"] = "floor"
                for oid, other in self.cyl.items():
                    if oid != cid and other["state"] == "floor" and \
                            math.hypot(other["x"] - gx, other["y"] - gy) <= c.CYLINDER_RADIUS * 0.9:
                        cy["state"] = "stacked"
                        other["state"] = "covered"
                cy["x"], cy["y"] = gx, gy
        self.action = None

    def step(self, dt):
        c = self.cfg
        r = self.rng
        self.t += dt
        if self.action is not None and self.t >= self.action_end:
            self._finish_action()

        x, y, th = self.petoi
        noise = 1.0 + r.normal(0, c.SIM_SPEED_NOISE)
        if self.action is None:
            if self.motion in ("forward", "backward"):
                v = c.SIM_WALK_SPEED * noise * (1 if self.motion == "forward" else -0.6)
                x += v * math.cos(math.radians(th)) * dt
                y += v * math.sin(math.radians(th)) * dt
                th += r.normal(0, c.SIM_DRIFT_DEG_S) * dt * 3
            elif self.motion in ("left", "right"):
                w = c.SIM_TURN_RATE * noise * (1 if self.motion == "left" else -1)
                th += w * dt
                x += r.normal(0, 0.3) * dt
                y += r.normal(0, 0.3) * dt
        x = min(max(x, 5), c.FIELD_W - 5)
        y = min(max(y, 5), c.FIELD_H - 5)
        self.petoi = [x, y, (th + 180) % 360 - 180]

        gx, gy = self.gripper_xy()
        for cy in self.cyl.values():
            if cy["state"] == "carried":
                cy["x"], cy["y"] = gx, gy

        if c.SIM_POCKETBOT_MOVES:
            p = self.pb
            goal = p["b"] if p["dir"] > 0 else p["a"]
            dx, dy = goal[0] - p["x"], goal[1] - p["y"]
            d = math.hypot(dx, dy)
            # Pocketbot weicht aus: haelt an, wenn der Petoi nah vor ihm ist
            ex, ey = x - p["x"], y - p["y"]
            de = math.hypot(ex, ey)
            yield_now = False
            if c.SIM_POCKETBOT_YIELDS and d > 1e-6 and de < 32:
                cosang = (ex * dx + ey * dy) / (de * d + 1e-9)
                yield_now = cosang > 0.3
            if yield_now:
                pass
            elif d < 1.0:
                p["dir"] *= -1
            else:
                s = min(d, c.SIM_POCKETBOT_SPEED * dt)
                p["x"] += dx / d * s
                p["y"] += dy / d * s
                p["theta"] = math.degrees(math.atan2(dy, dx))

        # Kollisionen zaehlen (fuer die Evaluation)
        hit = math.hypot(self.pb["x"] - x, self.pb["y"] - y) < c.ROBOT_RADIUS * 0.8 + 0.5 * math.hypot(*c.POCKETBOT_SIZE) * 0.8
        for cy in self.cyl.values():
            if cy["state"] in ("floor", "covered") and \
                    math.hypot(cy["x"] - x, cy["y"] - y) < c.ROBOT_RADIUS * 0.7 + c.CYLINDER_RADIUS:
                hit = True
        # Nur Kollisionen zaehlen, die der Petoi verursacht (er faehrt auf etwas zu).
        # Wenn der Pocketbot in den stehenden Petoi faehrt, zaehlt das separat.
        if hit:
            obj = self._nearest_obstacle(x, y)
            b = math.degrees(math.atan2(obj[1] - y, obj[0] - x)) - th
            b = (b + 180) % 360 - 180
            caused = (self.motion == "forward" and abs(b) < 90) or \
                     (self.motion == "backward" and abs(b) > 90)
            if not caused:
                if not self._in_collision:
                    self.pushed_by_pocketbot += 1
                self._in_collision = True
                return
        else:
            self._in_collision = False
            return
        if hit and not self._in_collision:
            self.collisions += 1
        self._in_collision = hit

    def _nearest_obstacle(self, x, y):
        cands = [(self.pb["x"], self.pb["y"])] + [
            (cy["x"], cy["y"]) for cy in self.cyl.values() if cy["state"] in ("floor", "covered")]
        return min(cands, key=lambda p: math.hypot(p[0] - x, p[1] - y))

    # ------------------------------------------------------------ Rendern
    def _marker_img(self, mid):
        if mid not in self._marker_cache:
            n = 120
            if hasattr(cv2.aruco, "generateImageMarker"):
                m = cv2.aruco.generateImageMarker(self.dictionary, mid, n)
            else:
                m = cv2.aruco.drawMarker(self.dictionary, mid, n)
            pad = n // 4
            m = cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255)
            self._marker_cache[mid] = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
        return self._marker_cache[mid]

    def _draw_grid(self, img):
        self._line(img, [(10, 10), (10, 130)], (32, 32, 32))
        self._line(img, [(10, 130), (190, 130)], (32, 32, 32))
        self._line(img, [(190, 130), (190, 10)], (32, 32, 32))
        self._line(img, [(190, 10), (10, 10)], (32, 32, 32))
        self._line(img, [(70, 10), (70, 130)], (32, 32, 32))
        self._line(img, [(130, 10), (130, 130)], (32, 32, 32))
        self._line(img, [(10, 70), (190, 70)], (32, 32, 32))

    def _draw_marker(self, img, mid, x, y, th):
        size = self.cfg.MARKER_SIZE_CM * 1.5   # inkl. weissem Rand
        dst = self.w2i(marker_world_corners(x, y, th, size))
        mk = self._marker_img(mid)
        h, w = mk.shape[:2]
        src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
        x0, y0 = np.floor(dst.min(axis=0)).astype(int) - 1
        x1, y1 = np.ceil(dst.max(axis=0)).astype(int) + 1
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, img.shape[1]), min(y1, img.shape[0])
        if x1 <= x0 or y1 <= y0:
            return
        M = cv2.getPerspectiveTransform(src, dst - np.float32([x0, y0]))
        warped = cv2.warpPerspective(mk, M, (x1 - x0, y1 - y0), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.full((h, w), 255, np.uint8), M, (x1 - x0, y1 - y0))
        roi = img[y0:y1, x0:x1]
        roi[mask > 127] = warped[mask > 127]

    def _poly(self, img, pts_world, color):
        p = self.w2i(pts_world).astype(np.int32)
        cv2.fillPoly(img, [p], color, cv2.LINE_AA)

    def _line(self, img, pts_world, color):
        p = self.w2i(pts_world).astype(np.int32)
        cv2.polylines(img, [p], False, color, cv2.LINE_AA)

    def _circle(self, img, x, y, r, color):
        a = np.linspace(0, 2 * np.pi, 24)
        self._poly(img, np.stack([x + r * np.cos(a), y + r * np.sin(a)], 1), color)

    def render(self):
        c = self.cfg
        img = np.full((self.img_h, self.img_w, 3), 70, np.uint8)

        self._poly(img, [(-8, -8), (c.FIELD_W + 8, -8), (c.FIELD_W + 8, c.FIELD_H + 8),
                         (-8, c.FIELD_H + 8)], (220, 220, 220))
        self._draw_grid(img)
        
        for mid, (x, y) in c.CORNER_MARKERS.items():
            self._draw_marker(img, mid, x, y, 90.0)

        # Pocketbot
        p = self.pb
        sx, sy = c.POCKETBOT_SIZE
        self._poly(img, marker_world_corners(p["x"], p["y"], p["theta"], max(sx, sy)), (50, 50, 140))
        self._draw_marker(img, c.ID_POCKETBOT, p["x"], p["y"], p["theta"])

        # Zylinder am Boden
        for cid, cy in self.cyl.items():
            if cy["state"] == "floor":
                self._circle(img, cy["x"], cy["y"], c.CYLINDER_RADIUS * 1.6, (60, 140, 60))
                self._draw_marker(img, cid, cy["x"], cy["y"], cy["theta"])
            elif cy["state"] == "covered":
                self._circle(img, cy["x"], cy["y"], c.CYLINDER_RADIUS * 1.6, (60, 140, 60))

        # Petoi
        x, y, th = self.petoi
        t = math.radians(th)
        f = np.array([math.cos(t), math.sin(t)])
        l = np.array([-math.sin(t), math.cos(t)])
        ctr = np.array([x, y])
        L, W = c.PETOI_LENGTH / 2, c.PETOI_WIDTH / 2
        body = [ctr + L * f + W * l, ctr + L * f - W * l, ctr - L * f - W * l, ctr - L * f + W * l]
        self._poly(img, body, (160, 110, 40))
        g = ctr + c.GRIP_OFFSET * f
        self._poly(img, [ctr + L * f + 2 * l, g + 2 * l, g - 2 * l, ctr + L * f - 2 * l], (40, 40, 40))
        self._draw_marker(img, c.ID_PETOI, x, y, th)

        # gestapelte / getragene Zylinder oben drauf
        for cid, cy in self.cyl.items():
            if cy["state"] in ("carried", "stacked"):
                self._circle(img, cy["x"], cy["y"], c.CYLINDER_RADIUS * 1.6, (60, 170, 60))
                self._draw_marker(img, cid, cy["x"], cy["y"], cy["theta"])

        if c.SIM_IMAGE_NOISE > 0:
            n = self.rng.normal(0, c.SIM_IMAGE_NOISE, img.shape).astype(np.int16)
            img = np.clip(img.astype(np.int16) + n, 0, 255).astype(np.uint8)
        return img

    # ------------------------------------------------------------ Wahrheit
    def ground_truth_success(self):
        c = self.cfg
        s = self.cyl[c.SOURCE_CYLINDER_ID]
        return s["state"] == "stacked"
