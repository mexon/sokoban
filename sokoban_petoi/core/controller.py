"""Einfache Regler fuer den Petoi: Wegpunkte abfahren, ausrichten, anfahren.

Der Petoi kennt keine stufenlose Geschwindigkeit, sondern nur Gangarten.
Deshalb liefern die Regler diskrete Befehle:
'forward', 'backward', 'left', 'right', 'stop'.
"""
import math

from .mapping import wrap_deg


def bearing_deg(frm, to):
    return math.degrees(math.atan2(to[1] - frm[1], to[0] - frm[0]))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_segment_distance(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return dist(p, a)
    s = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return dist(p, (ax + s * dx, ay + s * dy))


class HeadingControl:
    """Drehen mit Hysterese, damit der Roboter nicht hin- und herzappelt."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.turning = False

    def command(self, err_deg, forward_cmd="forward"):
        c = self.cfg
        if abs(err_deg) > c.TURN_ENTER_DEG or (self.turning and abs(err_deg) > c.TURN_EXIT_DEG):
            self.turning = True
            return "left" if err_deg > 0 else "right"
        self.turning = False
        return forward_cmd


class WaypointFollower:
    def __init__(self, cfg, path):
        self.cfg = cfg
        self.path = path
        self.idx = 1 if len(path) > 1 else 0
        self.heading = HeadingControl(cfg)

    @property
    def done(self):
        return self.idx >= len(self.path)

    def deviation(self, pos):
        """Abstand der Roboterposition vom aktuellen Pfadsegment."""
        if self.done:
            return 0.0
        a = self.path[max(self.idx - 1, 0)]
        b = self.path[self.idx]
        return point_segment_distance(pos, a, b)

    def step(self, pose):
        if self.done:
            return "stop"
        pos = (pose.x, pose.y)
        last = self.idx == len(self.path) - 1
        tol = self.cfg.FINAL_TOL if last else self.cfg.WAYPOINT_TOL
        while not self.done and dist(pos, self.path[self.idx]) < tol:
            self.idx += 1
            last = self.idx == len(self.path) - 1
            tol = self.cfg.FINAL_TOL if last else self.cfg.WAYPOINT_TOL
        if self.done:
            return "stop"
        err = wrap_deg(bearing_deg(pos, self.path[self.idx]) - pose.theta)
        return self.heading.command(err)


def align_command(cfg, pose, target_deg):
    """Auf der Stelle drehen, bis die Blickrichtung stimmt. None = fertig."""
    err = wrap_deg(target_deg - pose.theta)
    if abs(err) <= cfg.ALIGN_TOL_DEG:
        return None
    return "left" if err > 0 else "right"


def approach_command(cfg, pose, target_xy, stop_dist):
    """Langsam geradeaus auf ein Objekt zulaufen. None = angekommen."""
    pos = (pose.x, pose.y)
    if dist(pos, target_xy) <= stop_dist:
        return None
    err = wrap_deg(bearing_deg(pos, target_xy) - pose.theta)
    if abs(err) > cfg.APPROACH_TURN_DEG:
        return "left" if err > 0 else "right"
    return "forward"


def gripper_point(cfg, pose):
    th = math.radians(pose.theta)
    return pose.x + cfg.GRIP_OFFSET * math.cos(th), pose.y + cfg.GRIP_OFFSET * math.sin(th)
