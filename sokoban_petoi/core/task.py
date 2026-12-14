"""Zustandsautomat fuer die komplette Aufgabe.

WAIT_DETECT -> PLAN_PICK -> NAV_PICK -> ALIGN_PICK -> APPROACH_PICK -> GRIP
-> VERIFY_GRIP -> PLAN_PLACE -> NAV_PLACE -> ALIGN_PLACE -> APPROACH_PLACE
-> RELEASE -> BACK_OFF -> CHECK -> SUCCESS / FAILED
"""
import math

from .mapping import wrap_deg
from .controller import (WaypointFollower, align_command, approach_command,
                         bearing_deg, dist, gripper_point)
from .planner import build_grid, choose_approach, path_blocked

TERMINAL = ("SUCCESS", "FAILED")


class SokobanTask:
    def __init__(self, cfg, robot, logger=None):
        self.cfg = cfg
        self.robot = robot
        self.log = logger
        self.reset()

    # ------------------------------------------------------------------ setup
    def reset(self):
        self.state = "WAIT_DETECT"
        self.t_state = None
        self.t_start = None
        self.stable = 0
        self.follower = None
        self.path = []
        self.goal_pose = None        # (x, y, heading) der Vorposition
        self.grid = None
        self.attempts = 0
        self.replans = 0
        self.last_check = 0.0
        self.target_xy = None
        self.status_text = "Warte auf Marker ..."
        self.result_reason = ""
        self.motion = "stop"
        self.action_started = False
        self.safety_stops = 0
        self._waiting = False
        self._wait_since = 0.0
        self.pb_extra = 0.0

    def _event(self, t, msg):
        if self.log:
            self.log.event(t, self.state, msg)

    def _go(self, t, new_state, msg=""):
        self._event(t, f"{self.state} -> {new_state} {msg}".strip())
        self.state = new_state
        self.t_state = t
        self.action_started = False

    def _move(self, cmd):
        self.motion = cmd
        self.robot.set_motion(cmd)

    @property
    def finished(self):
        return self.state in TERMINAL

    # ---------------------------------------------------------------- helpers
    def _obstacles(self, tracker, exclude=()):
        c = self.cfg
        obs = []
        for o in tracker.objects.values():
            if o.id in exclude or o.type in ("petoi", "corner"):
                continue
            if o.type == "pocketbot":
                r = 0.5 * math.hypot(*c.POCKETBOT_SIZE) + self.pb_extra
            else:
                r = c.CYLINDER_RADIUS
            obs.append((o.x, o.y, r))
        return obs

    def _carrying(self):
        return self.state in ("PLAN_PLACE", "NAV_PLACE", "ALIGN_PLACE", "APPROACH_PLACE")

    def _current_grid(self, tracker):
        c = self.cfg
        if self._carrying():
            return build_grid(c, self._obstacles(tracker, exclude=(c.SOURCE_CYLINDER_ID,)),
                              c.CARRY_RADIUS)
        return build_grid(c, self._obstacles(tracker), c.ROBOT_RADIUS)

    def _plan(self, tracker, petoi, obj_xy, t):
        c = self.cfg
        self.grid = self._current_grid(tracker)
        rad = c.CARRY_RADIUS if self._carrying() else c.ROBOT_RADIUS
        res = choose_approach(self.grid, (petoi.x, petoi.y), obj_xy, c.PRE_APPROACH_DIST,
                              escape_radius=rad + c.SAFETY_MARGIN + 6)
        if res is None:
            return False
        p, heading, path = res
        self.goal_pose = (p[0], p[1], heading)
        self.path = path
        self.follower = WaypointFollower(c, path)
        self.last_check = t
        return True

    def _pocketbot_blocks(self, tracker, petoi, t):
        """True, wenn der Pocketbot zu nah VOR dem Petoi ist (Sicherheitsstopp)."""
        c = self.cfg
        # letzte bekannte Position verwenden: ist der Marker verdeckt
        # (z.B. vom Greifer), nehmen wir vorsichtshalber an, er ist noch da
        pb = tracker.last_known(c.ID_POCKETBOT)
        if pb is None:
            return False
        rad = c.CARRY_RADIUS if self._carrying() else c.ROBOT_RADIUS
        d = dist((petoi.x, petoi.y), (pb.x, pb.y))
        limit = rad + 0.5 * math.hypot(*c.POCKETBOT_SIZE) + c.SAFETY_STOP_MARGIN
        if self._waiting:
            limit += 4.0          # Hysterese: erst weiterfahren, wenn deutlich frei
        ahead = abs(wrap_deg(bearing_deg((petoi.x, petoi.y), (pb.x, pb.y)) - petoi.theta)) \
            < c.SAFETY_STOP_CONE_DEG
        return d < limit and ahead

    def _safety_check(self, tracker, petoi, t):
        if self._pocketbot_blocks(tracker, petoi, t):
            self._move("stop")
            if not self._waiting:
                self.safety_stops += 1
                self._wait_since = t
                self._event(t, "Sicherheitsstopp: Pocketbot zu nah")
            self._waiting = True
            self.status_text = "Pocketbot zu nah - warte"
            return True
        self._waiting = False
        return False

    def _navigate(self, tracker, petoi, t, next_state, replan_state):
        """Pfad abfahren, Abweichung und Blockade pruefen."""
        c = self.cfg
        if t - self.last_check >= c.REPLAN_CHECK_INTERVAL:
            self.last_check = t
            dev = self.follower.deviation((petoi.x, petoi.y))
            grid = self._current_grid(tracker)
            self.grid = grid
            # Bereich direkt um den Roboter ignorieren (dort steht er ja selbst)
            check = grid.copy()
            rad = c.CARRY_RADIUS if self._carrying() else c.ROBOT_RADIUS
            check.clear_circle(petoi.x, petoi.y, rad + c.SAFETY_MARGIN + 6)
            blocked = path_blocked(check, self.follower.path, self.follower.idx)
            if dev > c.REPLAN_DEVIATION or blocked:
                self.replans += 1
                why = f"Abweichung {dev:.0f} cm" if dev > c.REPLAN_DEVIATION else "Pfad blockiert"
                self._move("stop")
                self._go(t, replan_state, f"(Replan: {why})")
                return
        cmd = self.follower.step(petoi)
        if self.follower.done:
            self._move("stop")
            self.pb_extra = 0.0
            self._go(t, next_state)
            return
        if cmd == "forward" and self._safety_check(tracker, petoi, t):
            if t - self._wait_since > c.SAFETY_WAIT_REPLAN:
                self.replans += 1
                self._waiting = False
                self.pb_extra = c.POCKETBOT_EXTRA_MARGIN
                self._go(t, replan_state, "(Replan: Pocketbot blockiert zu lange)")
            return
        if cmd != "forward":
            self._waiting = False
        self._move(cmd)

    def _fail_or_retry(self, t, reason):
        self.attempts += 1
        if self.attempts >= self.cfg.MAX_ATTEMPTS:
            self.result_reason = reason
            self._move("stop")
            self._go(t, "FAILED", reason)
        else:
            self._go(t, "PLAN_PICK", f"(Neuer Versuch: {reason})")

    # ------------------------------------------------------------------- step
    def step(self, tracker, t):
        c = self.cfg
        if self.t_state is None:
            self.t_state = t
        if self.t_start is None:
            self.t_start = t
        if self.finished:
            self._move("stop")
            return

        if t - self.t_start > c.TASK_TIMEOUT:
            self.result_reason = "Zeitlimit"
            self._move("stop")
            self._go(t, "FAILED", "Zeitlimit")
            return

        petoi = tracker.get(c.ID_PETOI, t, c.LOST_TIMEOUT)
        src = tracker.get(c.SOURCE_CYLINDER_ID, t, c.LOST_TIMEOUT)
        tgt_seen = tracker.get(c.TARGET_CYLINDER_ID, t, c.LOST_TIMEOUT)
        if tgt_seen is not None and self.state not in ("RELEASE", "BACK_OFF", "CHECK"):
            self.target_xy = (tgt_seen.x, tgt_seen.y)

        busy_states = ("GRIP", "RELEASE")
        if petoi is None and self.state not in busy_states and self.state != "WAIT_DETECT":
            self._move("stop")
            self.status_text = "Petoi nicht sichtbar - warte"
            return

        s = self.state
        self.status_text = s

        if s == "WAIT_DETECT":
            self._move("stop")
            ok = petoi is not None and src is not None and self.target_xy is not None
            self.stable = self.stable + 1 if ok else 0
            self.status_text = f"Warte auf Petoi/Zylinder/Ziel ({self.stable}/{c.STABLE_FRAMES})"
            if self.stable >= c.STABLE_FRAMES:
                self._go(t, "PLAN_PICK")

        elif s == "PLAN_PICK":
            if src is None:
                self.status_text = "Zylinder nicht sichtbar"
                return
            if self._plan(tracker, petoi, (src.x, src.y), t):
                self._go(t, "NAV_PICK", f"Pfad mit {len(self.path)} Wegpunkten")
            elif t - self.t_state > 5.0:
                self._fail_or_retry(t, "Kein Pfad zum Zylinder")

        elif s == "NAV_PICK":
            self._navigate(tracker, petoi, t, "ALIGN_PICK", "PLAN_PICK")

        elif s == "ALIGN_PICK":
            if src is None:
                return
            cmd = align_command(c, petoi, bearing_deg((petoi.x, petoi.y), (src.x, src.y)))
            if cmd is None:
                self._move("stop")
                self._go(t, "APPROACH_PICK")
            else:
                self._move(cmd)

        elif s == "APPROACH_PICK":
            if src is None:
                self._move("stop")
                return
            d = dist((petoi.x, petoi.y), (src.x, src.y))
            if d > c.PRE_APPROACH_DIST + 15 or t - self.t_state > c.APPROACH_TIMEOUT:
                self._move("stop")
                self._go(t, "PLAN_PICK", "(Anfahrt abgebrochen)")
                return
            cmd = approach_command(c, petoi, (src.x, src.y), c.GRIP_OFFSET + c.APPROACH_STOP_TOL)
            if cmd == "forward" and self._safety_check(tracker, petoi, t):
                return
            if cmd is None:
                self._move("stop")
                self._go(t, "GRIP")
            else:
                self._move(cmd)

        elif s == "GRIP":
            self._move("stop")
            if not self.action_started:
                self.robot.start_action("grip")
                self.action_started = True
            elif not self.robot.busy():
                self._go(t, "VERIFY_GRIP")

        elif s == "VERIFY_GRIP":
            # kurz rueckwaerts laufen: bewegt sich der Zylinder mit, ist er gegriffen
            if t - self.t_state < c.VERIFY_BACKUP_TIME:
                self._move("backward")
                return
            self._move("stop")
            if t - self.t_state < c.VERIFY_BACKUP_TIME + 0.5:
                return
            gp = gripper_point(c, petoi)
            if src is not None and dist(gp, (src.x, src.y)) < c.VERIFY_TOL:
                self._go(t, "PLAN_PLACE", "Griff OK")
            else:
                self.robot.start_action("release")
                self._fail_or_retry(t, "Griff fehlgeschlagen")

        elif s == "PLAN_PLACE":
            if self._plan(tracker, petoi, self.target_xy, t):
                self._go(t, "NAV_PLACE", f"Pfad mit {len(self.path)} Wegpunkten")
            elif t - self.t_state > 5.0:
                self._fail_or_retry(t, "Kein Pfad zum Ziel")

        elif s == "NAV_PLACE":
            if src is not None and dist(gripper_point(c, petoi), (src.x, src.y)) > 2 * c.VERIFY_TOL:
                self._move("stop")
                self._fail_or_retry(t, "Zylinder verloren")
                return
            self._navigate(tracker, petoi, t, "ALIGN_PLACE", "PLAN_PLACE")

        elif s == "ALIGN_PLACE":
            cmd = align_command(c, petoi, bearing_deg((petoi.x, petoi.y), self.target_xy))
            if cmd is None:
                self._move("stop")
                self._go(t, "APPROACH_PLACE")
            else:
                self._move(cmd)

        elif s == "APPROACH_PLACE":
            d = dist((petoi.x, petoi.y), self.target_xy)
            if d > c.PRE_APPROACH_DIST + 15 or t - self.t_state > c.APPROACH_TIMEOUT:
                self._move("stop")
                self._go(t, "PLAN_PLACE", "(Anfahrt abgebrochen)")
                return
            cmd = approach_command(c, petoi, self.target_xy, c.GRIP_OFFSET + c.APPROACH_STOP_TOL)
            if cmd == "forward" and self._safety_check(tracker, petoi, t):
                return
            if cmd is None:
                self._move("stop")
                self._go(t, "RELEASE")
            else:
                self._move(cmd)

        elif s == "RELEASE":
            self._move("stop")
            if not self.action_started:
                self.robot.start_action("release")
                self.action_started = True
            elif not self.robot.busy():
                self._go(t, "BACK_OFF")

        elif s == "BACK_OFF":
            if t - self.t_state < c.BACKOFF_TIME:
                self._move("backward")
            else:
                self._move("stop")
                self._go(t, "CHECK")

        elif s == "CHECK":
            self._move("stop")
            if t - self.t_state < 0.5:
                return
            src_any = tracker.get(c.SOURCE_CYLINDER_ID, t, 1.0)
            if src_any is None:
                self._fail_or_retry(t, "Zylinder nach dem Abstellen nicht sichtbar")
                return
            d = dist((src_any.x, src_any.y), self.target_xy)
            target_hidden = tracker.get(c.TARGET_CYLINDER_ID, t, 0.3) is None
            if d <= c.STACK_TOL:
                self.result_reason = (f"Abstand zum Ziel {d:.1f} cm, "
                                      f"Zielmarker {'verdeckt' if target_hidden else 'sichtbar'}")
                self._go(t, "SUCCESS", self.result_reason)
            else:
                self._fail_or_retry(t, f"Zylinder {d:.1f} cm neben dem Ziel")
