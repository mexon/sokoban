"""Visualisierung: Kamerabild mit Overlay + Draufsicht der Karte."""
import math

import cv2
import numpy as np

from .controller import gripper_point

COLORS = {
    "petoi": (255, 160, 0),
    "pocketbot": (0, 0, 255),
    "cylinder": (0, 200, 0),
    "target": (0, 200, 255),
    "path": (255, 0, 255),
    "goal": (255, 255, 0),
}


def _put(img, text, org, color=(255, 255, 255), scale=0.5, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thick, cv2.LINE_AA)


def obj_color(cfg, o):
    if o.type == "cylinder" and o.id == cfg.TARGET_CYLINDER_ID:
        return COLORS["target"]
    return COLORS.get(o.type, (200, 200, 200))


def draw_camera_overlay(cfg, frame, detections, mapper, tracker, task, t):
    img = frame.copy()
    for mid, c in detections.items():
        cv2.polylines(img, [c.astype(np.int32)], True, (0, 255, 0), 2)
    if mapper.H is None:
        _put(img, "Eckmarker 40-43 nicht gefunden!", (20, 40), (0, 0, 255), 0.8, 2)
        return img

    # Feldrand
    fw = mapper.world_to_img([(0, 0), (cfg.FIELD_W, 0), (cfg.FIELD_W, cfg.FIELD_H), (0, cfg.FIELD_H)])
    cv2.polylines(img, [fw.astype(np.int32)], True, (255, 255, 255), 1)

    # Geplanter Pfad
    if task.path:
        p = mapper.world_to_img(task.path).astype(np.int32)
        cv2.polylines(img, [p], False, COLORS["path"], 2, cv2.LINE_AA)
        for q in p:
            cv2.circle(img, tuple(int(v) for v in q), 4, COLORS["path"], -1)
    if task.goal_pose:
        gx, gy, gh = task.goal_pose
        a = mapper.world_to_img([(gx, gy), (gx + 10 * math.cos(math.radians(gh)),
                                             gy + 10 * math.sin(math.radians(gh)))]).astype(int)
        cv2.arrowedLine(img, tuple(a[0]), tuple(a[1]), COLORS["goal"], 2, tipLength=0.3)

    # Objekte
    for o in tracker.objects.values():
        stale = t - o.t_seen > 0.3
        col = obj_color(cfg, o)
        if stale:
            col = tuple(int(v * 0.4) for v in col)
        tip = (o.x + 12 * math.cos(math.radians(o.theta)), o.y + 12 * math.sin(math.radians(o.theta)))
        a = mapper.world_to_img([(o.x, o.y), tip]).astype(int)
        cv2.circle(img, tuple(a[0]), 6, col, -1)
        if o.type in ("petoi", "pocketbot"):
            cv2.arrowedLine(img, tuple(a[0]), tuple(a[1]), col, 2, tipLength=0.3)
        name = {"petoi": "Petoi", "pocketbot": "Pocketbot"}.get(o.type, "Cyl")
        if o.type == "cylinder":
            name = "Target" if o.id == cfg.TARGET_CYLINDER_ID else (
                "Source" if o.id == cfg.SOURCE_CYLINDER_ID else "Cyl")
        label = f"{name} #{o.id} ({o.x:.0f},{o.y:.0f}) {o.theta:.0f}deg"
        _put(img, label, (int(a[0][0]) + 10, int(a[0][1]) - 10), col, 0.45)

    petoi = tracker.get(cfg.ID_PETOI, t, 1.0)
    if petoi is not None:
        gp = mapper.world_to_img([gripper_point(cfg, petoi)]).astype(int)[0]
        cv2.circle(img, tuple(gp), 4, (0, 0, 0), -1)
    return img


def draw_map(cfg, tracker, task, t, scale=3.0):
    """Draufsicht: Belegungsgitter (vergroessert), Objekte, Pfad."""
    W, H = int(cfg.FIELD_W * scale), int(cfg.FIELD_H * scale)
    img = np.full((H, W, 3), 245, np.uint8)

    def P(x, y):
        return int(x * scale), int(H - y * scale)

    if task.grid is not None:
        occ = np.flipud(task.grid.occ).astype(np.uint8) * 255
        occ = cv2.resize(occ, (W, H), interpolation=cv2.INTER_NEAREST)
        img[occ > 0] = (240, 215, 180)

    for k in range(0, int(cfg.FIELD_W) + 1, 50):
        cv2.line(img, P(k, 0), P(k, cfg.FIELD_H), (220, 220, 220), 1)
    for k in range(0, int(cfg.FIELD_H) + 1, 50):
        cv2.line(img, P(0, k), P(cfg.FIELD_W, k), (220, 220, 220), 1)

    if task.path:
        pts = np.array([P(x, y) for x, y in task.path], np.int32)
        cv2.polylines(img, [pts], False, COLORS["path"], 2, cv2.LINE_AA)
    if task.target_xy:
        cv2.circle(img, P(*task.target_xy), int(cfg.STACK_TOL * scale), COLORS["target"], 1)

    for o in tracker.objects.values():
        col = obj_color(cfg, o)
        if o.type == "pocketbot":
            r = 0.5 * math.hypot(*cfg.POCKETBOT_SIZE)
        elif o.type == "petoi":
            r = cfg.ROBOT_RADIUS
        else:
            r = cfg.CYLINDER_RADIUS
        cv2.circle(img, P(o.x, o.y), int(r * scale), col, 2)
        tip = (o.x + r * math.cos(math.radians(o.theta)), o.y + r * math.sin(math.radians(o.theta)))
        if o.type == "petoi":
            cv2.line(img, P(o.x, o.y), P(*tip), col, 2)
        cv2.putText(img, str(o.id), P(o.x + r, o.y + r), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (40, 40, 40), 1, cv2.LINE_AA)
    cv2.putText(img, "Map (cm) - blau = belegt + Sicherheitsabstand", (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1, cv2.LINE_AA)
    return img


def compose(cam, map_img, task, t, extra_lines=()):
    """Kamerabild + Karte nebeneinander, Statusleiste darunter."""
    h = cam.shape[0]
    s = h / map_img.shape[0] * 0.6
    m = cv2.resize(map_img, (int(map_img.shape[1] * s), int(map_img.shape[0] * s)))
    right = np.full((h, m.shape[1], 3), 30, np.uint8)
    right[:m.shape[0]] = m
    y = m.shape[0] + 30
    status_col = (0, 255, 0) if task.state == "SUCCESS" else (0, 0, 255) if task.state == "FAILED" else (255, 255, 255)
    lines = [
        (f"STATE: {task.state}", status_col),
        (f"{task.status_text}", (220, 220, 220)),
        (f"t = {t:.1f} s   Replans: {task.replans}   Versuche: {task.attempts}   Stopps: {task.safety_stops}",
         (220, 220, 220)),
        (f"Befehl: {task.motion}", (220, 220, 220)),
    ]
    if task.state in ("SUCCESS", "FAILED"):
        lines.append((f"TASK STATUS: {task.state}", status_col))
        lines.append((task.result_reason, status_col))
    for txt in extra_lines:
        lines.append((txt, (180, 180, 180)))
    for txt, col in lines:
        _put(right, txt, (10, y), col, 0.55, 1)
        y += 26
    return np.hstack([cam, right])
