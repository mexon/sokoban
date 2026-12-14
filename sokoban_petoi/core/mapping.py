"""Umrechnung Bild -> Welt (Homographie) und Verwaltung der Objektpositionen."""
import math
from dataclasses import dataclass, field

import cv2
import numpy as np


def wrap_deg(a):
    """Winkel auf (-180, 180] bringen."""
    return (a + 180.0) % 360.0 - 180.0


@dataclass
class ObjectPose:
    id: int
    type: str
    x: float
    y: float
    theta: float          # Grad
    t_seen: float
    corners_img: np.ndarray = field(repr=False, default=None)


class WorldMapper:
    """Berechnet die Homographie aus den 4 Eckmarkern.

    Bildpunkte werden damit in Weltkoordinaten (cm) auf der Bodenebene
    umgerechnet. Optional wird die Hoehe der Marker korrigiert.
    """

    def __init__(self, cfg):
        self.cfg = cfg
        self.corner_world = cfg.CORNER_MARKERS
        self.H = None          # Bild -> Welt
        self.H_inv = None      # Welt -> Bild
        self.locked = False

    def update(self, detections):
        """Homographie aktualisieren, wenn alle Eckmarker sichtbar sind."""
        if self.locked and self.H is not None:
            return True
        ids = [i for i in self.corner_world if i in detections]
        if len(ids) < 4:
            return self.H is not None
        src = np.array([detections[i].mean(axis=0) for i in ids], np.float32)
        dst = np.array([self.corner_world[i] for i in ids], np.float32)
        H, _ = cv2.findHomography(src, dst)
        if H is not None:
            self.H = H
            self.H_inv = np.linalg.inv(H)
        return self.H is not None

    def img_to_world(self, pts):
        pts = np.asarray(pts, np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def world_to_img(self, pts):
        pts = np.asarray(pts, np.float32).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H_inv).reshape(-1, 2)

    def _height_correction(self, pts_world, height):
        cam_h = self.cfg.CAMERA_HEIGHT_CM
        if not cam_h or not height:
            return pts_world
        g = np.array(self.cfg.CAMERA_GROUND_XY, np.float32)
        return g + (pts_world - g) * (1.0 - height / cam_h)

    def pose_from_corners(self, corners_img, height=0.0):
        """Liefert (x, y, theta) des Markers in Weltkoordinaten.

        theta zeigt von der Markermitte zur Mitte der oberen Markerkante.
        """
        cw = self._height_correction(self.img_to_world(corners_img), height)
        center = cw.mean(axis=0)
        top_mid = (cw[0] + cw[1]) / 2.0
        d = top_mid - center
        theta = math.degrees(math.atan2(d[1], d[0]))
        return float(center[0]), float(center[1]), theta


class WorldTracker:
    """Speichert die zuletzt gesehenen Posen aller Objekte + Statistik."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.objects = {}
        self.frames = 0
        self.seen_count = {}

    def object_type(self, mid):
        c = self.cfg
        if mid == c.ID_PETOI:
            return "petoi"
        if mid == c.ID_POCKETBOT:
            return "pocketbot"
        if mid in c.CYLINDER_IDS:
            return "cylinder"
        if mid in c.CORNER_MARKERS:
            return "corner"
        return "unknown"

    def update(self, detections, mapper, t):
        self.frames += 1
        for mid, corners in detections.items():
            typ = self.object_type(mid)
            if typ in ("unknown",):
                continue
            self.seen_count[mid] = self.seen_count.get(mid, 0) + 1
            if typ == "corner":
                continue
            h = self.cfg.MARKER_HEIGHT_CM.get(typ, 0.0)
            x, y, th = mapper.pose_from_corners(corners, h)
            if typ == "petoi":
                th = wrap_deg(th + self.cfg.PETOI_HEADING_OFFSET_DEG)
            self.objects[mid] = ObjectPose(mid, typ, x, y, th, t, corners)

    def get(self, mid, t, max_age=None):
        """Pose zurueckgeben, wenn sie nicht aelter als max_age ist."""
        o = self.objects.get(mid)
        if o is None:
            return None
        if max_age is not None and t - o.t_seen > max_age:
            return None
        return o

    def last_known(self, mid):
        return self.objects.get(mid)

    def visible(self, t, max_age=0.3):
        return [o for o in self.objects.values() if t - o.t_seen <= max_age]

    def detection_rates(self):
        if self.frames == 0:
            return {}
        return {mid: n / self.frames for mid, n in sorted(self.seen_count.items())}
