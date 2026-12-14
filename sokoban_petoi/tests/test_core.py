"""Einfache Tests. Ausfuehren mit:  python -m pytest tests   oder   python tests/test_core.py"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config as cfg
from core.detection import MarkerDetector
from core.mapping import WorldMapper, WorldTracker
from core.planner import astar, build_grid, choose_approach, path_length
from sim.simulator import SimWorld


def test_astar_goes_around_obstacle():
    g = build_grid(cfg, [(100, 75, 10)], cfg.ROBOT_RADIUS)
    path = astar(g, (40, 75), (160, 75))
    assert path is not None
    assert path_length(path) > 120          # Umweg um das Hindernis
    assert all(g.is_free(x, y) for x, y in path[1:-1])


def test_no_path_when_blocked():
    g = build_grid(cfg, [(100, y, 10) for y in range(0, 151, 10)], cfg.ROBOT_RADIUS)
    assert astar(g, (40, 75), (160, 75)) is None


def test_approach_pose_distance():
    g = build_grid(cfg, [(100, 75, cfg.CYLINDER_RADIUS)], cfg.ROBOT_RADIUS)
    res = choose_approach(g, (30, 30), (100, 75), cfg.PRE_APPROACH_DIST, 20)
    assert res is not None
    p, heading, _ = res
    assert abs(math.hypot(p[0] - 100, p[1] - 75) - cfg.PRE_APPROACH_DIST) < 0.1


def test_detection_in_simulator():
    sim = SimWorld(cfg, seed=5)
    det = MarkerDetector(cfg.ARUCO_DICT)
    mapper = WorldMapper(cfg)
    tracker = WorldTracker(cfg)
    d = det.detect(sim.render())
    assert mapper.update(d)
    tracker.update(d, mapper, 0.0)
    p = tracker.objects[cfg.ID_PETOI]
    x, y, th = sim.petoi
    assert math.hypot(p.x - x, p.y - y) < 1.5
    assert abs((p.theta - th + 180) % 360 - 180) < 5


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("OK ", name)
