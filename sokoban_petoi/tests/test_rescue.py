"""Tests for the Petoi rescue on the rail grid (German part)."""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config

try:
    import pytest

    @pytest.fixture(autouse=True)
    def keep_config():
        """setup_geometry() changes the shared config module: restore it after each test."""
        saved = {k: v for k, v in vars(config).items() if k.isupper()}
        yield
        for k in [k for k in vars(config) if k.isupper() and k not in saved]:
            delattr(config, k)
        for k, v in saved.items():
            setattr(config, k, v)
except ImportError:
    pass


def fresh_cfg():
    import petoi_rescue as pr
    pr.setup_geometry(config)
    config.UDP_ENABLED = False
    return config, pr


def test_rail_geometry_matches_playground():
    cfg, pr = fresh_cfg()
    import playground_scale as scale
    assert pr.rail_to_cm((2, 4)) == scale.world((2, 4))
    # neighbouring junctions are one grid pitch apart
    assert math.isclose(math.dist(pr.rail_to_cm((0, 0)), pr.rail_to_cm((2, 0))), scale.PITCH)
    assert pr.cm_to_rail(*pr.rail_to_cm((4, 6))) == (4, 6)
    # corner markers are outside the printed grid
    xs = [pr.rail_to_cm(r)[0] for r in pr.RAILS]
    assert min(x for x, _ in cfg.CORNER_MARKERS.values()) < min(xs)


def test_everything_detected_in_simulation():
    cfg, pr = fresh_cfg()
    sc = pr.random_scenario(random.Random(4))
    sim = pr.RescueSim(cfg, pr.fix_pocketbot(sc))
    runner = pr.RescueRunner(cfg, sim, sim=sim, show=False)
    runner.tick()
    for mid in (cfg.ID_PETOI, cfg.ID_POCKETBOT, 20, 21, 40, 41, 42, 43):
        assert mid in runner.detections, mid
    p = runner.tracker.objects[20]
    assert math.dist((p.x, p.y), sc["source"]) < 1.0


def test_target_occupied_is_rejected():
    cfg, pr = fresh_cfg()
    sc = pr.random_scenario(random.Random(3))
    sim = pr.RescueSim(cfg, pr.fix_pocketbot(sc))
    runner = pr.RescueRunner(cfg, sim, sim=sim, show=False)
    res = runner.rescue(sc["pb_rail"], cylinder_id=20)
    assert res["status"] == "FAILED" and "occupied" in res["reason"]


def test_full_rescue_in_simulation():
    cfg, pr = fresh_cfg()
    cfg.SIM_GRIP_FAIL_PROB = 0.0
    cfg.RETURN_HOME = False
    sc = pr.random_scenario(random.Random(1))
    sim = pr.RescueSim(cfg, pr.fix_pocketbot(sc))
    runner = pr.RescueRunner(cfg, sim, sim=sim, show=False)
    res = runner.rescue(sc["dst_rail"], cylinder_id=20)
    assert res["status"] == "SUCCESS", res
    assert sim.placed_ok(20, sc["dst_rail"])
    assert sim.collisions == 0


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("OK ", name)
