"""End-to-end test of the simulated camera and Petoi controller."""
import sys
import unittest
from collections import Counter
from math import dist, hypot, radians, sin, cos
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from playground_robots import Session, world
from playground_bfs import Level, RAILS, load_level, solve
from playground_schedule import schedule
from playground_scale import FIELD, PAPER, HOME, PITCH, pixel, PX


class RobotPlaygroundTests(unittest.TestCase):
    def assert_parked(self, sim):
        x,y,theta = sim.petoi
        self.assertLess(dist((x,y),world(HOME)), 1.5)
        top = (FIELD[1]+PAPER[1])/2
        a = radians(theta)
        extent = (abs(sin(a))*sim.cfg.PETOI_LENGTH + abs(cos(a))*sim.cfg.PETOI_WIDTH)/2
        self.assertGreater(y-extent,top)
        self.assertGreater(sim.gripper_xy()[1]-2,top)

    def test_scale_and_orientation(self):
        self.assertEqual(PITCH, 10)
        self.assertEqual(dist(world((0,0)),world((6,0))),3*PITCH)
        self.assertEqual(dist(world((0,0)),world((0,8))),4*PITCH)
        self.assertGreater(pixel((0,0))[0],pixel((0,8))[0])
        self.assertAlmostEqual(dist(pixel((0,0)),pixel((0,8)))/PX,4*PITCH,delta=.2)

    def test_contact_at_half_pitch(self):
        level = Level((0,0), frozenset({(1,0)}), frozenset({(2,0)}))
        session = Session(level, solve(level), 1)
        sim = session.sim
        self.assertEqual(sim.cfg.CYLINDER_RADIUS, 2.5)
        self.assertEqual(sim.cfg.CYLINDER_TAG_CM, 5)
        mid = session.ids[(1,0)]
        for _ in session.rail((1,0), (2,0)):
            cy = sim.cyl[mid]
            self.assertAlmostEqual(dist((sim.pb["x"],sim.pb["y"]), (cy["x"],cy["y"])), 5)
        self.assertEqual((cy["x"],cy["y"]), world((2,0)))
        self.assertIn(mid, session.detector.detect(sim.render()))

    def test_edge_rescue_before_push(self):
        level = load_level(None, None)
        session = Session(level, solve(level), None)
        self.assert_parked(session.sim)
        cfg = session.sim.cfg
        self.assertEqual((cfg.PETOI_LENGTH, cfg.PETOI_WIDTH), (20,15))
        self.assertEqual(cfg.POCKETBOT_SIZE, (5,5))
        clearance = cfg.ROBOT_RADIUS + hypot(*cfg.POCKETBOT_SIZE)/2
        phases = set()
        simultaneous_push = False
        for _ in range(1500):
            before = session.sim.t
            session.advance()
            if not session.result:
                self.assertAlmostEqual(session.sim.t-before, .1)
            if session.pb_phase == "PUSH" and session.phase not in ("WALK","PUSH"):
                simultaneous_push = True
            pb = session.sim.pb
            self.assertGreater(dist((pb["x"],pb["y"]), session.sim.petoi[:2]), clearance)
            phases.add(session.phase)
            if session.result:
                break
        self.assertEqual(session.result, "SOLVED")
        self.assert_parked(session.sim)
        self.assertFalse(simultaneous_push)
        self.assertEqual(session.overlap, 0)
        self.assertEqual(session.sim.collisions, 0)
        self.assertTrue({"GRIP", "VERIFY_GRIP", "RELEASE", "RETURN HOME", "PUSH"} <= phases)
        self.assertEqual(set(session.ids), level.goals)
        for goal, mid in session.ids.items():
            cy = session.sim.cyl[mid]
            self.assertEqual(cy["state"], "floor")
            self.assertEqual((cy["x"],cy["y"]), world(goal))
        self.assertEqual(session.render().shape, (800,1260,3))

    def test_all_edge_rescues_before_rail_actions(self):
        level = load_level(ROOT / "levels/four_rescues.json", None)
        batches = list(schedule(level, solve(level).moves))
        self.assertEqual([m.kind for m, _ in batches], ["rescue"] * 4 + ["push"] * 10)
        self.assertFalse(any(extra for _, extra in batches))

    def test_wait_when_only_push_depends_on_rescue(self):
        level = Level((6,8), frozenset({(0,0)}), frozenset({(1,0)}))
        batches = list(schedule(level,solve(level).moves))
        self.assertEqual([(m.kind, extra) for m,extra in batches],
                         [("rescue",[]),("push",[]),("push",[])])

    def test_inward_rescue_carries_cylinder(self):
        level = Level((6,8), frozenset({(0,0)}), frozenset({(2,1)}))
        session = Session(level,solve(level),1)
        mid = session.ids[(0,0)]
        phases = set()
        carried = False
        for _ in range(1200):
            session.advance()
            phases.add(session.phase)
            carried |= session.sim.cyl[mid]["state"] == "carried"
            if session.result:
                break
        self.assertEqual(session.ids, {(2,1): mid})
        self.assertNotIn("PUSH", phases)
        self.assertTrue(carried)
        self.assertTrue({"GRIP","VERIFY_GRIP","RELEASE"} <= phases)
        self.assertEqual(session.result,"SOLVED")
        self.assert_parked(session.sim)

    def test_reordered_walks_and_actions(self):
        for seed in (None,1,2,6):
            level = load_level(None,seed)
            moves = solve(level).moves
            bot, boxes = level.bot, set(level.boxes)
            actual = []
            for primary,parallel in schedule(level,moves):
                for m in [primary]+parallel:
                    self.assertEqual(m.walk[0],bot)
                    for p in m.walk[1:]:
                        self.assertEqual(dist(bot,p),1)
                        self.assertIn(p, RAILS - boxes)
                        bot = p
                    if m in parallel:
                        self.assertFalse({primary.src,primary.dst} & (set(m.walk)|{m.src,m.dst}))
                    if m.kind == "push":
                        self.assertEqual(tuple(2*a-b for a,b in zip(m.src,m.dst)),bot)
                        bot = m.src
                    self.assertNotIn(m.dst,boxes)
                    boxes.remove(m.src)
                    boxes.add(m.dst)
                    actual.append(m)
            self.assertEqual(boxes,level.goals)
            def actions(seq):
                return Counter((m.kind,m.src,m.dst) for m in seq)
            self.assertEqual(actions(moves),actions(actual))


if __name__ == "__main__":
    unittest.main()
