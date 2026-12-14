"""End-to-end test of the simulated camera and Petoi controller."""
import sys
import unittest
from collections import Counter
from math import dist
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from playground_robots import Session, load_level, solve, world
from playground_bfs import Level, RAILS
from playground_schedule import schedule


class RobotPlaygroundTests(unittest.TestCase):
    def test_rescue_and_push(self):
        level = load_level(ROOT / "playground_obstacles.json", None)
        session = Session(level, solve(level), None)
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
            self.assertGreater(dist((pb["x"],pb["y"]), session.sim.petoi[:2]), 20)
            phases.add(session.phase)
            if session.result:
                break
        self.assertEqual(session.result, "SOLVED")
        self.assertTrue(simultaneous_push)
        self.assertGreater(session.overlap, 0)
        self.assertEqual(session.sim.collisions, 0)
        self.assertTrue({"GRIP", "VERIFY_GRIP", "RELEASE", "RETURN HOME", "PUSH"} <= phases)
        self.assertEqual(set(session.ids), level.goals)
        for goal, mid in session.ids.items():
            cy = session.sim.cyl[mid]
            self.assertEqual(cy["state"], "floor")
            self.assertEqual((cy["x"],cy["y"]), world(goal))
        self.assertEqual(session.render().shape, (800,1260,3))

    def test_wait_when_only_push_depends_on_rescue(self):
        level = Level((6,8), frozenset({(0,0)}), frozenset({(1,0)}))
        batches = list(schedule(level,solve(level).moves))
        self.assertEqual([(m.kind, extra) for m,extra in batches], [("rescue",[]),("push",[])])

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
                        self.assertIn(p, RAILS - boxes - level.walls)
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
