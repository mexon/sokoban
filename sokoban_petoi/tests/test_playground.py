import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from playground_bfs import Level, RAILS, load_level, solve, shift, DIRS
from playground_view import animate, board, pixel, render


class PlaygroundTests(unittest.TestCase):
    def replay(self, level):
        plan = solve(level)
        self.assertEqual(plan.status, "SOLVED")
        boxes, bot = set(level.boxes), level.bot
        for move in plan.moves:
            self.assertEqual(bot, move.walk[0])
            for p in move.walk[1:]:
                self.assertIn(p, RAILS - boxes - level.walls)
                self.assertIn(p, [shift(bot, d) for d in DIRS])
                bot = p
            self.assertIn(move.dst, RAILS - boxes - level.walls - {bot})
            if move.kind == "push":
                d = tuple(b-a for a, b in zip(bot, move.src))
                self.assertIn(d, DIRS)
                self.assertEqual(shift(move.src, d), move.dst)
                bot = move.src
            else:
                self.assertNotIn(move.dst, level.goals)
            boxes.remove(move.src)
            boxes.add(move.dst)
        self.assertEqual(boxes, level.goals)
        self.assertEqual(animate(level, plan)[-1].boxes, boxes)
        return plan

    def test_board_and_corner(self):
        level = load_level(None, None)
        plan = self.replay(level)
        self.assertEqual([m.kind for m in plan.moves].count("rescue"), 1)
        self.assertEqual(len(plan.moves), 5)
        img = board(level, plan, None)
        self.assertEqual(len(RAILS), 51)
        for p in RAILS:
            x, y = pixel(p)
            self.assertLess(img[y,x].max(), 30)
        for leg in animate(level, plan):
            render(img, leg, .5, plan, False)

    def test_no_rescue(self):
        plan = self.replay(load_level(None, 1))
        self.assertEqual([m.kind for m in plan.moves], ["push"] * 4)

    def test_blocked(self):
        plan = self.replay(load_level(ROOT / "playground_obstacles.json", None))
        self.assertIn("rescue", [m.kind for m in plan.moves])

    def test_limits(self):
        self.assertEqual(solve(load_level(None, 1), 1).status, "STATE LIMIT")
        trapped = Level((0,0), frozenset({(6,8)}), frozenset({(2,2)}),
                        frozenset({(0,1),(1,0)}))
        self.assertEqual(solve(trapped).status, "NO PLAN IN BUDGET")

    def test_multiple_rescues(self):
        plan = self.replay(Level((6,8), frozenset({(0,0),(6,0)}), frozenset({(2,3),(4,5)})))
        self.assertEqual(sum(m.kind == "rescue" for m in plan.moves), 2)


if __name__ == "__main__":
    unittest.main()
