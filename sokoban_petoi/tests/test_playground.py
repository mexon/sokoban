import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from playground_bfs import Level, RAILS, load_level, solve, shift, DIRS
from playground_view import animate, board, pixel, render


class PlaygroundTests(unittest.TestCase):
    def test_four_edge_rescues(self):
        level = load_level(ROOT / "levels/four_rescues.json", None)
        plan = self.replay(level)
        self.assertEqual(plan.rescue_lower_bound, 4)
        self.assertEqual(plan.steps, 30)
        self.assertEqual(sum(len(m.walk)-1 for m in plan.moves), 20)
        self.assertEqual([m.kind for m in plan.moves], ["rescue"]*4 + ["push"]*10)
        self.assertEqual({m.dst for m in plan.moves[:4]}, {(1,2),(1,4),(2,1),(1,6)})
        self.assertLess(plan.examined, 100000)
        self.assertTrue(all(m.inward for m in plan.moves[:4]))
        self.assertEqual(sum(leg.name == "Carry" for leg in animate(level, plan)), 4)

    def test_rescue_onto_nearest_interior_goal(self):
        level = Level((6,8), frozenset({(0,4)}), frozenset({(1,4)}))
        plan = self.replay(level)
        self.assertEqual([(m.kind,m.dst) for m in plan.moves], [("rescue",(1,4))])

    def test_continuous_pushes_when_lanes_are_independent(self):
        level = Level((6,8), frozenset({(2,2),(2,6)}), frozenset({(5,2),(5,6)}))
        moves = self.replay(level).moves
        self.assertEqual([m.src[1] for m in moves], [6,6,6,2,2,2])
        for i in (1,2,4,5):
            self.assertEqual(moves[i].src, moves[i-1].dst)
            self.assertEqual(len(moves[i].walk), 1)

    def test_total_steps_win_over_fewer_pushes(self):
        level = Level((1,0), frozenset({(2,3),(2,4)}), frozenset({(1,8),(5,2)}))
        plan = self.replay(level)
        # Restricting this board to 11 pushes requires at least 37 steps.
        self.assertEqual(plan.steps, 33)
        self.assertEqual([m.kind for m in plan.moves], ["push"] * 13)

    def test_large_search_and_explicit_limit(self):
        level = load_level(None, 0)
        limited = solve(level, limit=100000)
        self.assertEqual(limited.status, "STATE LIMIT")
        self.assertEqual(limited.moves, [])
        self.assertEqual(self.replay(level).steps, 41)

    def test_already_solved(self):
        goals = frozenset({(2,2),(4,2)})
        plan = self.replay(Level((6,8), goals, goals))
        self.assertEqual(plan.steps, 0)
        self.assertEqual(plan.moves, [])

    def test_shared_target_requires_rescue(self):
        from playground_bfs import RescueBound
        level = Level((6,8), frozenset({(2,0),(4,0)}), frozenset({(1,0),(4,3)}))
        bound = RescueBound(level)
        for box in level.boxes:
            self.assertEqual(bound.targets[box], ((1,0),))
        reports = []
        plan = solve(level, on_bound=reports.append)
        self.assertEqual(reports, [1])
        self.assertEqual(plan.rescue_lower_bound, 1)
        self.assertEqual(plan.status, "SOLVED")
        self.assertEqual(sum(m.inward for m in plan.moves), 1)

    def test_nearest_interior_and_finished_cylinder(self):
        level = Level((6,8),frozenset({(0,2),(0,6)}),frozenset({(4,2),(0,6)}))
        plan = self.replay(level)
        self.assertEqual(plan.moves[0].kind,"rescue")
        self.assertEqual(plan.moves[0].dst,(1,2))
        self.assertNotIn((0,6),[m.src for m in plan.moves])

    def test_usable_edge_does_not_trigger_petoi(self):
        plan = self.replay(Level((6,8),frozenset({(0,2)}),frozenset({(0,4)})))
        self.assertEqual([m.kind for m in plan.moves],["push","push"])

    def test_matching_can_reassign_goals(self):
        from playground_bfs import unmatched_count
        self.assertEqual(unmatched_count(((1,2),(1,))), 0)
        self.assertEqual(unmatched_count(((1,),(1,),(),(2,3))), 2)

    def replay(self, level):
        plan = solve(level)
        self.assertEqual(plan.status, "SOLVED")
        boxes, bot = set(level.boxes), level.bot
        for move in plan.moves:
            self.assertEqual(bot, move.walk[0])
            for p in move.walk[1:]:
                self.assertIn(p, RAILS - boxes)
                self.assertIn(p, [shift(bot, d) for d in DIRS])
                bot = p
            self.assertIn(move.dst, RAILS - boxes - {bot})
            if move.kind == "push":
                d = tuple(b-a for a, b in zip(bot, move.src))
                self.assertIn(d, DIRS)
                self.assertEqual(shift(move.src, d), move.dst)
                bot = move.src
            else:
                self.assertEqual(move.kind, "rescue")
            boxes.remove(move.src)
            boxes.add(move.dst)
        self.assertEqual(boxes, level.goals)
        self.assertEqual(animate(level, plan)[-1].boxes, boxes)
        return plan

    def test_board_and_corner(self):
        level = load_level(None, None)
        plan = self.replay(level)
        self.assertEqual(plan.moves[0].kind,"rescue")
        self.assertEqual(plan.moves[0].dst,(2,1))
        self.assertEqual(len(plan.moves), 6)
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

    def test_cylinders_block_each_other(self):
        # Neither adjacent pair can be pushed from the corner without a rescue.
        level = Level((0,0), frozenset({(0,1),(0,2),(1,0),(2,0)}),
                      frozenset({(0,3),(0,4),(3,0),(4,0)}))
        plan = self.replay(level)
        self.assertEqual(plan.rescue_lower_bound, 0)
        self.assertEqual(plan.moves[0].kind, "rescue")

    def test_limits(self):
        self.assertEqual(solve(load_level(None, 1), 1).status, "STATE LIMIT")

    def test_multiple_rescues(self):
        plan = self.replay(Level((6,8), frozenset({(0,0),(6,0)}), frozenset({(2,3),(4,5)})))
        self.assertEqual(sum(m.inward for m in plan.moves), 2)


if __name__ == "__main__":
    unittest.main()
