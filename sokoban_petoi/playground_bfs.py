"""Rail Sokoban. Coordinates are half a junction spacing, from top left."""
import json
import random
from collections import deque
from dataclasses import dataclass
from pathlib import Path

DIRS = ((1, 0), (0, 1), (-1, 0), (0, -1))
RAILS = frozenset((x, y) for x in range(7) for y in range(9) if x % 2 == 0 or y % 2 == 0)
HOME = (3, 3)  # Petoi parks off the rails


def shift(p, d, sign=1):
    return p[0] + sign * d[0], p[1] + sign * d[1]


@dataclass(frozen=True)
class Level:
    bot: tuple
    boxes: frozenset
    goals: frozenset
    walls: frozenset = frozenset()

    def __post_init__(self):
        if not self.boxes or len(self.boxes) != len(self.goals):
            raise ValueError("Use equal, nonzero numbers of cylinders and goals")
        if not (self.boxes | self.goals | self.walls | {self.bot}) <= RAILS:
            raise ValueError("Positions must be on the 7 x 9 rail lattice (zero-based)")
        if self.bot in self.boxes or self.walls & (self.boxes | self.goals | {self.bot}):
            raise ValueError("Overlapping objects")


def load_level(path, seed):
    if path:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        def points(key):
            items = data.get(key, [])
            pts = frozenset(map(tuple, items))
            if len(pts) != len(items):
                raise ValueError("Duplicate positions in " + key)
            return pts
        return Level(tuple(data["bot"]), points("boxes"), points("goals"), points("walls"))
    # Sample four separate horizontal lanes. First demo needs a corner rescue.
    rng = random.Random(seed)
    rows = [0, 2, 4, 6] if seed is None else rng.sample(range(0, 9, 2), 4)
    boxes, goals = set(), set()
    for i, y in enumerate(rows):
        x = [2, 4, 2, 4][i] if seed is None else rng.choice((2, 3, 4))
        delta = (1 if i % 2 else -1) if seed is None else rng.choice((-1, 1))
        boxes.add((x, y))
        goals.add((x + delta, y))
    if seed is None or seed % 2 == 0:
        boxes.remove(next(p for p in boxes if p[1] == rows[0]))
        boxes.add((0, 0))
    return Level((6, 8), frozenset(boxes), frozenset(goals))


def reachable(start, free):
    parent = {start: None}
    queue = deque([start])
    while queue:
        p = queue.popleft()
        for d in DIRS:
            q = shift(p, d)
            if q in free and q not in parent:
                parent[q] = p
                queue.append(q)
    return parent


def trace(parent, end):
    path = []
    while end is not None:
        path.append(end)
        end = parent[end]
    return path[::-1]


def live_cells(goals, rails):
    # Reverse a push only if there was also a square for the pusher.
    live = set(goals)
    queue = deque(goals)
    while queue:
        p = queue.popleft()
        for d in DIRS:
            q = shift(p, d)
            if q not in live and q in rails and shift(q, d) in rails:
                live.add(q)
                queue.append(q)
    return live


@dataclass(frozen=True)
class Move:
    kind: str
    src: tuple
    dst: tuple
    walk: tuple  # PocketBot route before pushing or waiting for Petoi


@dataclass
class Plan:
    status: str
    moves: list
    examined: int


def solve(level, limit=100000):
    """Iterate rescue budgets, BFS on pushes + relocations. Walking costs zero."""
    rails = RAILS - level.walls
    live = live_cells(level.goals, rails)
    examined = 0
    for budget in range(len(level.boxes) + 1):
        if len(level.boxes - live) > budget:
            continue
        root = (level.boxes, level.bot, budget)
        queue = deque([root])
        parent = {root: (None, None)}
        # All positions in a connected component allow the same pushes.
        seen = set()
        while queue:
            state = queue.popleft()
            boxes, bot, left = state
            if boxes == level.goals:
                moves = []
                while parent[state][0] is not None:
                    state, action = parent[state]
                    moves.append(action)
                return Plan("SOLVED", moves[::-1], examined)
            free = rails - boxes
            reach = reachable(bot, free)
            key = (boxes, min(reach), left)
            if key in seen:
                continue
            seen.add(key)
            examined += 1
            dead = boxes - live
            for src in sorted(boxes):
                other = boxes - {src}
                for d in DIRS:
                    behind, dst = shift(src, d, -1), shift(src, d)
                    if behind not in reach or dst not in free:
                        continue
                    moved = other | {dst}
                    child = (moved, src, left)
                    if child not in parent and len(moved - live) <= left:
                        parent[child] = state, Move("push", src, dst, tuple(trace(reach, behind)))
                        queue.append(child)
                if not left or len(dead - {src}) >= left:
                    continue
                for dst in sorted(free - level.goals):
                    moved = other | {dst}
                    if len(moved - live) >= left:
                        continue
                    # The new cylinder can split the walking component. Try
                    # waiting on either side, even if the drop was occupied.
                    waiting = set(reach) - {dst}
                    while waiting:
                        park = bot if bot in waiting else min(waiting)
                        waiting.difference_update(reachable(park, rails - moved))
                        child = (moved, park, left - 1)
                        if child not in parent:
                            parent[child] = state, Move("rescue", src, dst, tuple(trace(reach, park)))
                            queue.append(child)
                if len(parent) > limit:
                    return Plan("STATE LIMIT", [], examined)
            if len(parent) > limit:
                return Plan("STATE LIMIT", [], examined)
        # One relocation per cylinder is a practical bound, not a proof
        # that solutions requiring repeated relocations cannot exist.
    return Plan("NO PLAN IN BUDGET", [], examined)
