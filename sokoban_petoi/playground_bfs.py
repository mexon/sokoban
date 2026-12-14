"""Rail Sokoban. Coordinates are half a junction spacing, from top left."""
import json
import random
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from playground_scale import HOME
from playground_inward import inward_pairs

DIRS = ((1, 0), (0, 1), (-1, 0), (0, -1))
RAILS = frozenset((x, y) for x in range(7) for y in range(9) if x % 2 == 0 or y % 2 == 0)


def shift(p, d, sign=1):
    return p[0] + sign * d[0], p[1] + sign * d[1]


@dataclass(frozen=True)
class Level:
    bot: tuple
    boxes: frozenset
    goals: frozenset

    def __post_init__(self):
        if not self.boxes or len(self.boxes) != len(self.goals):
            raise ValueError("Use equal, nonzero numbers of cylinders and goals")
        if not (self.boxes | self.goals | {self.bot}) <= RAILS:
            raise ValueError("Positions must be on the 7 x 9 rail lattice (zero-based)")
        if self.bot in self.boxes:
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
        return Level(tuple(data["bot"]), points("boxes"), points("goals"))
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


@lru_cache(maxsize=8192)
def unmatched_count(options):
    """Maximum bipartite matching via augmenting paths, one goal per box."""
    owner = {}

    def assign(box, visited):
        for goal in options[box]:
            if goal in visited:
                continue
            visited.add(goal)
            if goal not in owner or assign(owner[goal], visited):
                owner[goal] = box
                return True
        return False

    for box in range(len(options)):
        assign(box, set())
    return len(options) - len(owner)


class RescueBound:
    """Ignore other cylinders and robot access to obtain an optimistic bound."""
    def __init__(self, level):
        options = {cell: [] for cell in RAILS}
        for goal in sorted(level.goals):
            for cell in live_cells((goal,), RAILS):
                options[cell].append(goal)
        self.targets = {p: tuple(goals) for p, goals in options.items()}

    def __call__(self, boxes):
        # Equal options may occur multiple times: keep one entry per cylinder.
        return unmatched_count(tuple(sorted(self.targets[p] for p in boxes)))


def report_bound(minimum):
    if minimum:
        print(f"Petoi required: at least {minimum} rescue(s). Starting BFS.", flush=True)
    else:
        print("No static conflict detected. Checking PocketBot-only solution first.", flush=True)


@dataclass(frozen=True)
class Move:
    kind: str
    src: tuple
    dst: tuple
    walk: tuple  # PocketBot route before pushing or waiting for Petoi
    inward: bool = False


@dataclass
class Plan:
    status: str
    moves: list
    examined: int
    rescue_lower_bound: int = 0

    @property
    def steps(self):
        """One step per rail edge, including edges traversed while pushing."""
        return sum(len(m.walk) - 1 + (m.kind == "push") for m in self.moves)


CELLS = sorted(RAILS)
INDEX = {p: i for i, p in enumerate(CELLS)}
BIT = {p: 1 << i for p, i in INDEX.items()}
# Parent byte: 0 unseen, 255 root, otherwise predecessor index + 1
# with bit 6 set if the transition pushed a cylinder.
PUSH_FLAG = 64
ROOT = 255


DEFAULT_LIMIT = 100_000


def state_limit(level):
    # C(51,4) distinct cylinder layouts, each with 47 possible bot cells.
    return 11_745_300 if len(level.boxes) <= 4 else DEFAULT_LIMIT


def reconstruct(parents, mask, bot):
    """Undo unit steps and group each approach walk with its following push."""
    route = []
    while parents[mask][bot] != ROOT:
        code = parents[mask][bot]
        prev = (code & (PUSH_FLAG - 1)) - 1
        src = CELLS[bot]
        dst = None
        if code & PUSH_FLAG:
            dst = tuple(2*x-y for x,y in zip(src, CELLS[prev]))
            mask ^= BIT[src] | BIT[dst]
        route.append((src, dst))
        bot = prev

    moves = []
    walk = [CELLS[bot]]
    for src, dst in reversed(route):
        if dst is not None:
            moves.append(Move("push", src, dst, tuple(walk)))
            walk = []
        walk.append(src)
    return moves


def step_bfs(level, bound, limit, on_progress):
    """Exact BFS on (cylinder mask, bot cell). A walk and a push both cost one."""
    edges = []
    for p in CELLS:
        adjacent = []
        for direction in DIRS:
            q = shift(p, direction)
            if q in RAILS:
                r = shift(q, direction)
                # A push onto a cell with no path to any goal is irreversible
                # without another pickup. Walking through q remains legal.
                drop = BIT[r] if bound.targets.get(r) else 0
                adjacent.append((INDEX[q], BIT[q], drop))
        edges.append(adjacent)

    start = sum(BIT[p] for p in level.boxes)
    target = sum(BIT[p] for p in level.goals)
    bot = INDEX[level.bot]
    parents = {start: bytearray(len(CELLS))}
    parents[start][bot] = ROOT
    layer = [(start, bot)]
    examined = 0
    stored = 1
    while layer:
        following = []
        for mask, pos in layer:
            if mask == target:
                return Plan("SOLVED", reconstruct(parents, mask, pos), examined)
            examined += 1
            if on_progress and examined % 16384 == 0:
                on_progress(examined, stored + len(following), 0)
            row = parents[mask]
            for dest, bit, drop in edges[pos]:
                if mask & bit:
                    if not drop or mask & drop:
                        continue
                    moved = mask ^ bit ^ drop
                    other = parents.get(moved)
                    if other is None:
                        other = parents[moved] = bytearray(len(CELLS))
                    if not other[dest]:
                        other[dest] = PUSH_FLAG | (pos + 1)
                        following.append((moved, dest))
                elif not row[dest]:
                    row[dest] = pos + 1
                    following.append((mask, dest))
            if stored + len(following) > limit:
                return Plan("STATE LIMIT", [], examined)
        stored += len(following)
        layer = following
    return Plan("NO RAIL ROUTE", [], examined)


def solve(level, limit=None, on_bound=None, on_progress=None):
    """Resolve static edge traps first. BFS starts at the resulting positions."""
    rail_limit = state_limit(level) if limit is None else limit
    rescue_limit = DEFAULT_LIMIT if limit is None else limit
    bound = RescueBound(level)
    minimum = bound(level.boxes)
    if on_bound:
        on_bound(minimum)
    boxes = level.boxes
    prefix = []
    for src,dst in inward_pairs(level,RAILS,bound):
        prefix.append(Move("rescue",src,dst,(level.bot,),inward=True))
        boxes = boxes - {src} | {dst}
    remaining = Level(level.bot, boxes, level.goals)
    if bound(boxes):
        plan = Plan("NO RAIL ROUTE", [], 0)
    else:
        if on_progress:
            on_progress(0, 1, 0)
        plan = step_bfs(remaining, bound, rail_limit, on_progress)
    if plan.status == "NO RAIL ROUTE":
        # Only an exhausted search or a proven deadlock permits another lift.
        # A user-specified state limit must never trigger a more costly plan.
        explored = plan.examined
        plan = solve_with_rescue(remaining, rescue_limit, bound, on_progress)
        plan.examined += explored
    if plan.status == "SOLVED":
        plan.moves = prefix + plan.moves
    plan.rescue_lower_bound = minimum
    return plan


def solve_with_rescue(level, limit, bound, on_progress):
    """Iterate rescue budgets, BFS on pushes + relocations. Walking costs zero."""
    minimum = bound(level.boxes)
    examined = 0
    for budget in range(max(1, minimum), len(level.boxes) + 1):
        if on_progress:
            on_progress(0, 1, budget)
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
                return Plan("SOLVED", moves[::-1], examined, minimum)
            free = RAILS - boxes
            reach = reachable(bot, free)
            key = (boxes, min(reach), left)
            if key in seen:
                continue
            seen.add(key)
            examined += 1
            if on_progress and examined % 16 == 0:
                on_progress(examined,len(parent),budget)
            # Keep BFS layers intact. Among siblings, continue the same
            # cylinder first, then prefer shorter actual walks to the pusher cell.
            previous = parent[state][1]
            last = previous.dst if previous and previous.kind == "push" else None
            pushes = []
            for src in sorted(boxes):
                other = boxes - {src}
                for d in DIRS:
                    behind, dst = shift(src, d, -1), shift(src, d)
                    if behind not in reach or dst not in free:
                        continue
                    moved = other | {dst}
                    child = (moved, src, left)
                    if child not in parent and bound(moved) <= left:
                        walk = tuple(trace(reach, behind))
                        move = Move("push", src, dst, walk)
                        pushes.append(((src != last, len(walk)), child, move))
            for _, child, move in sorted(pushes, key=lambda item: item[0]):
                parent[child] = state, move
                queue.append(child)
            for src in sorted(boxes) if left else ():
                other = boxes - {src}
                # Relocating src cannot improve the matching of the other boxes.
                if bound(other) >= left:
                    continue
                for dst in sorted(free):
                    moved = other | {dst}
                    if bound(moved) > left - 1:
                        continue
                    # The new cylinder can split the walking component. Try
                    # waiting on either side, even if the drop was occupied.
                    waiting = set(reach) - {dst}
                    while waiting:
                        park = bot if bot in waiting else min(waiting)
                        waiting.difference_update(reachable(park, RAILS - moved))
                        child = (moved, park, left - 1)
                        if child not in parent:
                            parent[child] = state, Move("rescue", src, dst, tuple(trace(reach, park)))
                            queue.append(child)
                if len(parent) > limit:
                    return Plan("STATE LIMIT", [], examined, minimum)
            if len(parent) > limit:
                return Plan("STATE LIMIT", [], examined, minimum)
        # One relocation per cylinder is a practical bound, not a proof
        # that solutions requiring repeated relocations cannot exist.
    return Plan("NO PLAN IN BUDGET", [], examined, minimum)
