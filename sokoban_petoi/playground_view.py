"""OpenCV animation and off-rail Petoi routing for the Playground simulation."""
import math
import random
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from core.planner import GridMap, astar, smooth_path
from playground_bfs import HOME, load_level, solve

WIDTH, HEIGHT = 1000, 804
INK, MUTED = (54, 39, 23), (112, 100, 85)
BLUE, ORANGE, GREEN, PURPLE = (201, 104, 29), (34, 137, 233), (106, 147, 13), (181, 76, 133)


def petoi_route(start, end, blocked):
    # Relative units, one rail step = 8 cells. Clearance below half a
    # step leaves an open corridor between any two stationary objects.
    grid = GridMap(57, 73, 1)
    def cell(p):
        return (p[0] * 8 + 4.5, p[1] * 8 + 4.5)
    for p in blocked:
        grid.add_circle(*cell(p), 3.6)
    raw = astar(grid, cell(start), cell(end))
    if not raw:
        raise ValueError("No collision-free Petoi route in this model")
    return [((x - 4.5) / 8, (y - 4.5) / 8) for x, y in smooth_path(grid, raw)]


@dataclass
class Leg:
    name: str
    step: int
    bot: tuple
    boxes: set
    path: list

    @property
    def duration(self):
        return max(.4, sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:])) / 2.8)


def animate(level, plan):
    bot, boxes = level.bot, set(level.boxes)
    legs = []
    for i, action in enumerate(plan.moves, 1):
        a, b = action.src, action.dst
        if len(action.walk) > 1:
            legs.append(Leg("Walk", i, bot, boxes, list(action.walk)))
        bot = action.walk[-1]
        others = boxes - {a}
        if action.kind == "push":
            legs.append(Leg("Push", i, bot, others, [a, b]))
            bot = a
        else:
            blocked = others | level.walls | {bot}
            legs.append(Leg("Pick up", i, bot, boxes, petoi_route(HOME, a, blocked)))
            legs.append(Leg("Carry", i, bot, others, petoi_route(a, b, blocked)))
            legs.append(Leg("Withdraw", i, bot, others | {b}, petoi_route(b, HOME, blocked)))
        boxes = others | {b}
    legs.append(Leg(plan.status, len(plan.moves), bot, boxes, [HOME]))
    return legs


def interpolate(path, fraction):
    lengths = [math.dist(a, b) for a, b in zip(path, path[1:])]
    left = fraction * sum(lengths)
    for a, b, length in zip(path, path[1:], lengths):
        if left <= length and length:
            return tuple(x + (y - x) * left / length for x, y in zip(a, b))
        left -= length
    return path[-1]


def pixel(p):
    return (68 + round(88 * p[0]), 50 + round(88 * p[1]))


def label(img, s, x, y, size=.55, color=INK, weight=1):
    cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, color, weight, cv2.LINE_AA)


def board(level, plan, seed):
    img = np.full((HEIGHT, WIDTH, 3), 255, np.uint8)
    path = Path(__file__).with_name("playground.png")
    gray = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_GRAYSCALE)
    # Locate the four vertical and five horizontal track centre lines.
    def centers(axis):
        profile = (gray < 128).mean(axis=axis)
        indices = np.flatnonzero(profile > .5)
        return [int(round(group.mean())) for group in np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1)]
    xs, ys = centers(0), centers(1)
    if len(xs) != 4 or len(ys) != 5:
        raise ValueError("Expected a 4 x 5 Playground track")
    margin = round((xs[-1] - xs[0]) / 12)
    padded = cv2.copyMakeBorder(gray, margin, margin, margin, margin, cv2.BORDER_CONSTANT, value=255)
    crop = padded[ys[0]:ys[-1]+2*margin, xs[0]:xs[-1]+2*margin]
    tile = cv2.resize(crop, (616, 792), interpolation=cv2.INTER_AREA)
    img[6:798, 24:640] = cv2.cvtColor(tile, cv2.COLOR_GRAY2BGR)
    for i in range(7):
        label(img, str(i), 63 + i*88, 22, .43, MUTED)
    for i in range(9):
        label(img, str(i), 13, 55 + i*88, .43, MUTED)
    for p in level.walls:
        x, y = pixel(p)
        cv2.rectangle(img, (x-19,y-19), (x+19,y+19), MUTED, -1)
        cv2.drawMarker(img, (x,y), (255,255,255), cv2.MARKER_TILTED_CROSS, 22, 3)
    for p in level.goals:
        cv2.circle(img, pixel(p), 24, GREEN, 6, cv2.LINE_AA)
    img[:, 650:] = (248, 246, 242)
    label(img, "PLAYGROUND", 678, 65, 1.05, INK, 2)
    label(img, "BFS   /   " + ("Corner demo" if seed is None else str(seed)), 680, 99, .54, MUTED)
    for i, (color, name) in enumerate([(BLUE,"PocketBot"), (PURPLE,"Petoi"), (ORANGE,"Cylinder"), (GREEN,"Goal"), (MUTED,"Obstacle")]):
        y = 420 + 36*i
        cv2.circle(img, (692,y-5), 9, color, 3 if color == GREEN else -1, cv2.LINE_AA)
        label(img, name, 718, y)
    for i, text in enumerate(["SPACE   Pause / resume", "R   New layout    N   Replay", "S   Screenshot    Q   Quit"]):
        label(img, text, 680, 670 + 33*i, .51, MUTED)
    label(img, f"{plan.examined:,} states explored", 680, 346, .52, MUTED)
    return img


def render(base, leg, fraction, plan, paused):
    img = base.copy()
    pos = interpolate(leg.path, fraction)
    bot, dog = leg.bot, HOME
    boxes = list(leg.boxes)
    if leg.name == "Walk":
        bot = pos
    elif leg.name == "Push":
        bot = interpolate([bot, leg.path[0]], fraction)
        boxes.append(pos)
    elif leg.name in ("Pick up", "Carry", "Withdraw"):
        dog = pos
    color = BLUE if leg.name in ("Push", "Walk") else PURPLE
    if len(leg.path) > 1:
        cv2.polylines(img, [np.array(list(map(pixel, leg.path)), np.int32)], False, color, 4, cv2.LINE_AA)
    for box in boxes:
        cv2.circle(img, pixel(box), 16, ORANGE, -1, cv2.LINE_AA)
    for at, c, name in [(bot, BLUE, "B"), (dog, PURPLE, "P")]:
        x, y = pixel(at)
        cv2.circle(img, (x,y), 18, c, -1, cv2.LINE_AA)
        label(img, name, x-7, y+7, .62, (255,255,255), 2)
    if leg.name == "Carry":
        cv2.circle(img, pixel(dog), 20, ORANGE, 5, cv2.LINE_AA)
    label(img, "PAUSED" if paused else leg.name.upper(), 680, 177, .73, GREEN if leg.name == "SOLVED" else INK, 2)
    label(img, f"Action   {leg.step} / {len(plan.moves)}", 680, 217)
    rescues = sum(m.kind == "rescue" for m in plan.moves)
    label(img, f"Planned pushes     {len(plan.moves)-rescues}", 680, 277)
    label(img, f"Petoi rescues         {rescues}", 680, 310)
    return img


def run(args):
    seed, writer = args.seed, None
    title = "Playground BFS"
    try:
        while True:
            level = load_level(args.level, seed)
            plan = solve(level, args.max_states)
            print(plan.status, "| states:", plan.examined, "| seed:", seed, "|", level)
            for i, move in enumerate(plan.moves, 1):
                print(i, "walk", move.walk, move.kind, move.src, "->", move.dst)
            legs = animate(level, plan)
            base = board(level, plan, Path(args.level).stem if args.level else seed)
            if args.record and writer is None:
                Path("logs").mkdir(exist_ok=True)
                name = time.strftime("logs/playground_%Y%m%d_%H%M%S.mp4")
                writer = cv2.VideoWriter(name, cv2.VideoWriter_fourcc(*"mp4v"), 30, (WIDTH, HEIGHT))
                if not writer.isOpened():
                    raise RuntimeError("Cannot open video writer")
                print(name)
            if args.headless and not args.record:
                return
            index, elapsed, paused = 0, 0., False
            while True:
                leg = legs[index]
                frame = render(base, leg, min(1., elapsed / leg.duration), plan, paused)
                if writer is not None:
                    writer.write(frame)
                if args.headless:
                    key = -1
                else:
                    cv2.imshow(title, frame)
                    key = cv2.waitKey(33) & 255
                    if key == ord("q") or cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) < 1:
                        return
                if key == ord("r"):
                    if not args.level:
                        seed = random.randrange(1000000)
                    break
                if key == ord("n"):
                    index, elapsed, paused = 0, 0., False
                    continue
                if key == ord("s"):
                    Path("logs").mkdir(exist_ok=True)
                    cv2.imwrite(time.strftime("logs/playground_%Y%m%d_%H%M%S.png"), frame)
                if key == 32:
                    paused = not paused
                if not paused:
                    elapsed += args.speed / 30
                    if elapsed >= leg.duration:
                        if index < len(legs) - 1:
                            index, elapsed = index + 1, 0.
                        elif args.headless:
                            return
    finally:
        if writer is not None:
            writer.release()
        if not args.headless:
            cv2.destroyAllWindows()
