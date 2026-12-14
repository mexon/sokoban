"""OpenCV animation and off-rail Petoi routing for the Playground simulation."""
import math
import random
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from core.planner import GridMap, astar, smooth_path
from playground_bfs import HOME, load_level
from playground_ui import prepare, visible
from playground_scale import pixel, PX, PAPER, RADIUS, BOT, BODY, GRIP

WIDTH, HEIGHT = 1000, 804
INK, MUTED = (54, 39, 23), (112, 100, 85)
BLUE, ORANGE, GREEN, PURPLE = (201, 104, 29), (34, 137, 233), (106, 147, 13), (181, 76, 133)


def petoi_route(start, end, blocked):
    # Relative units, one rail step = 8 cells. Clearance below half a
    # step leaves an open corridor between any two stationary objects.
    grid = GridMap(81, 73, 1)
    def cell(p):
        return (p[0] * 8 + 28.5, p[1] * 8 + 4.5)
    for p in blocked:
        grid.add_circle(*cell(p), 3.6)
    raw = astar(grid, cell(start), cell(end))
    if not raw:
        raise ValueError("No collision-free Petoi route in this model")
    return [((x - 28.5) / 8, (y - 4.5) / 8) for x, y in smooth_path(grid, raw)]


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
            blocked = others | {bot}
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
    img[:,:640] = (220,224,226)
    w,h = (round(v*PX) for v in PAPER)
    tile = cv2.resize(cv2.rotate(gray,cv2.ROTATE_90_CLOCKWISE), (w,h), interpolation=cv2.INTER_AREA)
    x,y = (640-w)//2,(804-h)//2
    img[y:y+h,x:x+w] = cv2.cvtColor(tile,cv2.COLOR_GRAY2BGR)
    for p in level.goals:
        cv2.circle(img, pixel(p), round(PX*RADIUS)+3, GREEN, 3, cv2.LINE_AA)
    img[:, 650:] = (248, 246, 242)
    label(img, "PLAYGROUND", 678, 65, 1.05, INK, 2)
    label(img, "BFS   /   " + ("Corner demo" if seed is None else str(seed)), 680, 99, .54, MUTED)
    for i, (color, name) in enumerate([(BLUE,"PocketBot"), (PURPLE,"Petoi"), (ORANGE,"Cylinder"), (GREEN,"Goal")]):
        y = 420 + 36*i
        cv2.circle(img, (692,y-5), 9, color, 3 if color == GREEN else -1, cv2.LINE_AA)
        label(img, name, 718, y)
    for i, text in enumerate(["SPACE   Pause    E   Edit", "R   Reset    N   Replay", "S   Screenshot    Q   Quit"]):
        label(img, text, 680, 670 + 33*i, .51, MUTED)
    label(img, f"{plan.examined:,} states explored", 680, 346, .52, MUTED)
    return img


def draw_petoi(img, center, angle):
    x,y = center
    f = np.array([math.cos(angle),-math.sin(angle)])
    side = np.array([-f[1],f[0]])
    def point(a,b):
        return tuple(np.rint(center + PX*(a*f+b*side)).astype(int))
    length,width = BODY[0]/2,BODY[1]/2
    cv2.line(img,center,point(GRIP,0),PURPLE,7,cv2.LINE_AA)
    for sign in (-1,1):
        cv2.line(img,point(GRIP-2,0),point(GRIP,sign*1.5),PURPLE,4,cv2.LINE_AA)
        for end in (-1,1):
            cv2.line(img,point(end*(length-1),sign*(width-2)),
                     point(end*(length-1),sign*(width-.6)),INK,9,cv2.LINE_AA)
    corners = np.int32([point(i*length,j*(width-1.5)) for i,j in ((1,1),(1,-1),(-1,-1),(-1,1))])
    cv2.fillConvexPoly(img,corners,PURPLE,cv2.LINE_AA)
    label(img,"P",x-9,y+9,.83,(255,255,255),2)


def zoom_field(img, dog):
    # Follow the robot outside the paper, retaining the whole rail network.
    x = max(60,min(160,dog[0]-210))
    y = max(100,min(180,dog[1]-262))
    return img[y:y+525,x:x+420]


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
        cv2.circle(img, pixel(box), round(PX*RADIUS), ORANGE, -1, cv2.LINE_AA)
    x,y = pixel(bot)
    r = round(PX*BOT/2)
    cv2.rectangle(img,(x-r,y-r),(x+r,y+r),BLUE,-1)
    label(img,"B",x-6,y+6,.52,(255,255,255),2)
    center = pixel(dog)
    draw_petoi(img,center,0)
    if leg.name == "Carry":
        cv2.circle(img, pixel(dog), 20, ORANGE, 5, cv2.LINE_AA)
    img[:,:640] = cv2.resize(zoom_field(img,center),(640,804))
    label(img, "PAUSED" if paused else leg.name.upper(), 680, 177, .73, GREEN if leg.name == "SOLVED" else INK, 2)
    label(img, f"Action   {leg.step} / {len(plan.moves)}", 680, 217)
    label(img, f"PocketBot steps   {plan.steps}", 680, 247)
    rescues = sum(m.kind == "rescue" for m in plan.moves)
    inward = sum(m.inward for m in plan.moves)
    label(img, f"PocketBot pushes   {len(plan.moves)-rescues}", 680, 277)
    label(img, f"Petoi   {rescues} lifts ({inward} edge)", 680, 310)
    return img


def run(args):
    seed, writer = args.seed, None
    custom = getattr(args,"custom",None)
    title = "Playground BFS"
    try:
        while True:
            level = custom or load_level(args.level, seed)
            prepared = prepare(title,level,args)
            if prepared is None:
                return
            updated, plan = prepared
            if updated != level:
                custom = level = updated
            print(plan.status, "| states:", plan.examined, "| seed:", seed, "|", level)
            for i, move in enumerate(plan.moves, 1):
                print(i, "walk", move.walk, move.kind, move.src, "->", move.dst)
            legs = animate(level, plan)
            name = "Custom" if custom else (Path(args.level).stem if args.level else seed)
            base = board(level, plan, name)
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
                    if key == ord("q") or not visible(title):
                        return
                if key in (ord("e"),ord("E")):
                    from playground_editor import edit
                    updated = edit(level)
                    if updated is None:
                        continue
                    custom = updated
                    break
                if key == ord("r"):
                    if not args.level and custom is None:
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
