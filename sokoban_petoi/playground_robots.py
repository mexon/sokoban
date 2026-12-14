"""Playground physics, simulated camera and original Petoi feedback controller."""
import math
import random
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

import config
from core.controller import WaypointFollower, bearing_deg, align_command
from core.detection import MarkerDetector
from core.mapping import WorldMapper, WorldTracker, ObjectPose
from core.task import SokobanTask
from core.planner import build_grid, plan_path
from sim.simulator import SimWorld
from playground_bfs import HOME, load_level
from playground_ui import prepare, visible
from playground_schedule import schedule
from playground_view import board, pixel, label, BLUE, PURPLE, GREEN, ORANGE, INK, MUTED

from playground_scale import STEP, PX, RADIUS, PITCH, configure, world, screen
from playground_view import draw_petoi, zoom_field
DT = .1


class RescueTask(SokobanTask):
    def _obstacles(self, tracker, exclude=()):
        return super()._obstacles(tracker, exclude) + self.reserved_path


class PlaygroundWorld(SimWorld):
    def _draw_marker(self,img,mid,x,y,th):
        c = self.cfg
        old = c.MARKER_SIZE_CM
        try:
            if mid in c.CYLINDER_IDS:
                # SimWorld expands the black square by 1.5 for the white margin.
                c.MARKER_SIZE_CM = c.CYLINDER_TAG_CM / 1.5
            elif mid == c.ID_PETOI:
                c.MARKER_SIZE_CM = 5.6
            elif mid == c.ID_POCKETBOT:
                c.MARKER_SIZE_CM = 2.6
            super()._draw_marker(img,mid,x,y,th)
        finally:
            c.MARKER_SIZE_CM = old

    def _circle(self,img,x,y,r,color):
        super()._circle(img,x,y,self.cfg.CYLINDER_RADIUS,color)

    def _poly(self, img, pts_world, color):
        if color == (190, 190, 185):
            img[:] = self.background
        else:
            super()._poly(img, pts_world, color)


class Session:
    def __init__(self, level, plan, seed):
        self.level, self.plan = level, plan
        c = SimpleNamespace(**{k: v for k,v in vars(config).items() if k.isupper()})
        configure(c)
        w,h = c.FIELD_W,c.FIELD_H
        c.CORNER_MARKERS = {40:(0,0),41:(w,0),42:(w,h),43:(0,h)}
        c.SIM_POCKETBOT_MOVES = False
        c.SIM_IMAGE_NOISE = 0
        c.SIM_DT = DT
        self.ids = dict(zip(sorted(level.boxes), c.CYLINDER_IDS))
        if len(self.ids) != len(level.boxes):
            raise ValueError("Playground camera supports up to 10 cylinders")
        self.bot = level.bot
        scenario = dict(petoi=(*world(HOME),0), pocketbot=world(level.bot),
                        source=world(HOME), target=world(HOME))
        self.sim = sim = PlaygroundWorld(c, seed=seed if seed is not None else 1, scenario=scenario)
        sim.cyl = {mid: dict(x=world(p)[0], y=world(p)[1], theta=0, state="floor")
                   for p,mid in self.ids.items()}
        self.base = board(level,plan,seed)
        corners = [(0,0),(6,0),(6,8),(0,8)]
        transform = cv2.getPerspectiveTransform(np.float32(list(map(pixel,corners))),
                                               sim.w2i(list(map(world,corners))))
        sim.background = cv2.warpPerspective(self.base[:,:640], transform, (sim.img_w,sim.img_h),
                                             borderValue=(242,242,242))
        self.detector = MarkerDetector(c.ARUCO_DICT)
        self.mapper = WorldMapper(c)
        self.tracker = WorldTracker(c)
        self.camera = sim.render()
        self.path = []
        self.rail_path = []
        self.pb_phase = "IDLE"
        self.parallel = None
        self.reserved = []
        self.overlap = 0
        self.step = 0
        self.phase = "READY"
        self.result = None
        self.detections = {}
        self.stream = self.execute()

    def tick(self):
        sim = self.sim
        # One shared physics, camera and tracker update per simulation frame.
        if self.parallel is not None:
            pb = (sim.pb["x"], sim.pb["y"])
            if math.dist(pb, sim.petoi[:2]) < sim.cfg.CARRY_RADIUS + math.hypot(*sim.cfg.POCKETBOT_SIZE)/2 + 2:
                self.pb_phase = "WAIT"
            elif next(self.parallel, False):
                self.overlap += 1
            else:
                self.parallel = None
                self.pb_phase = "IDLE"
        sim.step(DT)
        self.camera = sim.render()
        self.detections = self.detector.detect(self.camera)
        if self.mapper.update(self.detections):
            self.tracker.update(self.detections,self.mapper,sim.t)
        else:
            sim.set_motion("stop")

    def rescue(self, src, dst):
        sim,c = self.sim,self.sim.cfg
        if dst in self.ids or dst == self.bot:
            return False
        c.SOURCE_CYLINDER_ID = self.ids[src]
        # Supply an empty rail location to the original placement controller.
        c.TARGET_CYLINDER_ID = -1
        task = RescueTask(c,sim)
        start = sim.t
        print("Rescue",src,"->",dst,flush=True)
        while not task.finished and sim.t-start < c.TASK_TIMEOUT:
            self.tick()
            task.reserved_path = [p for segment in self.reserved for p in segment]
            self.tracker.objects[-1] = ObjectPose(-1,"cylinder",*world(dst),0,sim.t)
            task.step(self.tracker,sim.t)
            self.phase = task.state
            self.path = task.path if task.state.startswith("NAV") else []
            yield
        self.tracker.objects.pop(-1,None)
        sim.set_motion("stop")
        self.path = []
        obj = sim.cyl[c.SOURCE_CYLINDER_ID]
        ok = (task.state == "SUCCESS" and obj["state"] == "floor"
              and math.dist((obj["x"],obj["y"]),world(dst)) <= c.STACK_TOL)
        if not ok:
            print(task.state,task.result_reason)
            return False
        # Snap a verified drop to its discrete rail cell before resuming BFS.
        obj["x"],obj["y"] = world(dst)
        self.ids[dst] = self.ids.pop(src)
        self.phase = "RETURN HOME"
        grid = build_grid(c,task._obstacles(self.tracker),c.ROBOT_RADIUS)
        self.path = plan_path(grid,tuple(sim.petoi[:2]),world(HOME),c.ROBOT_RADIUS+4)
        if not self.path:
            return False
        follower = WaypointFollower(c,self.path)
        start = sim.t
        while not follower.done and sim.t-start < 90:
            self.tick()
            pose = self.tracker.get(c.ID_PETOI,sim.t,c.LOST_TIMEOUT)
            sim.set_motion(follower.step(pose) if pose else "stop")
            yield
        self.path = []
        sim.set_motion("stop")
        if not follower.done:
            return False
        # Park parallel to the top edge so the extended claw clears the paper.
        self.phase = "PARK"
        start = sim.t
        while sim.t-start < 12:
            self.tick()
            pose = self.tracker.get(c.ID_PETOI,sim.t,c.LOST_TIMEOUT)
            cmd = align_command(c,pose,0) if pose else "stop"
            sim.set_motion(cmd or "stop")
            yield
            if cmd is None:
                return True
        sim.set_motion("stop")
        return False

    def rail(self, dst, push=None):
        sim = self.sim
        pb = sim.pb
        a,b = world(self.bot),world(dst)
        pb["theta"] = bearing_deg(a,b)
        self.rail_path = [a,world(push) if push is not None else b]
        # Drive up to the cylinder, maintain contact, then reverse to the rail cell.
        gap = sim.cfg.POCKETBOT_SIZE[0]/2 + sim.cfg.CYLINDER_RADIUS
        phases = [(0,STEP)] if push is None else [(0,2*STEP-gap),(2*STEP-gap,STEP)]
        for lo,hi in phases:
            n = math.ceil(abs(hi-lo)/(sim.cfg.SIM_POCKETBOT_SPEED*DT))
            for i in range(1,n+1):
                travel = lo+(hi-lo)*i/n
                def at(distance):
                    return tuple(x+(y-x)*distance/STEP for x,y in zip(a,b))
                pb["x"],pb["y"] = at(travel)
                if push is not None and hi>lo:
                    obj = sim.cyl[self.ids[dst]]
                    obj["x"],obj["y"] = at(max(STEP,travel+gap))
                self.pb_phase = "WALK" if push is None else "PUSH"
                yield True
        if push is not None:
            self.ids[push] = self.ids.pop(dst)
        self.bot = dst
        self.rail_path = []
        self.pb_phase = "IDLE"

    def drive(self, moves, concurrent=False):
        for move in moves:
            for point in move.walk[1:]:
                yield from self.rail(point)
                if concurrent:
                    self.reserved.pop(0)
            if move.kind == "push":
                yield from self.rail(move.src,move.dst)
                if concurrent:
                    self.reserved.pop(0)
                    self.step += 1

    def finish_drive(self, drive):
        for _ in drive:
            self.phase = self.pb_phase
            self.tick()
            yield

    def reserve(self, moves):
        # Reserve the swept corridor, including cylinder contact and reverse.
        radius = math.hypot(*self.sim.cfg.POCKETBOT_SIZE)/2
        def corridor(a,b,steps):
            return [(*world(tuple(x+(y-x)*i/steps for x,y in zip(a,b))),radius)
                    for i in range(steps+1)]
        for move in moves:
            for a,b in zip(move.walk,move.walk[1:]):
                yield corridor(a,b,2)
            yield corridor(move.walk[-1],move.dst,4)

    def execute(self):
        if self.plan.status != "SOLVED":
            return self.plan.status
        for move, concurrent in schedule(self.level,self.plan.moves):
            self.step += 1
            yield from self.finish_drive(self.drive([move]))
            if move.kind == "rescue":
                if concurrent:
                    print("Concurrent pushes:", [(m.src,m.dst) for m in concurrent],flush=True)
                    self.reserved = list(self.reserve(concurrent))
                    self.parallel = self.drive(concurrent, concurrent=True)
                if not (yield from self.rescue(move.src,move.dst)):
                    return "RESCUE FAILED"
                if self.parallel is not None:
                    remaining, self.parallel = self.parallel, None
                    yield from self.finish_drive(remaining)
        if set(self.ids) != self.level.goals:
            return "CHECK FAILED"
        return "SOLVED"

    def advance(self):
        if self.result is None:
            try:
                next(self.stream)
            except StopIteration as end:
                self.phase = self.result = end.value
                self.path = []
                print(self.result,round(self.sim.t,1),"s, collisions:",self.sim.collisions,
                      "overlap:",round(self.overlap*DT,1),"s",flush=True)

    def render(self, paused=False):
        sim = self.sim
        view = np.full((800,1260,3), (248,246,242),np.uint8)
        view[:74] = INK
        label(view,"PLAYGROUND   /   ROBOT SIM",22,32,.65,(255,255,255),2)
        label(view,"SIMULATED CAMERA     +     ARUCO",22,58,.45,(214,208,202))
        label(view,"RAIL MAP     /     "+("PAUSED" if paused else self.phase),655,44,.7,(255,255,255),2)
        cam = self.camera.copy()
        for mid,corners in self.detections.items():
            pts = np.int32(corners)
            cv2.polylines(cam,[pts],True,GREEN,2)
            label(cam,str(mid),*pts[0],.5,INK,2)
        height = round(492*cam.shape[0]/cam.shape[1])
        view[154:154+height,18:510] = cv2.resize(cam,(492,height),interpolation=cv2.INTER_AREA)
        label(view,f"Rails   {4*PITCH:g} x {3*PITCH:g} cm      Grid   {PITCH:g} x {PITCH:g} cm",24,123,.55,MUTED)
        field = self.base[:,:640].copy()
        if self.rail_path:
            pts = np.int32([screen(*p) for p in self.rail_path])
            cv2.polylines(field,[pts],False,BLUE,6,cv2.LINE_AA)
        if len(self.path)>1:
            pts = np.int32([screen(*p) for p in self.path])
            cv2.polylines(field,[pts],False,(148,177,255),6,cv2.LINE_AA)
        x,y,theta = sim.petoi
        dog = screen(x,y)
        draw_petoi(field,dog,math.radians(theta))
        u,v = screen(sim.pb["x"],sim.pb["y"])
        r = round(PX*sim.cfg.POCKETBOT_SIZE[0]/2)
        cv2.rectangle(field,(u-r,v-r),(u+r,v+r),BLUE,-1)
        label(field,"B",u-6,v+6,.52,(255,255,255),2)
        for cy in sim.cyl.values():
            pt = screen(cy["x"],cy["y"])
            cv2.circle(field,pt,round(PX*RADIUS),ORANGE,-1,cv2.LINE_AA)
        view[80:760,680:1224] = cv2.resize(zoom_field(field,dog),(544,680))
        label(view,f"Time   {sim.t:.1f} s       Action   {self.step}/{len(self.plan.moves)}",24,714,.56,INK,2)
        action = sim.action or sim.motion
        label(view,f"Petoi   {action}      Collisions   {sim.collisions}",24,744,.52)
        label(view,"Space  Pause    E  Edit    R  Reset    N  Replay    S  Shot    V  Record    Q  Quit",24,783,.46,MUTED)
        label(view,"P   Petoi",530,140,.49,PURPLE,2)
        label(view,"B   PocketBot",530,176,.46,BLUE,2)
        label(view,"Cylinder",530,230,.46,ORANGE,2)
        label(view,"Goal",530,266,.46,GREEN,2)
        label(view,"BFS",530,352,.54,INK,2)
        label(view,f"{self.plan.examined:,} states",530,382,.44)
        count = sum(m.kind=="rescue" for m in self.plan.moves)
        label(view,f"{count} rescues",530,412,.44)
        inward = sum(m.inward for m in self.plan.moves)
        label(view,f"{len(self.plan.moves)-count} bot pushes",530,442,.44)
        label(view,f"Rescue LB: {self.plan.rescue_lower_bound}",530,472,.44,MUTED)
        label(view,f"incl. {inward} edge",530,508,.44,INK,2)
        label(view,f"{self.plan.steps} bot steps",530,535,.44,INK,2)
        label(view,"PocketBot",530,570,.49,BLUE,2)
        label(view,self.pb_phase,530,596,.48,BLUE,2)
        label(view,"Overlap",530,640,.46,MUTED)
        label(view,f"{self.overlap*DT:.1f} s",530,664,.48,INK,2)
        return view


class Recorder:
    def __init__(self, fps):
        self.fps = fps
        self.writer = None
        self.path = None
        self.frames = 0

    def start(self, frame):
        folder = Path("logs")
        folder.mkdir(exist_ok=True)
        self.path = folder / datetime.now().strftime("robots_%Y%m%d_%H%M%S_%f.mp4")
        writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"mp4v"),
                                 self.fps, frame.shape[1::-1])
        if not writer.isOpened():
            raise RuntimeError(f"Cannot create recording: {self.path}")
        self.writer = writer
        self.frames = 0
        print("Recording:", self.path.resolve(), flush=True)

    def write(self, frame):
        self.writer.write(frame)
        self.frames += 1

    def stop(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
            print("Saved:", self.path.resolve(), flush=True)

    def show_status(self, frame, paused):
        if self.writer is not None:
            seconds = int(self.frames / self.fps)
            status = "REC PAUSED" if paused else f"REC  {seconds//60:02}:{seconds%60:02}"
            cv2.circle(frame, (466,30), 7, (75,75,255), -1, cv2.LINE_AA)
            label(frame,status,483,36,.55,(255,255,255),2)
        elif self.path:
            label(frame,"Saved: " + self.path.as_posix(),680,783,.46,GREEN)


def run(args):
    title = "Playground | Petoi + PocketBot"
    seed = args.seed
    custom = getattr(args,"custom",None)
    recording = Recorder(args.speed/DT)
    try:
        while True:
            level = custom or load_level(args.level,seed)
            prepared = prepare(title,level,args)
            if prepared is None:
                return
            updated, plan = prepared
            if updated != level:
                custom = level = updated
            print(plan.status, "BFS states:",plan.examined,"seed:",seed,flush=True)
            for m in plan.moves:
                print(m.kind,m.src,"->",m.dst)
            session = Session(level,plan,seed)
            auto_start = args.record
            paused = False
            while True:
                start = time.monotonic()
                active = not paused and session.result is None
                if active:
                    session.advance()
                if auto_start or recording.writer is not None or not args.headless:
                    frame = session.render(paused)
                    if auto_start:
                        recording.start(frame)
                        auto_start = False
                    if recording.writer is not None and active:
                        recording.write(frame)
                        if session.result:
                            recording.stop()
                if args.headless:
                    if session.result:
                        if session.result != "SOLVED":
                            raise SystemExit(session.result)
                        return
                    continue
                # Keep the recording indicator out of the exported video.
                preview = frame.copy()
                recording.show_status(preview, paused)
                cv2.imshow(title,preview)
                delay = 40 if paused or session.result else max(1,round(1000*(DT/args.speed-time.monotonic()+start)))
                key = cv2.waitKey(delay) & 255
                if key == ord("q") or not visible(title):
                    return
                if key in (ord("e"),ord("E")):
                    from playground_editor import edit
                    updated = edit(level)
                    if updated is None:
                        continue
                    recording.stop()
                    custom = updated
                    break
                if key in (ord("r"),ord("n")):
                    recording.stop()
                    if key == ord("r") and not args.level and custom is None:
                        seed = random.randrange(1000000)
                    break
                if key in (ord("v"),ord("V")) and not session.result:
                    if recording.writer is None:
                        recording.start(frame)
                        recording.write(frame)
                    else:
                        recording.stop()
                if key == ord("s"):
                    Path("logs").mkdir(exist_ok=True)
                    cv2.imwrite(time.strftime("logs/robots_%Y%m%d_%H%M%S.png"),frame)
                if key == 32 and not session.result:
                    paused = not paused
    finally:
        recording.stop()
        if not args.headless:
            cv2.destroyAllWindows()
