"""Mouse editor for the same rail positions and JSON used by the BFS solver."""
import json
import math
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from config import CYLINDER_IDS
from playground_bfs import Level, RAILS, load_level
from playground_view import BLUE, GREEN, INK, MUTED, ORANGE, label
from playground_ui import visible

TITLE = "Playground | Layout editor"
WHITE = (255, 255, 255)
BUTTONS = (("C", "Clear"), ("Z", "Undo"), ("S", "Save"), ("L", "Load last"))


def point(cell):
    # Same clockwise rotation as the simulator. The paper only shows rail cells.
    row, col = cell
    return 68 + 72*(8-col), 125 + 72*row


def hit(x, y):
    cell = (round((y-125)/72), 8-round((x-68)/72))
    if cell in RAILS and math.dist(point(cell), (x,y)) <= 31:
        return cell


class Editor:
    def __init__(self, level, folder=Path("levels")):
        self.folder = folder
        self.history = []
        self.hover = self.result = None
        self.message = ""
        self.restore(level)

    def restore(self, level):
        self.bot = level.bot
        self.boxes, self.goals = set(level.boxes), set(level.goals)

    def remember(self):
        self.history.append((self.bot, self.boxes.copy(), self.goals.copy()))

    def validate(self):
        if not self.boxes or len(self.boxes) != len(self.goals):
            raise ValueError("Match the counts (at least one pair).")
        if len(self.boxes) > len(CYLINDER_IDS):
            raise ValueError(f"Maximum {len(CYLINDER_IDS)} cylinders.")
        return Level(self.bot, frozenset(self.boxes), frozenset(self.goals))

    def command(self, key):
        self.message = ""
        try:
            if key == "C":
                self.remember()
                self.boxes.clear()
                self.goals.clear()
            elif key == "Z" and self.history:
                self.bot, self.boxes, self.goals = self.history.pop()
            elif key == "S":
                level = self.validate()
                self.folder.mkdir(parents=True, exist_ok=True)
                path = self.folder / datetime.now().strftime("level_%Y%m%d_%H%M%S_%f.json")
                data = dict(bot=level.bot, boxes=sorted(level.boxes),
                            goals=sorted(level.goals))
                with path.open("x", encoding="utf-8") as f:
                    json.dump(data, f)
                self.message = "Saved " + path.name
                print("Saved:", path.resolve(), flush=True)
            elif key == "L":
                path = max(self.folder.glob("level_*.json"), default=None)
                if path is None:
                    self.message = "No saved layouts yet."
                    return
                level = load_level(path, None)
                self.remember()
                self.restore(level)
                self.message = "Loaded " + path.name
            elif key == "ENTER":
                self.result = self.validate()
        except (ValueError, OSError, TypeError, KeyError) as error:
            self.message = str(error)

    def mouse(self, event, x, y, flags, _=None):
        self.hover = cell = hit(x,y)
        if event not in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            return
        if event == cv2.EVENT_LBUTTONDOWN and 746 <= x < 1046:
            if 530 <= y < 589:
                self.command("ENTER")
            for i,(key,_) in enumerate(BUTTONS):
                if 354+39*i <= y < 390+39*i:
                    self.command(key)
            return
        if cell is None:
            return
        self.message = ""
        if event == cv2.EVENT_LBUTTONDOWN and flags & cv2.EVENT_FLAG_SHIFTKEY:
            if cell in self.boxes:
                self.message = "Move the cylinder first."
                return
            self.remember()
            self.bot = cell
            return
        items = self.boxes if event == cv2.EVENT_LBUTTONDOWN else self.goals
        if items is self.boxes and cell == self.bot:
            self.message = "Shift + click to move PocketBot."
            return
        if cell not in items and len(items) >= len(CYLINDER_IDS):
            self.message = f"Limit reached ({len(CYLINDER_IDS)})."
            return
        self.remember()
        items.symmetric_difference_update({cell})

    def render(self):
        img = np.full((660,1070,3), WHITE, np.uint8)
        img[:,716:] = (248,246,242)
        label(img,"PLAYGROUND   /   LAYOUT",36,49,.82,INK,2)
        label(img,"4 x 3 grid    /    5 cm per stop",395,48,.51,MUTED)
        for row in range(0,7,2):
            cv2.line(img,point((row,8)),point((row,0)),INK,10)
        for col in range(0,9,2):
            cv2.line(img,point((0,col)),point((6,col)),INK,10)
        for cell in RAILS:
            p = x,y = point(cell)
            cv2.circle(img,p,10,INK,-1,cv2.LINE_AA)
            cv2.circle(img,p,6,WHITE,-1,cv2.LINE_AA)
            if cell in self.goals:
                cv2.circle(img,p,29,WHITE,10,cv2.LINE_AA)
                cv2.circle(img,p,29,GREEN,6,cv2.LINE_AA)
            if cell in self.boxes:
                cv2.circle(img,p,21,ORANGE,-1,cv2.LINE_AA)
            if cell == self.bot:
                cv2.rectangle(img,(x-21,y-21),(x+21,y+21),BLUE,-1)
                label(img,"B",x-9,y+9,.8,WHITE,2)
            if self.hover == cell:
                cv2.circle(img,p,34,BLUE,2,cv2.LINE_AA)
        label(img,"Click again to remove an item.   Esc   Cancel",38,630,.55,MUTED)
        label(img,"INITIAL POSITIONS",746,49,.75,INK,2)
        for i,(name,help_text,color) in enumerate((
                (f"Cylinders   {len(self.boxes)}","Left click",ORANGE),
                (f"Goals         {len(self.goals)}","Right click",GREEN),
                ("PocketBot","Shift + left click",BLUE))):
            y = 110 + 77*i
            cv2.circle(img,(758,y-6),10,color,4 if i==1 else -1,cv2.LINE_AA)
            label(img,name,784,y,.63,INK,2)
            label(img,help_text,784,y+25,.5,MUTED)
        for i,(key,name) in enumerate(BUTTONS):
            y = 354+39*i
            cv2.rectangle(img,(746,y),(1045,y+35),WHITE,-1)
            label(img,name,760,y+24,.54)
            label(img,key,1010,y+24,.5,MUTED)
        cv2.rectangle(img,(746,530),(1045,588),INK,-1)
        label(img,"Run BFS",764,568,.7,WHITE,2)
        label(img,"Enter",972,566,.57,WHITE)
        label(img,self.message[:42],740,624,.42,INK)
        return img


def edit(level, message=""):
    editor = Editor(level)
    editor.message = message
    cv2.namedWindow(TITLE, cv2.WINDOW_AUTOSIZE)
    cv2.setMouseCallback(TITLE, editor.mouse)
    try:
        while editor.result is None:
            cv2.imshow(TITLE, editor.render())
            key = cv2.waitKey(25) & 255
            if key in (27, ord("q")) or not visible(TITLE):
                return None
            if key != 255:
                editor.command("ENTER" if key in (10,13) else chr(key).upper())
        return editor.result
    finally:
        if visible(TITLE):
            cv2.destroyWindow(TITLE)
