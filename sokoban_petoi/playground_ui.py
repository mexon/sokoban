"""Shared HighGUI lifetime and solver progress for the two Playground modes."""
from time import monotonic

import cv2
import numpy as np

from playground_bfs import DEFAULT_LIMIT, report_bound, solve, state_limit


def visible(title):
    try:
        return cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1
    except cv2.error as error:
        # On Qt, closing the last window may already have destroyed guiReceiver.
        if "guiReceiver" in str(error) or getattr(error, "code", None) == -27:
            return False
        raise


class StopSearch(Exception):
    pass


def prepare(title, level, args):
    """Never start a simulation with an incomplete plan."""
    if not args.headless:
        cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE)
    last = 0.

    def progress(examined, stored, budget):
        nonlocal last
        if args.headless or (examined and monotonic() - last < .12):
            return
        last = monotonic()
        cap = args.max_states or (DEFAULT_LIMIT if budget else state_limit(level))
        frame = np.full((390,760,3), (248,246,242), np.uint8)
        for i,line in enumerate(("PLAYGROUND   /   BFS", f"Rescue budget   {budget}",
                                 f"Explored   {examined:,}      Stored   {stored:,} / {cap:,}",
                                 "E   Edit layout       Q   Quit")):
            cv2.putText(frame,line,(36,76+77*i),cv2.FONT_HERSHEY_SIMPLEX,
                        .7,(54,39,23),2 if not i else 1,cv2.LINE_AA)
        cv2.imshow(title,frame)
        key = cv2.waitKey(1) & 255
        if key in (27,ord("q")) or not visible(title):
            raise StopSearch("quit")
        if key in (ord("e"),ord("E")):
            raise StopSearch("edit")

    while True:
        try:
            plan = solve(level,args.max_states,on_bound=report_bound,on_progress=progress)
            if plan.status == "SOLVED":
                print("Planned PocketBot steps:", plan.steps, flush=True)
                return level, plan
            message = ("State limit reached. Try a new layout." if plan.status == "STATE LIMIT"
                       else "No plan in budget. Edit to retry.")
            print(plan.status, "BFS states explored:",plan.examined,
                  "limit on stored states:",args.max_states or "auto",flush=True)
            if args.headless:
                raise SystemExit(plan.status)
        except StopSearch as request:
            if str(request) == "quit":
                return None
            message = "Search cancelled. Edit to retry."
        from playground_editor import edit
        cv2.destroyWindow(title)
        level = edit(level, message)
        if level is None:
            return None
        cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE)
