"""Reorder independent pushes without changing the BFS action set."""
from dataclasses import replace
from math import dist

from playground_bfs import RAILS, HOME, reachable, trace
from playground_scale import BODY, BOT, RADIUS, STEP


def approach(move):
    return tuple(2*a-b for a,b in zip(move.src, move.dst))


def reroute(rails, boxes, bot, moves):
    """Replay the suffix, preserving each rescue's chosen waiting component."""
    routed = []
    for m in moves:
        if m.src not in boxes or m.dst in boxes:
            return None
        wait = approach(m) if m.kind == "push" else m.walk[-1]
        parents = reachable(bot, rails - boxes)
        if wait not in parents or wait == m.dst:
            return None
        routed.append(replace(m, walk=tuple(trace(parents, wait))))
        bot = m.src if m.kind == "push" else wait
        boxes = boxes - {m.src} | {m.dst}
    return routed


def schedule(level, moves):
    """Yield (primary action, concurrent pushes) batches in execution order."""
    boxes, bot = level.boxes, level.bot
    pending = list(moves)
    # Finish all edge pickups before starting the BFS route.
    while pending and pending[0].inward:
        move = pending.pop(0)
        yield move, []
        boxes = boxes - {move.src} | {move.dst}
    while pending:
        index = next((i for i,m in enumerate(pending) if m.kind == "rescue"), None)
        if index is None:
            for move in pending:
                yield move, []
            return
        rescue = pending[index]
        # Bring a rescue forward only if the original pushes still work.
        rest = pending[:index] + pending[index+1:]
        if index:
            reordered = reroute(RAILS, boxes, bot, [rescue] + rest)
            if reordered is None:
                m = pending.pop(0)
                yield m, []
                boxes = boxes - {m.src} | {m.dst}
                bot = m.src
                continue
            rescue, rest = reordered[0], reordered[1:]
        bot = rescue.walk[-1]
        boxes = boxes - {rescue.src} | {rescue.dst}
        # Keep clear of the pickup, drop, backing space and home pose.
        # Keep the departure side open. Return is planned later against
        # only the rail segments that PocketBot has not yet cleared.
        def outside_departure(p):
            if dist(p, HOME) > 1.2:
                return True
            return sum((x-h)*(y-h) for x,y,h in zip(p,rescue.src,HOME)) <= 0
        # Leave space beside Petoi for the carried cylinder and passing bot.
        clearance = (BODY[1]/2 + RADIUS + BOT/2) / STEP
        safe = {p for p in RAILS if outside_departure(p) and
                min(dist(p, rescue.src), dist(p, rescue.dst)) >= clearance}
        parallel = []
        while bot in safe:
            parents = reachable(bot, safe - boxes)
            candidates = []
            for i,m in enumerate(rest):
                if m.kind == "rescue":
                    break
                behind = approach(m)
                if (m.src in boxes & safe and m.dst in safe - boxes and behind in parents):
                    walk = tuple(trace(parents,behind))
                    candidates.append((len(walk),i,replace(m,walk=walk)))
            for _,i,m in sorted(candidates):
                after = boxes - {m.src} | {m.dst}
                suffix = reroute(RAILS, after, m.src, rest[:i] + rest[i+1:])
                if suffix is not None:
                    parallel.append(m)
                    boxes, bot, rest = after, m.src, suffix
                    break
            else:
                break
        yield rescue, parallel
        pending = rest
