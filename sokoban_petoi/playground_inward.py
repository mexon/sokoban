"""Select interior drop points for edge pick-and-place rescues."""
import math


def interior(p):
    return 0 < p[0] < 6 and 0 < p[1] < 8


def inward_pairs(level, rails, bound):
    """Prefer direct edge deadlocks, then resolve competing edge assignments."""
    boxes = level.boxes
    while bound(boxes):
        options = []
        for src in boxes - level.goals:
            if interior(src) or bound(boxes-{src}) >= bound(boxes):
                continue
            for dst in rails - boxes - {level.bot}:
                if not interior(dst) or bound(boxes-{src}|{dst}) >= bound(boxes):
                    continue
                # Break ties by proximity to a goal.
                options.append((bool(bound.targets[src]),math.dist(src,dst),
                                min(math.dist(dst,g) for g in level.goals),src,dst))
        if options:
            *_,src,dst = min(options)
            yield src,dst
            boxes = boxes - {src} | {dst}
        else:
            return
