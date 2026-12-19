"""Belegungsgitter, A*-Pfadplanung und Wahl der Greif-/Abstellposition."""
import heapq
import math

import numpy as np


class GridMap:
    """Belegungsgitter. occ[i, j] = True bedeutet belegt.
    Zeile i entspricht y, Spalte j entspricht x."""

    def __init__(self, width, height, res):
        self.w, self.h, self.res = width, height, res
        self.nx = int(math.ceil(width / res))
        self.ny = int(math.ceil(height / res))
        self.occ = np.zeros((self.ny, self.nx), dtype=bool)
        jj, ii = np.meshgrid(np.arange(self.nx), np.arange(self.ny))
        self._cx = (jj + 0.5) * res
        self._cy = (ii + 0.5) * res

    def copy(self):
        g = GridMap.__new__(GridMap)
        g.__dict__.update(self.__dict__)
        g.occ = self.occ.copy()
        return g

    def to_cell(self, x, y):
        return int(y // self.res), int(x // self.res)

    def to_world(self, i, j):
        return (j + 0.5) * self.res, (i + 0.5) * self.res

    def inside(self, i, j):
        return 0 <= i < self.ny and 0 <= j < self.nx

    def add_circle(self, x, y, r):
        self.occ |= (self._cx - x) ** 2 + (self._cy - y) ** 2 <= r * r

    def clear_circle(self, x, y, r):
        self.occ &= ~((self._cx - x) ** 2 + (self._cy - y) ** 2 <= r * r)

    def add_border(self, r):
        self.occ |= (self._cx < r) | (self._cx > self.w - r) | \
                    (self._cy < r) | (self._cy > self.h - r)

    def is_free(self, x, y):
        i, j = self.to_cell(x, y)
        return self.inside(i, j) and not self.occ[i, j]

    def line_free(self, p, q):
        d = math.hypot(q[0] - p[0], q[1] - p[1])
        n = max(2, int(d / (self.res * 0.5)))
        for k in range(n + 1):
            s = k / n
            if not self.is_free(p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])):
                return False
        return True


def build_grid(cfg, obstacles, robot_radius):
    """obstacles: Liste von (x, y, radius). Alles wird um robot_radius
    + SAFETY_MARGIN vergroessert (Konfigurationsraum)."""
    g = GridMap(cfg.FIELD_W, cfg.FIELD_H, cfg.GRID_RESOLUTION)
    inflate = robot_radius + cfg.SAFETY_MARGIN
    g.add_border(robot_radius)
    for x, y, r in obstacles:
        g.add_circle(x, y, r + inflate)
    return g


def astar(grid, start, goal):
    """A* auf dem Gitter (8er-Nachbarschaft). Gibt Liste von Weltpunkten zurueck."""
    s = grid.to_cell(*start)
    gc = grid.to_cell(*goal)
    if not grid.inside(*s) or not grid.inside(*gc) or grid.occ[gc]:
        return None
    occ = grid.occ
    sq2 = math.sqrt(2.0)
    moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
             (-1, -1, sq2), (-1, 1, sq2), (1, -1, sq2), (1, 1, sq2)]

    def h(c):
        di, dj = abs(c[0] - gc[0]), abs(c[1] - gc[1])
        return (di + dj) + (sq2 - 2) * min(di, dj)

    g_cost = {s: 0.0}
    parent = {s: None}
    heap = [(h(s), 0.0, s)]
    closed = set()
    while heap:
        _, gcur, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == gc:
            break
        closed.add(cur)
        for di, dj, cost in moves:
            nb = (cur[0] + di, cur[1] + dj)
            if not grid.inside(*nb) or occ[nb]:
                continue
            if di and dj and (occ[cur[0] + di, cur[1]] or occ[cur[0], cur[1] + dj]):
                continue  # keine Ecken abschneiden
            ng = gcur + cost
            if ng < g_cost.get(nb, 1e18):
                g_cost[nb] = ng
                parent[nb] = cur
                heapq.heappush(heap, (ng + h(nb), ng, nb))
    if gc not in parent:
        return None
    cells = []
    c = gc
    while c is not None:
        cells.append(c)
        c = parent[c]
    cells.reverse()
    pts = [grid.to_world(i, j) for i, j in cells]
    pts[0] = tuple(start)
    pts[-1] = tuple(goal)
    return pts


def smooth_path(grid, pts):
    """Unnoetige Zwischenpunkte entfernen (Sichtlinien-Glaettung)."""
    if not pts or len(pts) <= 2:
        return pts
    out = [pts[0]]
    k = 0
    while k < len(pts) - 1:
        nxt = k + 1
        for m in range(len(pts) - 1, k, -1):
            if grid.line_free(pts[k], pts[m]):
                nxt = m
                break
        out.append(pts[nxt])
        k = nxt
    return out


def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def plan_path(grid, start, goal, escape_radius):
    """Pfad planen. Steht der Roboter selbst in einer belegten Zelle
    (z.B. direkt nach dem Greifen), wird um ihn herum freigeraeumt."""
    g = grid
    if not grid.is_free(*start):
        g = grid.copy()
        g.clear_circle(start[0], start[1], escape_radius)
    raw = astar(g, start, goal)
    if raw is None:
        return None
    return smooth_path(g, raw)


def choose_approach(grid, robot_xy, obj_xy, dist, escape_radius, n_candidates=16, n_try=6,
                    reject=None):
    """Sucht eine freie Vorposition im Abstand `dist` um das Objekt und plant
    den kuerzesten Weg dorthin.

    reject(p): optional, True = diese Anfahrtsrichtung nicht verwenden
    (z.B. weil der Pocketbot im geraden Anfahrtskorridor steht). Sind alle
    Richtungen verboten, werden sie trotzdem versucht.

    Rueckgabe: (vorposition, blickrichtung_grad, pfad) oder None.
    """
    cands = []
    for k in range(n_candidates):
        a = 2 * math.pi * k / n_candidates
        p = (obj_xy[0] + dist * math.cos(a), obj_xy[1] + dist * math.sin(a))
        if grid.is_free(*p):
            cands.append(p)
    if reject is not None:
        good = [p for p in cands if not reject(p)]
        cands = good or cands
    cands.sort(key=lambda p: math.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1]))
    best = None
    for p in cands[:n_try]:
        path = plan_path(grid, robot_xy, p, escape_radius)
        if path is None:
            continue
        L = path_length(path)
        if best is None or L < best[0]:
            heading = math.degrees(math.atan2(obj_xy[1] - p[1], obj_xy[0] - p[0]))
            best = (L, p, heading, path)
    if best is None:
        return None
    return best[1], best[2], best[3]


def path_blocked(grid, path, from_index):
    """Prueft, ob der Rest des Pfades (ab Wegpunkt from_index) blockiert ist."""
    for a, b in zip(path[from_index:], path[from_index + 1:]):
        if not grid.line_free(a, b):
            return True
    return False
