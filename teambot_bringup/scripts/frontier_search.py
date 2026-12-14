"""Frontier-Suche auf einer Belegungskarte (Format wie nav_msgs/OccupancyGrid).

Eine Frontier ist der Rand zwischen freiem und unbekanntem Gebiet. Fährt der
Roboter dorthin, sieht das Lidar in das Unbekannte hinein und die Karte wächst.
Gibt es keine erreichbare Frontier mehr, ist alles kartiert.

Ablauf von find():
  1. Karte in frei / belegt / unbekannt aufteilen.
  2. Schmale unbekannte Streifen entfernen. Weit vom Roboter entfernt liegen die
     Lidar-Strahlen mehr als eine Zelle auseinander, dazwischen bleibt es grau.
  3. Befahrbar: nicht unbekannt und mindestens travel_clearance von Hindernissen.
  4. Breitensuche vom Roboter aus über befahrbare Zellen (Erreichbarkeit,
     Weglänge, Vorgänger).
  5. Erreichbare Zellen neben Unbekanntem zu Gruppen zusammenfassen,
     zu kleine Gruppen verwerfen.
  6. Ziel je Gruppe: Zelle nahe dem Schwerpunkt, auf dem Weg zurückgesetzt,
     bis goal_clearance Abstand zu Hindernissen erreicht ist.
  7. Kosten = Weglänge - gain_scale * Frontierlänge, günstigste zuerst.

Kartenwerte: -1 unbekannt, 0..100 Belegung in Prozent. Zeile 0 liegt bei
origin.y, Spalte 0 bei origin.x. Kein ROS-Import, nur numpy.
"""
from collections import deque
import math

import numpy as np


class Frontier:
    """Ein Explorationsziel im map-Frame."""

    def __init__(self, goal_x, goal_y, yaw, front_x, front_y, size_m, path_m, cost):
        self.goal_x = goal_x      # Zielpunkt für Nav2
        self.goal_y = goal_y
        self.yaw = yaw            # Blickrichtung zur Frontier
        self.front_x = front_x    # Punkt auf der Frontier
        self.front_y = front_y
        self.size_m = size_m      # Länge der Frontier
        self.path_m = path_m      # Weglänge vom Roboter
        self.cost = cost

    def __repr__(self):
        return (f'Frontier(ziel=({self.goal_x:.2f}, {self.goal_y:.2f}), '
                f'laenge={self.size_m:.1f} m, weg={self.path_m:.1f} m)')


# Morphologie auf booleschen Masken
def _disk(r):
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)
            if dx * dx + dy * dy <= r * r]


def _square(r):
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1)]


def dilate(mask, offsets, border=False):
    """Maske um die gegebenen Verschiebungen ausdehnen (border = Wert außerhalb)."""
    if not offsets:
        return mask.copy()
    r = max(max(abs(dy), abs(dx)) for dy, dx in offsets)
    if r == 0:
        return mask.copy()
    h, w = mask.shape
    p = np.pad(mask, r, constant_values=border)
    out = np.zeros_like(mask)
    for dy, dx in offsets:
        out |= p[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def erode(mask, offsets, border=True):
    return ~dilate(~mask, offsets, border=not border)


class FrontierSearch:

    def __init__(self, travel_clearance=0.22, goal_clearance=0.5, min_frontier_size=0.5,
                 gain_scale=0.3, unknown_opening=0.1, max_backoff=1.0,
                 occupied_threshold=65, max_range_from_start=0.0,
                 skip_tight_goals=True):
        self.travel_clearance = travel_clearance
        self.goal_clearance = goal_clearance
        self.min_frontier_size = min_frontier_size
        self.gain_scale = gain_scale
        self.unknown_opening = unknown_opening
        self.max_backoff = max_backoff
        self.occupied_threshold = occupied_threshold
        self.max_range_from_start = max_range_from_start   # 0 = unbegrenzt
        # Frontiers auslassen, deren Ziel auch nach dem Zurücksetzen keinen Abstand
        # goal_clearance zu Hindernissen hat (enge Nischen, Roboter bleibt dort hängen)
        self.skip_tight_goals = skip_tight_goals
        self.grid = None

    # Karte
    def set_map(self, data, width, height, resolution, origin_x, origin_y):
        self.grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        self.res = float(resolution)
        self.ox = float(origin_x)
        self.oy = float(origin_y)
        self.h, self.w = self.grid.shape
        self._unknown_real = None
        return self

    def set_map_msg(self, msg):
        """nav_msgs/OccupancyGrid übernehmen (Ursprung ohne Drehung)."""
        i = msg.info
        return self.set_map(msg.data, i.width, i.height, i.resolution,
                            i.origin.position.x, i.origin.position.y)

    def cells(self, meters):
        return max(0, int(math.ceil(meters / self.res - 1e-9)))

    def to_cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def to_world(self, row, col):
        return self.ox + (col + 0.5) * self.res, self.oy + (row + 0.5) * self.res

    def unknown_real(self):
        """Unbekannte Zellen ohne die schmalen Streifen zwischen Lidar-Strahlen."""
        if self._unknown_real is None:
            unknown = self.grid < 0
            r = self.cells(self.unknown_opening)
            if r > 0:
                k = _square(r)
                unknown = dilate(erode(unknown, k, border=True), k, border=False) & unknown
            self._unknown_real = unknown
        return self._unknown_real

    def explored(self, x, y, radius=0.5):
        """True, wenn im Umkreis von (x, y) nichts Unbekanntes mehr liegt."""
        if self.grid is None:
            return False
        row, col = self.to_cell(x, y)
        r = self.cells(radius)
        r0, r1 = max(0, row - r), min(self.h, row + r + 1)
        c0, c1 = max(0, col - r), min(self.w, col + r + 1)
        if r0 >= r1 or c0 >= c1:
            return False
        return not self.unknown_real()[r0:r1, c0:c1].any()

    # Suche
    def find(self, robot_x, robot_y, blacklist=(), blacklist_radius=0.6, start=(0.0, 0.0)):
        """Erreichbare Frontiers, günstigste zuerst. Leere Liste: alles kartiert."""
        if self.grid is None:
            return []
        occupied = self.grid >= self.occupied_threshold
        unknown_real = self.unknown_real()

        near_obstacle = dilate(occupied, _disk(self.cells(self.travel_clearance)))
        passable = ~near_obstacle & ~unknown_real
        goal_ok = ~dilate(occupied, _disk(self.cells(self.goal_clearance))) & passable

        start_cell = self._start_cell(robot_x, robot_y, passable)
        if start_cell is None:
            return []
        dist, parent = self._bfs(passable, start_cell)
        reached = dist >= 0

        # erreichbar und direkt neben Unbekanntem (4er-Nachbarschaft)
        frontier = reached & dilate(unknown_real, [(0, 1), (0, -1), (1, 0), (-1, 0)])

        min_cells = max(1, int(round(self.min_frontier_size / self.res)))
        result = []
        for cells in self._clusters(frontier):
            if len(cells) < min_cells:
                continue
            rows = np.array([c[0] for c in cells])
            cols = np.array([c[1] for c in cells])
            cr, cc = rows.mean(), cols.mean()
            k = int(np.argmin((rows - cr) ** 2 + (cols - cc) ** 2))
            fr, fc = int(rows[k]), int(cols[k])
            gr, gc = self._back_off(fr, fc, parent, goal_ok)
            if self.skip_tight_goals and not goal_ok[gr, gc]:
                continue
            gx, gy = self.to_world(gr, gc)
            fx, fy = self.to_world(fr, fc)
            if any(math.hypot(fx - bx, fy - by) < blacklist_radius or
                   math.hypot(gx - bx, gy - by) < blacklist_radius for bx, by in blacklist):
                continue
            if (self.max_range_from_start > 0.0 and
                    math.hypot(gx - start[0], gy - start[1]) > self.max_range_from_start):
                continue
            cx, cy = self.to_world(cr, cc)
            yaw = math.atan2(cy - gy, cx - gx) if (cx, cy) != (gx, gy) else 0.0
            size_m = len(cells) * self.res
            path_m = dist[gr, gc] * self.res
            cost = path_m - self.gain_scale * size_m
            result.append(Frontier(gx, gy, yaw, fx, fy, size_m, path_m, cost))
        result.sort(key=lambda f: f.cost)
        return result

    def _start_cell(self, x, y, passable, search=1.0):
        """Zelle des Roboters oder, falls die nicht befahrbar ist, die nächste befahrbare."""
        row, col = self.to_cell(x, y)
        if 0 <= row < self.h and 0 <= col < self.w and passable[row, col]:
            return row, col
        r = self.cells(search)
        r0, r1 = max(0, row - r), min(self.h, row + r + 1)
        c0, c1 = max(0, col - r), min(self.w, col + r + 1)
        if r0 >= r1 or c0 >= c1:
            return None
        cand = np.argwhere(passable[r0:r1, c0:c1])
        if len(cand) == 0:
            return None
        d = (cand[:, 0] + r0 - row) ** 2 + (cand[:, 1] + c0 - col) ** 2
        best = cand[int(np.argmin(d))]
        return int(best[0] + r0), int(best[1] + c0)

    def _bfs(self, passable, start):
        """Breitensuche mit 8er-Nachbarschaft. Abstand in Zellen und Vorgänger."""
        h, w = passable.shape
        W = w + 2                                    # Rand, spart die Bereichsprüfung
        pas = np.zeros((h + 2, W), dtype=np.uint8)
        pas[1:-1, 1:-1] = passable
        pas = bytearray(pas.tobytes())
        n = (h + 2) * W
        dist = [-1] * n
        parent = [-1] * n
        s = (start[0] + 1) * W + start[1] + 1
        dist[s] = 0
        q = deque([s])
        offs = (1, -1, W, -W, W + 1, W - 1, -W + 1, -W - 1)
        while q:
            c = q.popleft()
            dn = dist[c] + 1
            for o in offs:
                m = c + o
                if pas[m] and dist[m] < 0:
                    dist[m] = dn
                    parent[m] = c
                    q.append(m)
        d = np.array(dist, dtype=np.int32).reshape(h + 2, W)[1:-1, 1:-1]
        return d, (parent, W)

    def _back_off(self, row, col, parent, goal_ok):
        """Auf dem Weg zum Roboter zurückgehen, bis genug Abstand zu Hindernissen ist."""
        par, W = parent
        if goal_ok[row, col]:
            return row, col
        steps = self.cells(self.max_backoff)
        i = (row + 1) * W + col + 1
        for _ in range(steps):
            j = par[i]
            if j < 0:
                break
            i = j
            r, c = i // W - 1, i % W - 1
            if goal_ok[r, c]:
                return r, c
        return row, col

    def _clusters(self, mask):
        """Zusammenhängende Zellgruppen (8er-Nachbarschaft)."""
        h, w = mask.shape
        seen = np.zeros_like(mask)
        groups = []
        for r0, c0 in np.argwhere(mask):
            if seen[r0, c0]:
                continue
            seen[r0, c0] = True
            group = []
            q = deque([(int(r0), int(c0))])
            while q:
                r, c = q.popleft()
                group.append((r, c))
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        rr, cc = r + dr, c + dc
                        if 0 <= rr < h and 0 <= cc < w and mask[rr, cc] and not seen[rr, cc]:
                            seen[rr, cc] = True
                            q.append((rr, cc))
            groups.append(group)
        return groups
