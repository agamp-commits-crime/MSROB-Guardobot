#!/usr/bin/env python3
"""Offline-Test der Kartierrunde ohne ROS und Gazebo.

Startet mapping_tour.py mit Ersatzmodulen für ROS:
  Welt   Karte als Vorlage (Standard: maps/museum_map.pgm)
  Lidar  640 Strahlen, 0.164 bis 12 m
  SLAM   Belegungskarte aus den simulierten Scans, Scan alle 0.2 m bzw. 0.2 rad,
         /map einmal pro Sekunde, Lokalisierung ohne Fehler
  Nav2   plant auf der aktuellen Karte (Unbekanntes erlaubt, Inflation 0.35 m),
         fährt 0.22 m/s und plant neu, wenn ein neues Hindernis im Weg liegt

Benötigt numpy, scipy und opencv-python.
  python3 teambot_bringup/test/frontier_offline_sim.py                  # Museum ab Spawnpunkt
  python3 teambot_bringup/test/frontier_offline_sim.py --start 6 3      # anderer Start (map-Frame)
  python3 teambot_bringup/test/frontier_offline_sim.py --world rooms    # Flur mit Räumen
  python3 teambot_bringup/test/frontier_offline_sim.py --png out.png    # Bild der Fahrt

Ausgabe: Abdeckung, Strecke, Zeit, Anzahl Ziele, kleinster Abstand zu Hindernissen.
"""
import argparse
import math
import os
import sys
import types

import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

ROBOT_RADIUS = 0.19
INFLATION = 0.35
SPEED = 0.22          # m/s im Mittel (vx_max 0.26)
TURN_RATE = 1.0       # rad/s
DT = 0.1


# Welt
def load_pgm_world(yaml_path):
    """Belegt = schwarz und alles Unbekannte (außen). Zeile 0 = unten."""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img = cv2.imread(os.path.join(os.path.dirname(yaml_path), meta['image']), -1)
    img = img[::-1]                                   # Bildzeile 0 ist oben
    occ = img < 250                                   # 0 belegt, 205 unbekannt -> Wand
    occ = np.pad(occ, 4, constant_values=True)        # sicherer Rand
    res = float(meta['resolution'])
    ox, oy = meta['origin'][0] - 4 * res, meta['origin'][1] - 4 * res
    return occ, res, ox, oy


def rooms_world():
    """Ganz andere Umgebung: Flur mit sechs Räumen, Türen 0.9 m, Möbel."""
    res = 0.05
    w, h = int(16 / res), int(11 / res)
    occ = np.zeros((h, w), bool)

    def box(x0, y0, x1, y1):
        occ[int(y0 / res):int(y1 / res), int(x0 / res):int(x1 / res)] = True

    # Außenwände
    box(0, 0, 16, 0.15)
    box(0, 10.85, 16, 11)
    box(0, 0, 0.15, 11)
    box(15.85, 0, 16, 11)
    # Flur zwischen y = 4.15 und 6.85, Trennwände, Türen 0.9 m
    box(0, 4.0, 16, 4.15)
    box(0, 6.85, 16, 7.0)
    for x in (5.3, 10.6):
        box(x, 0, x + 0.15, 4.0)
        box(x, 7.0, x + 0.15, 11)
    for xc in (2.6, 7.9, 13.2):
        occ[int(4.0 / res):int(4.15 / res), int((xc - 0.45) / res):int((xc + 0.45) / res)] = False
        occ[int(6.85 / res):int(7.0 / res), int((xc - 0.45) / res):int((xc + 0.45) / res)] = False
    # Möbel
    box(1.0, 1.0, 2.2, 1.8)
    box(3.6, 2.2, 4.4, 3.4)
    box(6.5, 0.8, 7.3, 2.8)
    box(11.5, 1.5, 14.5, 2.3)
    box(1.0, 8.5, 3.0, 9.5)
    box(8.0, 9.0, 9.4, 10.4)
    box(12.0, 8.0, 12.6, 8.6)
    box(14.0, 9.6, 14.6, 10.2)
    box(7.6, 5.3, 8.2, 5.7)
    # Raum rechts unten nur über einen 0.3 m Spalt erreichbar: das Lidar sieht
    # hinein, der Roboter passt aber nicht durch.
    occ[int(4.0 / res):int(4.15 / res), int(12.75 / res):int(13.65 / res)] = True
    occ[int(4.0 / res):int(4.15 / res), int(14.5 / res):int(14.8 / res)] = False
    occ = np.pad(occ, 4, constant_values=True)
    return occ, res, -4 * res, -4 * res


class World:
    """Wahrheit + simuliertes Lidar/SLAM/Nav2. Koordinaten: map-Frame (Start = 0, 0)."""

    def __init__(self, truth, res, ox, oy, start_xy, margin=1.5):
        sx, sy = start_xy
        self.truth = truth
        self.res = res
        self.tox, self.toy = ox - sx, oy - sy             # Wahrheit im map-Frame
        self.t_clear = distance_transform_edt(~truth) * res
        m = int(round(margin / res))
        self.m = m
        h, w = truth.shape
        self.h, self.w = h + 2 * m, w + 2 * m             # SLAM-Karte etwas größer
        self.ox, self.oy = self.tox - m * res, self.toy - m * res
        self.hits = np.zeros((self.h, self.w), np.int32)
        self.miss = np.zeros((self.h, self.w), np.int32)
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.time = 0.0
        self.odo = 0.0
        self.trail = [(0.0, 0.0)]
        self.min_clear = 99.0
        self.min_clear_at = None
        self.last_scan = None
        self.n_scans = 0
        self.n_plans = 0
        self.nav = None                                   # aktives Nav2-Ziel
        self.subs = {}
        self.next_map = 0.0
        self.map_stamp = 0
        self.goal_marks = []
        angles = np.linspace(-math.pi, math.pi, 640, endpoint=False)
        self.beam_dirs = np.stack([np.cos(angles), np.sin(angles)], 1)
        self.samples = np.arange(0.164, 12.0, res / 2)
        self.scan()

    # Lidar + SLAM
    def scan(self):
        res = self.res
        d = self.samples
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dirs = self.beam_dirs @ np.array([[c, s], [-s, c]])
        px = self.x + dirs[:, :1] * d[None, :]
        py = self.y + dirs[:, 1:] * d[None, :]
        tc = np.floor((px - self.tox) / res).astype(int)
        tr = np.floor((py - self.toy) / res).astype(int)
        inside = (tr >= 0) & (tr < self.truth.shape[0]) & (tc >= 0) & (tc < self.truth.shape[1])
        blocked = np.ones_like(inside)
        blocked[inside] = self.truth[tr[inside], tc[inside]]
        any_hit = blocked.any(1)
        first = np.where(any_hit, blocked.argmax(1), d.size)
        idx = np.arange(d.size)[None, :]
        free = idx < first[:, None]
        r = tr + self.m
        cc = tc + self.m
        np.add.at(self.miss, (r[free], cc[free]), 1)
        b = np.nonzero(any_hit)[0]
        np.add.at(self.hits, (r[b, first[b]], cc[b, first[b]]), 1)
        self.last_scan = (self.x, self.y, self.yaw)
        self.n_scans += 1

    def grid(self):
        g = np.full((self.h, self.w), -1, np.int8)
        g[self.miss > 0] = 0
        g[(self.hits > 0) & (self.hits * 10 >= self.miss // 2)] = 100
        return g

    def map_msg(self):
        info = types.SimpleNamespace(
            width=self.w, height=self.h, resolution=self.res,
            origin=types.SimpleNamespace(position=types.SimpleNamespace(x=self.ox, y=self.oy)))
        return types.SimpleNamespace(info=info, data=self.grid().ravel())

    # Nav2
    def cell(self, x, y):
        return int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res))

    def costs(self):
        g = self.grid()
        dist = distance_transform_edt(g < 65) * self.res
        factor = np.ones(g.shape)
        near = dist < INFLATION
        factor[near] = 1.0 + 8.0 * np.exp(-3.0 * (dist[near] - ROBOT_RADIUS) / 0.16)
        factor[dist < ROBOT_RADIUS] = np.inf
        return factor

    def plan(self, gx, gy):
        self.n_plans += 1
        f = self.costs()
        h, w = f.shape
        gr, gc = self.cell(gx, gy)
        if not (0 <= gr < h and 0 <= gc < w):
            return None
        if not np.isfinite(f[gr, gc]):                    # NavFn tolerance 0.5 m
            k = int(0.5 / self.res)
            win = f[max(0, gr - k):gr + k + 1, max(0, gc - k):gc + k + 1]
            ok = np.argwhere(np.isfinite(win))
            if len(ok) == 0:
                return None
            o = ok[np.argmin((ok[:, 0] + max(0, gr - k) - gr) ** 2 +
                             (ok[:, 1] + max(0, gc - k) - gc) ** 2)]
            gr, gc = o[0] + max(0, gr - k), o[1] + max(0, gc - k)
        sr, sc = self.cell(self.x, self.y)
        f[sr, sc] = 1.0
        ids = np.arange(h * w).reshape(h, w)
        rows, cols, wts = [], [], []
        for dr, dc, ln in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, 1.414), (1, -1, 1.414)):
            r0, r1 = (0, h - dr) if dr >= 0 else (-dr, h)
            c0, c1 = (0, w - dc) if dc >= 0 else (-dc, w)
            a = ids[r0:r1, c0:c1]
            bb = ids[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
            fa, fb = f[r0:r1, c0:c1], f[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
            ok = np.isfinite(fa) & np.isfinite(fb)
            rows.append(a[ok])
            cols.append(bb[ok])
            wts.append(ln * (fa[ok] + fb[ok]) / 2)
        G = csr_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))),
                       shape=(h * w, h * w))
        dist, pred = dijkstra(G, directed=False, indices=sr * w + sc, return_predecessors=True)
        tgt = gr * w + gc
        if not np.isfinite(dist[tgt]):
            return None
        path = []
        i = tgt
        while i >= 0 and i != sr * w + sc:
            path.append(i)
            i = pred[i]
        path.reverse()
        return [(self.ox + (i % w + 0.5) * self.res, self.oy + (i // w + 0.5) * self.res)
                for i in path]

    def path_blocked(self, path, look=2.0):
        f = None
        d = 0.0
        px, py = self.x, self.y
        for x, y in path:
            d += math.hypot(x - px, y - py)
            px, py = x, y
            if d > look:
                break
            if f is None:
                f = self.costs()
            r, c = self.cell(x, y)
            if not np.isfinite(f[r, c]):
                return True
        return False

    def nav_start(self, gx, gy, fut):
        self.n_goals = getattr(self, 'n_goals', 0) + 1
        if FAIL_EVERY and self.n_goals % FAIL_EVERY == 0:
            fut.finish(6)                                 # Test: Nav2 bricht ab
            return
        path = self.plan(gx, gy)
        if path is None:
            fut.finish(6)                                 # ABORTED
            return
        self.goal_marks.append((gx, gy))
        self.nav = {'goal': (gx, gy), 'path': path, 'fut': fut,
                    'stuck': bool(STUCK_EVERY) and self.n_goals % STUCK_EVERY == 0}

    def nav_cancel(self):
        if self.nav is not None:
            self.nav['fut'].finish(5)                     # CANCELED
            self.nav = None

    # Zeit
    def step(self, dt=DT):
        self.time += dt
        if self.nav is not None and self.nav['stuck']:
            pass                                          # Test: Roboter hängt fest
        elif self.nav is not None:
            nav = self.nav
            gx, gy = nav['goal']
            if math.hypot(gx - self.x, gy - self.y) < 0.25 or not nav['path']:
                nav['fut'].finish(4)                      # SUCCEEDED
                self.nav = None
            else:
                budget = SPEED * dt
                while budget > 0 and nav['path']:
                    tx, ty = nav['path'][0]
                    d = math.hypot(tx - self.x, ty - self.y)
                    heading = math.atan2(ty - self.y, tx - self.x)
                    turn = abs((heading - self.yaw + math.pi) % (2 * math.pi) - math.pi)
                    if turn > 0.5:                        # erst drehen
                        self.time += turn / TURN_RATE
                    self.yaw = heading if d > 1e-6 else self.yaw
                    if d <= budget:
                        self.x, self.y = tx, ty
                        nav['path'].pop(0)
                        budget -= d
                        self.odo += d
                    else:
                        self.x += budget * math.cos(heading)
                        self.y += budget * math.sin(heading)
                        self.odo += budget
                        budget = 0
                self.trail.append((self.x, self.y))
                r = int(math.floor((self.y - self.toy) / self.res))
                c = int(math.floor((self.x - self.tox) / self.res))
                if self.t_clear[r, c] < self.min_clear:
                    self.min_clear = self.t_clear[r, c]
                    self.min_clear_at = (round(float(self.x), 2), round(float(self.y), 2),
                                         round(self.time, 1))
                lx, ly, lyaw = self.last_scan
                if math.hypot(self.x - lx, self.y - ly) >= 0.2 or abs(self.yaw - lyaw) >= 0.2:
                    self.scan()
                    if self.path_blocked(nav['path']):
                        new = self.plan(gx, gy)
                        if new is None:
                            nav['fut'].finish(6)          # ABORTED: kein Weg
                            self.nav = None
                        else:
                            nav['path'] = new
        if self.time >= self.next_map:
            self.next_map = self.time + 1.0
            msg = self.map_msg()
            self.map_stamp += 1
            for cb in self.subs.get('/map', []):
                cb(msg)


WORLD = None
FAIL_EVERY = 0        # Test: jedes n-te Nav2-Ziel abbrechen
STUCK_EVERY = 0       # Test: beim n-ten Nav2-Ziel nicht losfahren


# Ersatzmodule für ROS
class Future:
    def __init__(self):
        self._done = False
        self._result = None

    def done(self):
        return self._done

    def result(self):
        return self._result

    def set(self, value):
        self._done, self._result = True, value

    def finish(self, status):
        self.set(types.SimpleNamespace(status=status))


class GoalHandle:
    accepted = True

    def __init__(self, fut):
        self.fut = fut

    def get_result_async(self):
        return self.fut

    def cancel_goal_async(self):
        WORLD.nav_cancel()
        f = Future()
        f.set(True)
        return f


class ActionClient:
    def __init__(self, node, action_type, name):
        pass

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        WORLD.nav_cancel()                                # Nav2: neues Ziel ersetzt altes
        fut = Future()
        p = goal.pose.pose.position
        WORLD.nav_start(p.x, p.y, fut)
        f = Future()
        f.set(GoalHandle(fut))
        return f


class Logger:
    def __init__(self, quiet):
        self.quiet = quiet

    def _p(self, level, msg):
        if not self.quiet or level != 'INFO':
            print(f'[{WORLD.time:7.1f} s] {level:5s} {msg}')

    def info(self, msg, **_):
        self._p('INFO', msg)

    def warn(self, msg, **_):
        self._p('WARN', msg)

    def error(self, msg, **_):
        self._p('ERROR', msg)

    def debug(self, msg, **_):
        pass


class Node:
    OVERRIDES = {}
    QUIET = False

    def __init__(self, name):
        self._params = {}
        self._logger = Logger(Node.QUIET)

    def declare_parameter(self, name, default):
        self._params[name] = Node.OVERRIDES.get(name, default)

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._params[name])

    def create_publisher(self, typ, topic, qos):
        return types.SimpleNamespace(publish=lambda msg: None)

    def create_subscription(self, typ, topic, cb, qos):
        WORLD.subs.setdefault(topic, []).append(cb)

    def get_logger(self):
        return self._logger

    def destroy_node(self):
        pass


class Buffer:
    def can_transform(self, *a, **k):
        return True

    def lookup_transform(self, *a, **k):
        t = types.SimpleNamespace(x=WORLD.x, y=WORLD.y, z=0.0)
        return types.SimpleNamespace(transform=types.SimpleNamespace(translation=t))


def _spin_once(node, timeout_sec=None):
    WORLD.step(DT)


def _spin_until(node, fut, timeout_sec=None):
    end = WORLD.time + (timeout_sec if timeout_sec is not None else 1e9)
    while not fut.done() and WORLD.time < end:
        WORLD.step(DT)


class _Msg:
    def __init__(self, data=None):
        self.data = data


def _ns(**kw):
    return types.SimpleNamespace(**kw)


def nav_goal():
    pos = _ns(x=0.0, y=0.0, z=0.0)
    ori = _ns(x=0.0, y=0.0, z=0.0, w=1.0)
    return _ns(pose=_ns(header=_ns(frame_id=''), pose=_ns(position=pos, orientation=ori)))


def install_fake_ros():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m
    mod('rclpy', init=lambda args=None: None, ok=lambda: True, shutdown=lambda: None,
        spin_once=_spin_once, spin_until_future_complete=_spin_until)
    mod('rclpy.node', Node=Node)
    mod('rclpy.action', ActionClient=ActionClient)
    mod('rclpy.qos', QoSProfile=lambda **k: None,
        DurabilityPolicy=_ns(TRANSIENT_LOCAL=1, VOLATILE=2), ReliabilityPolicy=_ns(RELIABLE=1))
    mod('rclpy.time', Time=lambda *a, **k: None)
    mod('std_msgs')
    mod('std_msgs.msg', String=_Msg)
    mod('nav_msgs')
    mod('nav_msgs.msg', OccupancyGrid=object)
    mod('nav2_msgs')
    mod('nav2_msgs.action', NavigateToPose=_ns(Goal=nav_goal))
    mod('action_msgs')
    mod('action_msgs.msg', GoalStatus=_ns(STATUS_SUCCEEDED=4))
    mod('tf2_ros', Buffer=Buffer, TransformListener=lambda *a, **k: None)


class FakeTime:
    @staticmethod
    def monotonic():
        return WORLD.time


# Auswertung
def evaluate(world):
    g = world.grid()
    m = world.m
    known = g[m:m + world.truth.shape[0], m:m + world.truth.shape[1]] >= 0
    free = ~world.truth
    # Innenraum: frei und vom Start aus zusammenhängend
    lab, _ = label(free)
    sr = int(math.floor((0.0 - world.toy) / world.res))
    sc = int(math.floor((0.0 - world.tox) / world.res))
    inside = lab == lab[sr, sc]
    lab2, _ = label(world.t_clear >= ROBOT_RADIUS)       # wo die Robotermitte hinkann
    reach = lab2 == lab2[sr, sc]
    # sichtbare Ränder (Wände/Hindernisse, die an den Innenraum grenzen)
    grown = cv2.dilate(inside.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    walls = world.truth & grown
    occ_seen = g[m:m + world.truth.shape[0], m:m + world.truth.shape[1]] >= 65
    return {
        'abdeckung_innenraum': known[inside].mean(),
        'abdeckung_befahrbar': known[reach].mean(),
        'waende_erfasst': occ_seen[walls].mean(),
    }


def draw(world, path_png):
    g = world.grid()
    img = np.full(g.shape + (3,), 205, np.uint8)       # grau = unbekannt (wie RViz)
    img[g == 0] = (255, 255, 255)
    img[g >= 65] = (0, 0, 0)
    img = img[::-1].copy()
    s = 4
    img = cv2.resize(img, (img.shape[1] * s, img.shape[0] * s), interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return (int((x - world.ox) / world.res * s),
                int((world.h - (y - world.oy) / world.res) * s))
    pts = np.array([px(x, y) for x, y in world.trail], np.int32)
    cv2.polylines(img, [pts], False, (40, 120, 230), 2, cv2.LINE_AA)
    for i, (x, y) in enumerate(world.goal_marks, 1):
        cv2.circle(img, px(x, y), 9, (20, 160, 60), -1, cv2.LINE_AA)
        cv2.putText(img, str(i), (px(x, y)[0] - 6, px(x, y)[1] + 5), cv2.FONT_HERSHEY_SIMPLEX,
                    0.45, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(img, px(0, 0), 10, (0, 0, 220), 2, cv2.LINE_AA)
    bar = np.full((70, img.shape[1], 3), 255, np.uint8)
    f = cv2.FONT_HERSHEY_SIMPLEX
    cv2.circle(bar, (20, 22), 8, (20, 160, 60), -1, cv2.LINE_AA)
    cv2.putText(bar, 'selbst gewaehlte Ziele (Reihenfolge)', (36, 28), f, 0.55, (0, 0, 0), 1,
                cv2.LINE_AA)
    cv2.line(bar, (380, 22), (420, 22), (40, 120, 230), 3, cv2.LINE_AA)
    cv2.putText(bar, 'gefahrene Strecke', (430, 28), f, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.circle(bar, (630, 22), 9, (0, 0, 220), 2, cv2.LINE_AA)
    cv2.putText(bar, 'Start/Ende', (646, 28), f, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.putText(bar, f'{world.odo:.0f} m, {world.time / 60:.1f} min simuliert', (20, 58), f,
                0.5, (90, 90, 90), 1, cv2.LINE_AA)
    cv2.imwrite(path_png, np.vstack([img, bar]))


def main():
    global WORLD, FAIL_EVERY, STUCK_EVERY
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--world', default='museum', choices=['museum', 'rooms'])
    ap.add_argument('--map', default=os.path.join(PKG, 'maps', 'museum_map.yaml'))
    ap.add_argument('--start', nargs=2, type=float, default=None,
                    help='Startpunkt x y im map-Frame der Karte (Standard: 0 0 bzw. Flur)')
    ap.add_argument('--png', default='')
    ap.add_argument('--strategy', default='explore', choices=['explore', 'waypoints'])
    ap.add_argument('--fail-every', type=int, default=0,
                    help='Test: jedes n-te Nav2-Ziel sofort abbrechen')
    ap.add_argument('--stuck-every', type=int, default=0,
                    help='Test: beim n-ten Nav2-Ziel bleibt der Roboter stehen')
    ap.add_argument('--quiet', action='store_true')
    a = ap.parse_args()
    FAIL_EVERY, STUCK_EVERY = a.fail_every, a.stuck_every

    if a.world == 'museum':
        truth, res, ox, oy = load_pgm_world(a.map)
        start = tuple(a.start) if a.start else (0.0, 0.0)
    else:
        truth, res, ox, oy = rooms_world()
        start = tuple(a.start) if a.start else (1.0, 5.5)
    WORLD = World(truth, res, ox, oy, start)
    r0 = int(math.floor((0.0 - WORLD.toy) / res))
    c0 = int(math.floor((0.0 - WORLD.tox) / res))
    if WORLD.t_clear[r0, c0] < 0.35:
        print(f'Startpunkt {start} liegt nur {WORLD.t_clear[r0, c0]:.2f} m '
              'neben einem '
              'Hindernis, bitte anderen wählen.')
        return 2

    install_fake_ros()
    sys.path.insert(0, os.path.join(PKG, 'scripts'))
    import mapping_tour                                   # noqa: E402
    mapping_tour.time = FakeTime
    with open(os.path.join(PKG, 'config', 'mapping_tour.yaml')) as f:
        Node.OVERRIDES = yaml.safe_load(f)['mapping_tour']['ros__parameters']
    Node.OVERRIDES.update({'save_map': False, 'strategy': a.strategy})
    Node.QUIET = a.quiet

    import time as _t
    t_wall = _t.time()
    node = mapping_tour.MappingTour()
    ok = node.run()
    wall = _t.time() - t_wall

    ev = evaluate(WORLD)
    print('\n=== Ergebnis ===')
    print(f'Lauf ok: {ok}')
    print(f'Simulierte Zeit: {WORLD.time / 60:.1f} min, Strecke {WORLD.odo:.1f} m, '
          f'{len(WORLD.goal_marks)} Nav2-Ziele (inkl. Rückfahrt), {WORLD.n_plans} Planungen')
    print(f'Abdeckung Innenraum: {ev["abdeckung_innenraum"] * 100:.1f} %, '
          f'befahrbarer Bereich: {ev["abdeckung_befahrbar"] * 100:.1f} %, '
          f'Wände/Hindernisse erfasst: {ev["waende_erfasst"] * 100:.1f} %')
    print(f'Kleinster Abstand Robotermitte - Hindernis: {WORLD.min_clear:.2f} m '
          f'(Roboterradius {ROBOT_RADIUS} m) bei x, y, t = {WORLD.min_clear_at}')
    print(f'Endposition: ({WORLD.x:.2f}, {WORLD.y:.2f}), Rechenzeit gesamt {wall:.0f} s')
    if a.png:
        draw(WORLD, a.png)
        print(f'Bild: {a.png}')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
