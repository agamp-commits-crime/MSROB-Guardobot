#!/usr/bin/env python3
"""Trägt feste Hindernisse aus config/map_fixes.yaml in eine gespeicherte Karte ein.

Aufruf (macht save_map.sh automatisch nach jedem Speichern):
  apply_map_fixes.py <karte.yaml> [<map_fixes.yaml>]

Jede Box (Gazebo-Weltkoordinaten) wird in den map-Frame umgerechnet und
in der .pgm als "belegt" (0) eingetragen. Bereits belegte Zellen bleiben,
freie und unbekannte werden belegt. Die .yaml der Karte bleibt unverändert.
Idempotent: zweimal ausführen ändert nichts mehr.
"""
import math
import os
import sys

import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    parts, pos = [], 0
    while len(parts) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':            # Kommentarzeile im Header
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        parts.append(data[start:pos])
    pos += 1
    if parts[0] != b'P5':
        raise ValueError(f'{path}: kein binäres PGM (P5)')
    w, h = int(parts[1]), int(parts[2])
    pix = bytearray(data[pos:pos + w * h])
    if len(pix) != w * h:
        raise ValueError(f'{path}: Bilddaten unvollständig')
    return data[:pos], w, h, pix


def world_to_map(x, y, spawn):
    """Gazebo-Welt -> map-Frame (Nullpunkt = Spawnpunkt)."""
    dx, dy = x - spawn['x'], y - spawn['y']
    c, s = math.cos(-spawn['yaw']), math.sin(-spawn['yaw'])
    return c * dx - s * dy, s * dx + c * dy


def apply(map_yaml, fixes_yaml):
    with open(map_yaml) as f:
        meta = yaml.safe_load(f)
    with open(fixes_yaml) as f:
        fixes = yaml.safe_load(f) or {}

    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    if abs(float(meta['origin'][2])) > 1e-6:
        raise ValueError('Karten-origin mit Drehung wird nicht unterstützt')
    occupied = 255 if int(meta.get('negate', 0)) else 0

    header, w, h, pix = read_pgm(image)
    spawn = {k: float(v) for k, v in fixes.get('spawn', {}).items()}
    spawn.setdefault('x', 0.0)
    spawn.setdefault('y', 0.0)
    spawn.setdefault('yaw', 0.0)

    total = 0
    for box in fixes.get('boxes') or []:
        cx, cy = world_to_map(float(box['x']), float(box['y']), spawn)
        yaw = float(box.get('yaw', 0.0)) - spawn['yaw']
        hx, hy = float(box['sx']) / 2.0, float(box['sy']) / 2.0
        ca, sa = math.cos(yaw), math.sin(yaw)
        # Umgebendes Rechteck in Zellen, dann jede Zellmitte prüfen
        ext = abs(hx * ca) + abs(hy * sa), abs(hx * sa) + abs(hy * ca)
        c0 = max(0, int((cx - ext[0] - ox) / res) - 1)
        c1 = min(w - 1, int((cx + ext[0] - ox) / res) + 1)
        r_lo = max(0, int((cy - ext[1] - oy) / res) - 1)
        r_hi = min(h - 1, int((cy + ext[1] - oy) / res) + 1)
        changed = 0
        for gy in range(r_lo, r_hi + 1):          # gy = Zeile von unten
            y = oy + (gy + 0.5) * res
            row = h - 1 - gy                       # PGM-Zeile von oben
            for gx in range(c0, c1 + 1):
                x = ox + (gx + 0.5) * res
                lx = (x - cx) * ca + (y - cy) * sa
                ly = -(x - cx) * sa + (y - cy) * ca
                if abs(lx) <= hx and abs(ly) <= hy and pix[row * w + gx] != occupied:
                    pix[row * w + gx] = occupied
                    changed += 1
        total += changed
        print(f'  {box.get("name", "box")}: map ({cx:.2f}, {cy:.2f}), {changed} Zellen belegt')

    with open(image, 'wb') as f:
        f.write(header + bytes(pix))
    print(f'apply_map_fixes: {total} Zellen in {os.path.basename(image)} geändert')
    return total


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    fixes = sys.argv[2] if len(sys.argv) > 2 else None
    if fixes is None:
        here = os.path.dirname(os.path.realpath(__file__))
        for cand in (os.path.join(here, '..', 'config', 'map_fixes.yaml'),
                     os.path.join(here, '..', '..', 'share', 'teambot_bringup',
                                  'config', 'map_fixes.yaml')):
            if os.path.isfile(cand):
                fixes = cand
                break
    if fixes is None or not os.path.isfile(fixes):
        print('apply_map_fixes: keine map_fixes.yaml gefunden, nichts geändert')
        return
    apply(sys.argv[1], fixes)


if __name__ == '__main__':
    main()
