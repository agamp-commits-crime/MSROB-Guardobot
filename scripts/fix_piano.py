#!/usr/bin/env python3
"""Schliesst die Luecke zwischen den beiden Klavierbeinen in museum_map.pgm.

Aufruf: python3 fix_piano.py <pfad/zu/museum_map.pgm>
Legt vorher eine Sicherung <datei>.orig an (nur wenn es noch keine gibt).
Nur Standardbibliothek, keine Zusatzpakete noetig.
"""
import math
import os
import shutil
import sys

path = sys.argv[1]
RES, OX, OY = 0.05, -12.988, -11.747        # aus museum_map.yaml
P1, P2 = (2.34, 0.38), (1.39, -0.57)        # Mitte der beiden Beine (Map-Frame)
HALF_WIDTH = 0.15                            # halbe Dicke der Linie in m
EXTEND = 0.10                                # Linie ueber die Beine hinaus verlaengern

with open(path, 'rb') as f:
    data = f.read()

# Header "P5\n<w> <h>\n<max>\n" lesen
parts, pos = [], 0
while len(parts) < 4:
    while data[pos:pos + 1].isspace():
        pos += 1
    start = pos
    while not data[pos:pos + 1].isspace():
        pos += 1
    parts.append(data[start:pos])
pos += 1
assert parts[0] == b'P5', 'kein binaeres PGM'
w, h, maxval = int(parts[1]), int(parts[2]), int(parts[3])
pix = bytearray(data[pos:pos + w * h])
assert len(pix) == w * h

if not os.path.exists(path + '.orig'):
    shutil.copyfile(path, path + '.orig')

dx, dy = P2[0] - P1[0], P2[1] - P1[1]
L = math.hypot(dx, dy)
ux, uy = dx / L, dy / L
a = (P1[0] - ux * EXTEND, P1[1] - uy * EXTEND)
b = (P2[0] + ux * EXTEND, P2[1] + uy * EXTEND)
changed = 0
for r in range(h):
    y = OY + (h - 1 - r + 0.5) * RES
    for c in range(w):
        x = OX + (c + 0.5) * RES
        # Abstand Punkt-Strecke a-b
        t = max(0.0, min(1.0, ((x - a[0]) * ux + (y - a[1]) * uy) / (L + 2 * EXTEND)))
        px, py = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
        if math.hypot(x - px, y - py) <= HALF_WIDTH and pix[r * w + c] != 0:
            pix[r * w + c] = 0
            changed += 1

with open(path, 'wb') as f:
    f.write(data[:pos] + bytes(pix))
print(f'{changed} Pixel auf "belegt" gesetzt. Sicherung: {path}.orig')
