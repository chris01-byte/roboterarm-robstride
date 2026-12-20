#!/usr/bin/env python3
"""Sucht Haltungen zum Tragen einer Dose am Tisch: aufrecht, frei, nah an der Schulter.

Die Haltung „Tragen“ (0/0/0/90/90/0) legt den Greifer am Tisch in die Tischplatte. Gesucht wird
über Greifpunkt und Drehung um die Senkrechte: der Greifer waagerecht, die Dose aufrecht, der
Greifpunkt 14 cm über der Tischplatte und innerhalb der Schulterlinie (y ab 0), Arm und Dose 3 cm
frei von Rumpf, L2-Gehäuse und Tisch, alle Gelenke mindestens 8° vor ihren Grenzen. Sortiert nach
dem Abstand von der Drehachse von J1. Der erste Treffer ist die Haltung „Tragen am Tisch“ im SRDF,
entschieden am 20.12.2026: −55, 88, 134, 107, 161, 41. Regeln dazu in contracts/gelenke.md.

usage: python trage_suche.py
"""
import itertools
import math
import time

import numpy as np
from roboterarm_nachmessen import kuenstlich
from roboterarm_planning import griff, szene
from roboterarm_planning.pruefung import check_path

w = kuenstlich.World(); sc = w.scene; arm = w.arm
J = [f'arm_j{i}' for i in range(1, 7)]
R, H = 0.0325, 0.115
seeds = [np.radians(s) for s in [(0, 35, 0, 90, 90, -20), (0, 20, 0, 100, 90, 0), (-30, 30, 30, 90, 90, 0),
                                 (-60, 40, 60, 80, 90, 0), (0, 10, 0, 110, 90, 0), (-20, 60, 90, 60, 90, 0),
                                 (-73, 78, 143, 112, 141, 40), (-60, 70, 120, 100, 130, 30)]]
skip = {('arm_base_link', b.name) for b in sc.obstacles}
ang = np.linspace(0, 2 * math.pi, 16, endpoint=False)
surf = np.array([[R * math.cos(a), R * math.sin(a), z] for a in ang for z in np.linspace(-H / 2, H / 2, 6)]
                + [[r * math.cos(a), r * math.sin(a), z] for r in (0, R / 2) for a in ang[::4] for z in (-H / 2, H / 2)])
found = []
t0 = time.time()
for x, y, dz, yaw in itertools.product(np.arange(0.16, 0.42, 0.02), np.arange(0.0, 0.12, 0.03),
                                       (0.14,), (0, -30, -60, -90, 30, 60)):
    z = sc.table_top_z + dz
    t = np.eye(4); t[:3, :3] = griff.grasp_rotation(math.radians(yaw), 0.0); t[:3, 3] = [x, y, z]
    q = arm.ik(t, 'grasp', seeds)
    if q is None or np.min(np.minimum(q - arm.lower, arm.upper - q)) < math.radians(8):
        continue
    pts = surf + [x, y, z]
    if sc.contains(pts, 0.03).any():
        continue
    over_table = x + R > sc.table_front_x - 0.01
    if over_table and z - H / 2 < sc.table_top_z + 0.03:
        continue
    can = szene.Cylinder('last', (x, y, z), R, H)
    if check_path(w.geometry, sc, J, [q], extra=[can], skip=skip | {('arm_link6', 'last')}, margin=0.03) is not None:
        continue
    found.append((math.hypot(x, y), x, y, dz, yaw, q))
print(len(found), 'Haltungen in', round(time.time() - t0), 's')
for d, x, y, dz, yaw, q in sorted(found)[:12]:
    print(f'Abstand {d:.3f}  x {x:.2f} y {y:+.2f} über Tisch {dz:.2f} Drehung {yaw:+4d}  Gelenke', np.round(np.degrees(q)).astype(int))
