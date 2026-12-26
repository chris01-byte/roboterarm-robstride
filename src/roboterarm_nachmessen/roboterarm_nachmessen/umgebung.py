"""Würfelt, was auf und um eine Fläche herum steht, für die Prüfungen in der Simulation. Ohne ROS.

Der Arm bekommt davon nichts gesagt. Er sieht es nur im Tiefenbild (tiefe.render). In der Simulation mit ROS steht es in
ROBOTERARM_FREMDES (als_text): Die Tiefenkamera zeichnet es, und in MuJoCo kann der Arm dagegen stoßen.
"""
import json
import math
import os
from dataclasses import replace

import numpy as np

from roboterarm_planning import szene

from . import tiefe

# Art: (rund, von, bis): Radius und Höhe oder Tiefe, Breite und Höhe, m
DINGE = {
    'vase': (True, (0.030, 0.15), (0.070, 0.35)),
    'flasche': (True, (0.030, 0.20), (0.045, 0.32)),
    'tasse': (True, (0.035, 0.08), (0.050, 0.11)),
    'teller': (True, (0.080, 0.015), (0.140, 0.030)),
    'paket': (False, (0.05, 0.06, 0.05), (0.20, 0.25, 0.25)),
    'brett': (False, (0.15, 0.20, 0.01), (0.25, 0.35, 0.03)),
}
FREMDES_ENV = 'ROBOTERARM_FREMDES'
LUECKE = 0.02, 0.10             # m zwischen dem Gegenstand und einem Nachbarn, mindestens und bis
DICHT = 0.6                     # so viele Nachbarn stehen gleich neben ihm, die übrigen irgendwo auf der Fläche
TIEF, SEITLICH = 0.50, 0.40     # m hinter der Kante und neben dem Gegenstand: Dort stehen die übrigen.


def als_text(dinge):
    """Körper aus tiefe als Text für ROBOTERARM_FREMDES."""
    return json.dumps([[type(d).__name__, *d.__dict__.values()] for d in dinge])


def vorhanden(text=None):
    """Die fremden Körper dieser Simulation, aus ROBOTERARM_FREMDES."""
    arten = {'Box': tiefe.Box, 'Cylinder': tiefe.Cylinder}
    return [arten[art](*(tuple(w) if isinstance(w, list) else w for w in werte))
            for art, *werte in json.loads(text or os.environ.get(FREMDES_ENV) or '[]')]


def koerper(ding):
    """Ein gezeichneter Körper (tiefe) als Körper der Planung (szene), für Abstände."""
    if isinstance(ding, tiefe.Box):
        return szene.Box(ding.name, ding.center, ding.size, ding.yaw)
    return szene.Cylinder(ding.name, (ding.x, ding.y, ding.base + ding.height / 2), ding.radius, ding.height)


def gedreht(dinge, um, winkel):
    """Dieselben Körper aus tiefe, um die Senkrechte durch um (x, y) gedreht."""
    c, s = math.cos(winkel), math.sin(winkel)

    def punkt(x, y):
        x, y = x - um[0], y - um[1]
        return um[0] + c * x - s * y, um[1] + s * x + c * y
    aus = []
    for d in dinge:
        if isinstance(d, tiefe.Box):
            aus.append(replace(d, center=(*punkt(*d.center[:2]), d.center[2]), yaw=d.yaw + winkel))
        else:
            x, y = punkt(d.x, d.y)
            aus.append(replace(d, x=x, y=y))
    return aus


def wuerfeln(rng, scene, ort, halb):
    """Nachbarn, Wände und Schränke um einen Gegenstand bei ort (x, y) mit dem Radius halb, als Körper aus tiefe.

    scene: mit der wahren Fläche. Die Fronten von Hochschränken schließen mit der Kante ab, wie in einer Küche.
    """
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')
    c, s = math.cos(tisch.yaw), math.sin(tisch.yaw)
    kante, oben = float(np.dot(tisch.center[:2], (c, s))) - tisch.size[0] / 2, scene.table_top_z
    hinten, quer = c * ort[0] + s * ort[1] - kante, -s * ort[0] + c * ort[1]        # der Gegenstand von der Kante aus

    def punkt(x, y):
        return c * (kante + x) - s * y, s * (kante + x) + c * y

    def block(name, x, y, z):
        """Quader von bis, x hinter der Kante, y quer dazu, z über der Fläche."""
        return tiefe.Box(name, (*punkt(sum(x) / 2, sum(y) / 2), oben + sum(z) / 2), (x[1] - x[0], y[1] - y[0], z[1] - z[0]), tisch.yaw)

    aus, wand = [], None
    if rng.random() < 0.6:
        wand = max(rng.uniform(0.45, 0.70), hinten + halb + 0.05)
        aus.append(block('rueckwand', (wand, wand + 0.05), (-2.0, 2.0), (-0.3, 1.5)))
        if rng.random() < 0.5:
            unten = rng.uniform(0.45, 0.60)
            aus.append(block('haengeschrank', (wand - 0.35, wand), (-2.0, 2.0), (unten, unten + 0.7)))
    if rng.random() < 0.3:
        aussen = rng.random() < 0.5
        y = quer - rng.uniform(0.28, 0.45) if aussen else quer + rng.uniform(0.22, 0.45)
        aus.append(block('hochschrank', (0.0, wand or 0.6), (y - 0.6, y) if aussen else (y, y + 0.6), (-0.3, 1.3)))
    fest, nachbarn = [koerper(b) for b in aus], []
    for n in range(int(rng.integers(2, 7))):
        art, dicht = str(rng.choice(sorted(DINGE))), rng.random() < DICHT
        for _ in range(30):
            mass, luecke, richtung = _mass(rng, art), rng.uniform(*LUECKE), rng.uniform(0, 2 * math.pi)
            if dicht:                                       # rundherum, auch zwischen Gegenstand und Kante
                weit = halb + luecke + (mass[1][0] if mass[0] else math.hypot(*mass[1][:2]) / 2)
                wo = hinten + weit * math.cos(richtung), quer + weit * math.sin(richtung)
            else:
                wo = rng.uniform(0.02, TIEF), quer + rng.uniform(-SEITLICH, SEITLICH)
            ding = _hinstellen(f'{art}_{n + 1}', mass, *punkt(*wo), oben, float(rng.uniform(0, math.pi)))
            if _passt(ding, ort, halb + luecke, fest + nachbarn, scene, (kante, c, s)):
                aus.append(ding)
                nachbarn.append(koerper(ding))
                break
    return aus


def _mass(rng, art):
    rund, von, bis = DINGE[art]
    return rund, tuple(float(rng.uniform(a, b)) for a, b in zip(von, bis))


def _hinstellen(name, mass, x, y, oben, gier):
    rund, m = mass
    if rund:
        return tiefe.Cylinder(name, x, y, oben, m[0], m[1])
    return tiefe.Box(name, (x, y, oben + m[2] / 2), m, gier)


def _rand(ding):
    """Punkte auf dem Umriss des Standplatzes."""
    if isinstance(ding, tiefe.Cylinder):
        w = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        return np.column_stack([ding.x + ding.radius * np.cos(w), ding.y + ding.radius * np.sin(w)])
    c, s = math.cos(ding.yaw), math.sin(ding.yaw)
    t = np.linspace(-0.5, 0.5, 9)
    rand = np.vstack([np.column_stack([a, b]) for a, b in ((t, 0 * t - 0.5), (t, 0 * t + 0.5), (0 * t - 0.5, t), (0 * t + 0.5, t))])
    return rand * ding.size[:2] @ np.array([[c, s], [-s, c]]) + ding.center[:2]


def _passt(ding, ort, abstand, andere, scene, kante):
    """Steht es ganz auf der Fläche, weit genug vom Gegenstand und in nichts anderem?"""
    rand, (vorn, c, s) = _rand(ding), kante
    if (rand @ np.array([c, s])).min() < vorn + 0.005:
        return False
    if koerper(ding).contains([[*ort, scene.table_top_z + 0.005]]).any() or np.hypot(*(rand - ort).T).min() < abstand - 1e-6:
        return False
    hoch = np.column_stack([rand, np.full(len(rand), scene.table_top_z + 0.005)])
    mitte = ding.center[:2] if isinstance(ding, tiefe.Box) else (ding.x, ding.y)
    return not any(b.contains(np.vstack([hoch, [*mitte, scene.table_top_z + 0.005]])).any()
                   or koerper(ding).contains([[*b.center[:2], scene.table_top_z + 0.005]]).any() for b in andere)
