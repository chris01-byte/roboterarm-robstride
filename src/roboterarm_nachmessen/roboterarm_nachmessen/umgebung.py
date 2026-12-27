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
# Ein Fach, m: Breite, lichte Höhe, Tiefe. IM_FACH: was hineinpasst. PLATZ: so weit von einer Seitenwand steht der Gegenstand.
FACH, IM_FACH, PLATZ = ((0.33, 0.80), (0.26, 0.42), (0.28, 0.38)), ('flasche', 'paket', 'tasse', 'vase'), 0.11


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


def _von_der_kante(scene, ort):
    """Für Körper, die an der Kante ausgerichtet sind: punkt(x hinter der Kante, y quer), block(...), Lage von ort, die Kante."""
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')
    c, s = math.cos(tisch.yaw), math.sin(tisch.yaw)
    kante, oben = float(np.dot(tisch.center[:2], (c, s))) - tisch.size[0] / 2, scene.table_top_z

    def punkt(x, y):
        return c * (kante + x) - s * y, s * (kante + x) + c * y

    def block(name, x, y, z):
        """Quader von bis, x hinter der Kante, y quer dazu, z über der Fläche."""
        return tiefe.Box(name, (*punkt(sum(x) / 2, sum(y) / 2), oben + sum(z) / 2), (x[1] - x[0], y[1] - y[0], z[1] - z[0]), tisch.yaw)
    return punkt, block, (c * ort[0] + s * ort[1] - kante, -s * ort[0] + c * ort[1]), (kante, c, s)


def fach(rng, scene, ort, halb):
    """Ein Schrankfach oder Regal um den Gegenstand bei ort (x, y) mit dem Radius halb, als Körper aus tiefe.

    Der Boden ist die gemessene Fläche. Darüber, daneben und dahinter ist alles zu, die Fronten schließen mit der Kante ab.
    Eine Tür gibt es nicht. Bis zu drei andere Dinge stehen darin, aber nicht genau vor dem Gegenstand.
    """
    punkt, block, (hinten, quer), kante = _von_der_kante(scene, ort)
    breite, licht, tief = (float(rng.uniform(*grenzen)) for grenzen in FACH)
    tief = max(tief, hinten + halb + 0.02)
    aussen = quer - rng.uniform(PLATZ, max(breite - PLATZ, PLATZ + 0.01))       # die Wand auf der Seite des Arms
    innen, weit = aussen + breite, 1.5
    aus = [block('decke', (0.0, tief + 0.02), (aussen - weit, innen + weit), (licht, licht + 1.0)),
           block('rueckwand', (tief, tief + 0.02), (aussen - weit, innen + weit), (-0.3, licht + 0.01)),
           block('seite_aussen', (0.0, tief + 0.02), (aussen - weit, aussen), (-0.3, licht + 0.01)),
           block('seite_innen', (0.0, tief + 0.02), (innen, innen + weit), (-0.3, licht + 0.01))]
    fest, nachbarn = [koerper(b) for b in aus], []
    for n in range(int(rng.integers(0, 4))):
        for _ in range(30):
            art = str(rng.choice(IM_FACH))
            mass, luecke = _mass(rng, art), rng.uniform(*LUECKE)
            radius, hoch = (mass[1][0], mass[1][1]) if mass[0] else (math.hypot(*mass[1][:2]) / 2, mass[1][2])
            if hoch > licht - 0.02 or 2 * radius > min(breite, tief) - 0.02:
                continue
            wo = rng.uniform(radius + 0.005, tief - radius - 0.005), rng.uniform(aussen + radius + 0.005, innen - radius - 0.005)
            if wo[0] < hinten and abs(wo[1] - quer) < radius + halb + 0.05:     # davor gäbe es nie einen Weg
                continue
            ding = _hinstellen(f'{art}_{n + 1}', mass, *punkt(*wo), scene.table_top_z, float(rng.uniform(0, math.pi)))
            if _passt(ding, ort, halb + luecke, fest + nachbarn, scene, kante):
                aus.append(ding)
                nachbarn.append(koerper(ding))
                break
    return aus


def tuer(scene, ort, schrank, lang=0.60):
    """Die offene Tür zu einem Fach aus fach(), im rechten Winkel an der Seite des Arms, vom Boden bis über das Fach.

    lang: höchstens so breit, m. Ein breiteres Fach hat zwei Türen.
    """
    _, block, _, _ = _von_der_kante(scene, ort)
    aussen, innen = (_quer(scene, b) + seite * b.size[1] / 2 for name, seite in (('seite_aussen', 1), ('seite_innen', -1))
                     for b in schrank if b.name == name)
    return block('tuer', (-min(lang, innen - aussen), 0.0), (aussen - 0.02, aussen), (-0.6, 0.6))


def nebenan(scene, ort, art, frei):
    """Eine Wand oder ein 10 cm vorstehender Kühlschrank neben der Fläche, frei m außen neben der Schulter."""
    _, block, _, _ = _von_der_kante(scene, ort)
    vorn = {'wand': -1.2, 'kuehlschrank': -0.10}[art]
    return block(art, (vorn, 0.60), (-frei - 0.60, -frei), (scene.floor_z - scene.table_top_z, 1.0))


def _quer(scene, ding):
    """Wo die Mitte eines Körpers quer zur Kante liegt, m."""
    yaw = next(b for b in scene.obstacles if b.name == 'tisch').yaw
    return -math.sin(yaw) * ding.center[0] + math.cos(yaw) * ding.center[1]


def platz(scene, dinge, ab=0.05, weit=0.80):
    """Was der L2 des HomeMy davon sähe: So weit ist im Rahmen des Arms (außen, innen) Platz, m.

    Es zählt, was vor der Kante steht, und nur weiter vorn als ab: Neben der Schulter und dahinter sieht er nichts. Weiter als
    weit neben die Mitte des Roboters misst er nicht.
    """
    aussen, innen = abs(scene.foot[1]) - weit, abs(scene.foot[1]) + weit
    for b in dinge:
        if not isinstance(b, tiefe.Box):
            continue
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        ecken = np.array([(x * b.size[0] / 2, y * b.size[1] / 2) for x, y in ((-1, -1), (-1, 1), (1, 1), (1, -1), (-1, -1))])
        p = np.vstack([np.linspace(a, e, 50) for a, e in zip(ecken, ecken[1:])]) @ [[c, s], [-s, c]] + b.center[:2]
        p = p[(p[:, 0] > ab) & (p[:, 0] < scene.table_front_x - 0.02)]
        if len(p) and p[:, 1].mean() < 0:
            aussen = max(aussen, float(p[:, 1].max()))
        elif len(p):
            innen = min(innen, float(p[:, 1].min()))
    return aussen, innen


def wuerfeln(rng, scene, ort, halb):
    """Nachbarn, Wände und Schränke um einen Gegenstand bei ort (x, y) mit dem Radius halb, als Körper aus tiefe.

    scene: mit der wahren Fläche. Die Fronten von Hochschränken schließen mit der Kante ab, wie in einer Küche.
    """
    punkt, block, (hinten, quer), kante = _von_der_kante(scene, ort)            # der Gegenstand von der Kante aus
    oben, aus, wand = scene.table_top_z, [], None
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
            if _passt(ding, ort, halb + luecke, fest + nachbarn, scene, kante):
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
