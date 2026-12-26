"""Ist ein Gegenstand von hier aus greifbar? Ohne ROS und in Bruchteilen einer Sekunde.

Geprüft wird wie bei der echten Planung: Vorgriff, gerade heran, 5 cm anheben, mit der genauen Oberfläche des Arms und
10 mm Luft und dazu mit den Hüllen, mit denen MoveIt plant. Den Weg zum Vorgriff sucht erst MoveIt. An der Prüfszene
stimmt die Karte bis auf eine von 30 Stellen mit der von MoveIt überein (25.12.2026).
"""
import copy
import math

import numpy as np

from . import griff, szene
from .griffablauf import LIMIT_MARGIN
from .koerper_pruefen import JOINTS, umriss
from .pruefung import check_path, duenner

LUFT = 0.010                    # m, wie ABSTAND in roboterarm_nachmessen
HERAN, HOCH = 8, 4              # in so vielen Schritten wird die gerade Strecke zum Griff und nach oben gerechnet
SPRUNG = math.radians(25)       # so weit darf sich kein Gelenk auf 1 cm gerader Strecke drehen, sonst ist es ein Umklappen


def lage(drehung, ort):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = drehung, ort
    return m


class Pruefer:
    """world: roboterarm_nachmessen.kuenstlich.World, von ihr kommen Kinematik und Oberfläche des Arms.

    raster: Punkte auf dem Arm nur in diesem Raster, m. Das geht dreimal so schnell und reicht zum Aussuchen, wenn vor dem
    Fahren noch genau geprüft wird.
    """

    def __init__(self, world, raster=None):
        from roboterarm_nachmessen import blick
        self.world, self.blick = world, blick
        self.arm, self.huelle = copy.copy(world.geometry), copy.copy(world.geometry)
        self.huelle.points = umriss(world.geometry)
        if raster:
            for geometrie in (self.arm, self.huelle):
                geometrie.points = {link: duenner(p, raster) for link, p in geometrie.points.items()}
        self.seeds = [np.radians(s) for s in blick.SEEDS_DEG]
        arm = world.arm
        self.schulter, self.zum_handgelenk = arm.chain[0][0] + arm.chain[1][0], np.linalg.inv(arm.grasp)

    def griff(self, scene, x, y, art='dose', gruende=None):
        """(Griff, Winkel im Vorgriff) für einen Gegenstand bei x, y auf der Fläche der Szene, sonst None.

        gruende zählt, woran die Griffe scheiterten.
        """
        spec = scene.objects[art]
        halb = (spec['durchmesser'] if 'durchmesser' in spec else math.hypot(spec['breite'], spec['tiefe'])) / 2
        oben = scene.table_top_z
        ding = szene.Cylinder('ziel', (x, y, oben + 0.001 + spec['hoehe'] / 2), halb + 0.002, spec['hoehe'] - 0.002)
        strecken = self.strecken(griff.candidates((x, y), oben + griff.grip_height(spec['hoehe'])))
        for g, haltungen in self.freie(scene, strecken, ding, gruende):
            return g, haltungen[0]
        return None

    def strecken(self, griffe):
        """Zu jedem Griff die Winkel vom Vorgriff gerade heran und angehoben, ohne Hindernisse: [(Griff, Winkel, Grund)].

        Wo der Arm die Strecke nicht in einem Zug fährt, ist Winkel None und Grund sagt, woran es liegt.
        """
        arm, griffe = self.world.arm, list(griffe)
        gruende = [''] * len(griffe)
        for i, g in enumerate(griffe):
            weit = [np.linalg.norm((lage(g.rotation, p) @ self.zum_handgelenk)[:3, 3] - self.schulter) for p in (g.position, g.pre)]
            gruende[i] = 'zu weit' if max(weit) > self.blick.WRIST_MAX else 'zu nah' if min(weit) < self.blick.WRIST_MIN else ''
        offen = [i for i, grund in enumerate(gruende) if not grund]
        bahnen = {i: [] for i in offen}

        def weiter(q, ziele, seeds, grund):
            """Der nächste Punkt für alle, die noch im Rennen sind."""
            nonlocal offen
            neu = arm.ik_many([lage(griffe[i].rotation, z) for i, z in zip(offen, ziele)], seeds) if offen else np.zeros((0, 6))
            geht = np.isfinite(neu).all(axis=1)
            if q is not None:
                geht &= ~(np.abs(np.where(np.isfinite(neu), neu, 0.0) - q).max(axis=1) > SPRUNG)
            for i, ok, w in zip(offen, geht, neu):
                if ok:
                    bahnen[i].append(w)
                else:
                    gruende[i] = grund
            offen = [i for i, ok in zip(offen, geht) if ok]
            return neu[geht]

        q = weiter(None, [griffe[i].pre for i in offen], self.seeds, 'kein Vorgriff')
        knapp = np.minimum(q - arm.lower, arm.upper - q).min(axis=1) < LIMIT_MARGIN if len(q) else np.zeros(0, bool)
        for i, zu_knapp in zip(offen, knapp):
            gruende[i] = 'an einer Gelenkgrenze' if zu_knapp else ''
        offen, q = [i for i, zu_knapp in zip(offen, knapp) if not zu_knapp], q[~knapp]
        for von, nach, schritte in (('pre', 'position', HERAN), ('position', 'lift', HOCH)):
            for k in range(1, schritte + 1):
                ziele = [np.add(getattr(griffe[i], von), np.subtract(getattr(griffe[i], nach), getattr(griffe[i], von)) * k / schritte)
                         for i in offen]
                q = weiter(q, ziele, q[:, None, :], 'kein gerader Weg')
        return [(g, None if grund else bahnen[i], grund) for i, (g, grund) in enumerate(zip(griffe, gruende))]

    def freie(self, scene, strecken, ding, gruende=None):
        """Der Reihe nach jeder Griff, dessen Strecke frei ist: (Griff, Winkel). ding: Hülle des Gegenstands."""
        for g, haltungen, grund in strecken:
            grund = grund or self.stoesst(scene, haltungen, ding)
            if not grund:
                yield g, haltungen
            elif gruende is not None:
                gruende[grund] = gruende.get(grund, 0) + 1

    def stoesst(self, scene, haltungen, ding):
        """Womit der Arm auf dieser Strecke zusammenstieße, '' wenn sie frei ist."""
        fuss = {('arm_base_link', b.name) for b in scene.obstacles}
        for geometrie, luft in ((self.arm, LUFT), (self.huelle, 0.0)):
            hit = (check_path(geometrie, scene, JOINTS, haltungen[:1], extra=[ding], skip=fuss, margin=luft)
                   or check_path(geometrie, scene, JOINTS, haltungen, skip=fuss, margin=luft, step_deg=4.0))
            if hit is not None:
                return f'{hit[1]} an {hit[2]}'
        return ''
