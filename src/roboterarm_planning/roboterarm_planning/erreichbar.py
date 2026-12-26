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
from .pruefung import check_path

LUFT = 0.010                    # m, wie ABSTAND in roboterarm_nachmessen
SPRUNG = math.radians(25)       # so weit darf sich kein Gelenk auf 1 cm gerader Strecke drehen, sonst ist es ein Umklappen


def lage(drehung, ort):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = drehung, ort
    return m


class Pruefer:
    """world: roboterarm_nachmessen.kuenstlich.World, von ihr kommen Kinematik und Oberfläche des Arms."""

    def __init__(self, world):
        from roboterarm_nachmessen import blick
        self.world, self.blick = world, blick
        self.huelle = copy.copy(world.geometry)
        self.huelle.points = umriss(world.geometry)
        self.seeds = [np.radians(s) for s in blick.SEEDS_DEG]
        arm = world.arm
        self.schulter, self.zum_handgelenk = arm.chain[0][0] + arm.chain[1][0], np.linalg.inv(arm.grasp)

    def gerade(self, q, drehung, von, nach, schritte):
        """Gelenkwinkel auf der geraden Strecke, None, wenn der Arm sie nicht in einem Zug fährt."""
        out = []
        for k in range(1, schritte + 1):
            ziel = self.world.arm.ik(lage(drehung, np.add(von, np.subtract(nach, von) * k / schritte)), 'grasp', [q])
            if ziel is None or np.abs(ziel - q).max() > SPRUNG:
                return None
            out.append(ziel)
            q = ziel
        return out

    def griff(self, scene, x, y, art='dose', gruende=None):
        """(Griff, Winkel im Vorgriff) für einen Gegenstand bei x, y auf der Fläche der Szene, sonst None.

        gruende zählt, woran die Griffe scheiterten.
        """
        spec = scene.objects[art]
        halb = (spec['durchmesser'] if 'durchmesser' in spec else math.hypot(spec['breite'], spec['tiefe'])) / 2
        oben = scene.table_top_z
        ding = szene.Cylinder('ziel', (x, y, oben + 0.001 + spec['hoehe'] / 2), halb + 0.002, spec['hoehe'] - 0.002)
        for g in griff.candidates((x, y), oben + griff.grip_height(spec['hoehe'])):
            q, grund = self._einer(scene, g, ding)
            if q is not None:
                return g, q
            if gruende is not None:
                gruende[grund] = gruende.get(grund, 0) + 1
        return None

    def _einer(self, scene, g, ding):
        arm = self.world.arm
        weit = [np.linalg.norm((lage(g.rotation, p) @ self.zum_handgelenk)[:3, 3] - self.schulter) for p in (g.position, g.pre)]
        if max(weit) > self.blick.WRIST_MAX:
            return None, 'zu weit'
        if min(weit) < self.blick.WRIST_MIN:
            return None, 'zu nah'
        q = arm.ik(lage(g.rotation, g.pre), 'grasp', self.seeds)
        if q is None:
            return None, 'kein Vorgriff'
        if np.min(np.minimum(q - arm.lower, arm.upper - q)) < LIMIT_MARGIN:
            return None, 'an einer Gelenkgrenze'
        hin = self.gerade(q, g.rotation, g.pre, g.position, 8)
        hoch = hin and self.gerade(hin[-1], g.rotation, g.position, g.lift, 4)
        if not hoch:
            return None, 'kein gerader Weg'
        fuss = {('arm_base_link', b.name) for b in scene.obstacles}
        for geometrie, luft in ((self.world.geometry, LUFT), (self.huelle, 0.0)):
            hit = (check_path(geometrie, scene, JOINTS, [q], extra=[ding], skip=fuss, margin=luft)
                   or check_path(geometrie, scene, JOINTS, [q, *hin, *hoch], skip=fuss, margin=luft, step_deg=4.0))
            if hit is not None:
                return None, f'{hit[1]} an {hit[2]}'
        return q, ''
