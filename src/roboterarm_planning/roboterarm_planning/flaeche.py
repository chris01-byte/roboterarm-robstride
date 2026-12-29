"""Gemessene Abstellfläche: Tisch, Küchenzeile, Kommode. Ohne ROS (contracts/flaeche.md).

Der Roboter steht davor und misst drei Werte: Abstand und Drehung der Vorderkante und die Höhe. Der Arm plant mit dieser
Fläche statt mit der aus der Prüfszene. Was niemand gemessen hat, gilt als belegt: Unter der Fläche ist bis zum Boden
alles zu, ob dort ein Unterschrank steht, eine Schublade oder ein Stuhl.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

from . import karte, szene

HOEHE = 0.40, 1.20              # m über dem Boden, alles andere ist ein Messfehler
NAHE = 0.22, 0.80               # m von der Schulter bis zur Kante. Näher hat der Arm vor der Fläche keinen Platz.
SCHIEF = math.radians(10.0)     # so weit darf der Roboter gegen die Kante gedreht stehen
ANZAHL = 5                      # so viele Messungen, der Median zählt
SCHWANKT = 0.020, math.radians(3.0), 0.010      # so weit dürfen sie auseinanderliegen: Abstand, Drehung, Höhe
RESERVE = 0.010, 0.030          # m: Um so viel rückt die Kante für die Planung zum Arm, mindestens und höchstens.
SEITLICH = 0.35                 # m neben der Schulter arbeitet der Arm, dort zählt auch der Fehler der Drehung
TIEFE, BREITE = 0.80, 2.40      # m, so groß gilt die Fläche. Wo sie endet, misst niemand.
KAMERA = 0.010                  # m, so weit darf die Handkamera die Fläche anders sehen als der Roboter
# Was neben dem Roboter vor der Kante steht, eine offene Schranktür, eine Wand, ein Kühlschrank, ist für den Arm auf jeder
# Seite eine senkrechte Wand vom Boden bis über ihn, von der Kante bis hinter ihn, so dick, dass keine Bahn dahinter herumführt.
WAENDE = AUSSEN, INNEN, HINTEN = 'platz_aussen', 'platz_innen', 'platz_hinten'
# Unter der Kante stehen oft Türen und Schubladen mit Griffen vor. So tief sieht die Handkamera nicht nach (karte.UNTEN), also
# gilt dort alles bis FRONT_VOR vor der Kante als belegt. Das ist 1 cm weniger, als die Karte darüber reicht: Diesen Zentimeter hält der
# Arm ohnehin Luft. Mit 9 cm käme er an Platten um 0,92 m nur noch 16 statt 20 cm tief, dort taucht sein Ellbogen vor der Kante ein.
FRONT, FRONT_VOR = 'front', karte.VORN - 0.010
GEMESSEN = 'tisch', FRONT, *WAENDE                          # diese Körper sind bei jeder Messung ein wenig anders
WAND_HINTEN, WAND_DICK, WAND_HOCH = -0.60, 0.50, 1.00       # m hinter und über der Schulter. Weiter reicht der Arm nicht
PLATZ = 0.08                    # m neben der Schulter: So viel braucht schon der hängende Arm mit etwas Luft
PLATZ_ANZAHL = 3                # so oft misst der Roboter, was neben ihm steht. Es zählt der engste Wert.
ZURUECK = 0.68                  # m von der Schulter zur Kante: So weit fährt er nach dem Griff zurück, bis der Arm nach „Tragen“ geht.

RAHMEN = 'base_footprint'       # So heißt der Rahmen des Roboters, derselbe wie im Körpermodell


class Unbrauchbar(ValueError):
    """Mit dieser Messung darf der Arm nicht planen. Der Text sagt einer Person, warum."""


@dataclass(frozen=True)
class Flaeche:
    """Im Rahmen des Roboters wie im Körpermodell: x vorn, y links, Ursprung am Boden unter der Mitte."""
    abstand: float              # m geradeaus von der Mitte bis zur Kante
    drehung: float              # rad: Richtung in die Fläche hinein, 0 gerade voraus, positiv nach links
    hoehe: float                # m, Oberseite über dem Boden
    fehler: tuple = (0.004, math.radians(0.5), 0.001)       # Standardabweichung der drei Werte
    # m: Bis zu diesen y links und rechts ist vor der Kante Platz, und ab diesem x hat der Roboter nachgesehen. None: überall
    platz: tuple = None

    @property
    def reserve(self):
        """So viel näher plant der Arm die Kante, weil Abstand und Drehung nur auf wenige mm stimmen."""
        noetig = 2 * self.fehler[0] + SEITLICH * 2 * self.fehler[1]
        if not noetig <= RESERVE[1]:
            raise Unbrauchbar(f'Der Roboter hat die Kante nur auf {noetig * 100:.0f} cm genau gemessen, das reicht nicht.')
        return max(RESERVE[0], noetig)

    def in_szene(self, scene, reserve=None, front=True):
        """Dieselbe Szene mit dieser Fläche. Der Name bleibt „tisch“, was auch immer es ist. reserve: sonst die eigene.
        front=False: ohne die Sperre unter der Kante, für Prüfungen, die wissen, was dort wirklich steht."""
        seite = -1.0 if scene.mirrored else 1.0             # der linke Arm rechnet spiegelbildlich
        drehung = seite * self.drehung
        hinein = np.array([math.cos(drehung), math.sin(drehung)])
        weg = float(np.array([self.abstand - scene.foot[0], -seite * scene.foot[1]]) @ hinein)      # Lot von der Schulter
        if not NAHE[0] <= weg <= NAHE[1]:
            raise Unbrauchbar(f'Der Roboter steht mit der Schulter {weg * 100:.0f} cm vor der Kante, der Arm braucht '
                              f'{NAHE[0] * 100:.0f} bis {NAHE[1] * 100:.0f} cm.')
        oben, reserve = self.hoehe + scene.floor_z, self.reserve if reserve is None else reserve
        mitte = hinein * (weg + (TIEFE - reserve) / 2)
        block = szene.Box('tisch', (*mitte, oben - self.hoehe / 2), (TIEFE + reserve, BREITE, self.hoehe), drehung)
        hoch = self.hoehe - karte.UNTEN
        sperre = szene.Box(FRONT, (*(hinein * (weg - FRONT_VOR / 2)), oben - self.hoehe + hoch / 2), (FRONT_VOR, BREITE, hoch), drehung)
        neu = replace(scene, table_top_z=oben, table_front_x=weg / math.cos(drehung),
                      obstacles=tuple(b for b in scene.obstacles if b.name not in ('tisch', FRONT)) + ((block, sperre) if front else (block,)))
        if self.platz is None:
            return mit_seiten(neu, None)
        *neben, hinten = self.platz
        neben = [seite * (y - scene.foot[1]) for y in neben]                    # von der Schulter aus, positiv: innen
        return mit_seiten(neu, (min(neben), max(neben), hinten - scene.foot[0]))


def mit_seiten(scene, platz):
    """Die Szene mit Wänden neben dem Roboter. platz: im Rahmen des Arms y außen und innen, x hinten, m, None: keine Wände.

    Weiter hinten als dieses x hat niemand nachgesehen. Dort bleibt außen nur der Platz, durch den der hängende Arm selbst kam.
    """
    ohne = tuple(b for b in scene.obstacles if b.name not in WAENDE)
    if platz is None:
        return replace(scene, obstacles=ohne)
    aussen, innen, hinten = platz
    if not (aussen <= -PLATZ and innen >= PLATZ):
        raise Unbrauchbar(f'Neben der Schulter sind nur {max(min(-aussen, innen), 0.0) * 100:.0f} cm Platz, der Arm braucht '
                          f'mindestens {PLATZ * 100:.0f}.')
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')

    def wand(name, vorn, y, dazu):
        return szene.Box(name, ((vorn + WAND_HINTEN) / 2, y + dazu * WAND_DICK / 2, (WAND_HOCH + scene.floor_z) / 2),
                         (vorn - WAND_HINTEN, WAND_DICK, WAND_HOCH - scene.floor_z))
    # Bis zur Kante, dahinter weiß die Karte mehr.
    waende = [wand(name, scene.table_front_x - math.tan(tisch.yaw) * y, y, dazu)
              for name, y, dazu in ((AUSSEN, aussen, -1.0), (INNEN, innen, 1.0))]
    if hinten > WAND_HINTEN:
        waende.append(wand(HINTEN, hinten, -PLATZ, -1.0))
    return replace(scene, obstacles=ohne + tuple(waende))


def seiten(scene):
    """Kehrt mit_seiten um: (außen, innen, hinten) oder None."""
    waende = {b.name: b for b in scene.obstacles}
    if AUSSEN not in waende:
        return None
    a, i, h = waende[AUSSEN], waende[INNEN], waende.get(HINTEN)
    return a.center[1] + a.size[1] / 2, i.center[1] - i.size[1] / 2, h.center[0] + h.size[0] / 2 if h else WAND_HINTEN


def nie_gesehen(scene):
    """Der Raum außen neben und hinter der Schulter, in den niemand sah, so lang, wie der Roboter nach dem Griff zurückfährt.

    Hält der Arm dabei still, darf nichts von ihm darin liegen: Er würde blind hindurchgezogen. None: Es wurde überall gesehen.
    """
    wand = next((b for b in scene.obstacles if b.name == HINTEN), None)
    if wand is None:
        return None
    weit = max(ZURUECK - scene.table_front_x, 0.0)
    return replace(wand, center=(wand.center[0] + weit / 2, *wand.center[1:]), size=(wand.size[0] + weit, *wand.size[1:]))


def zum_roboter(scene, punkt):
    """Ein Punkt aus dem Rahmen des Arms in dem des Roboters (RAHMEN): x vorn, y links, z über dem Boden. Kehrt in_szene um."""
    x, y, z = (float(v) for v in punkt)
    return x + scene.foot[0], (-y if scene.mirrored else y) + scene.foot[1], z - scene.floor_z


def zum_arm(scene, punkt):
    """Umgekehrt: ein Punkt aus dem Rahmen des Roboters in dem des Arms."""
    x, y, z = (float(v) for v in punkt)
    return x - scene.foot[0], (y - scene.foot[1]) * (-1.0 if scene.mirrored else 1.0), z + scene.floor_z


def aus_messungen(messungen):
    """Eine Fläche aus mehreren Messungen hintereinander, jede (abstand, drehung, hoehe, fehler). Der Median zählt."""
    if len(messungen) < ANZAHL:
        raise Unbrauchbar('Der Roboter misst keine Fläche vor sich.' if not messungen else
                          f'Der Roboter hat die Fläche nur {len(messungen)}-mal gemessen, nötig sind {ANZAHL} Messungen.')
    werte = np.array([m[:3] for m in messungen], float)
    fehler = np.array([m[3] for m in messungen], float)
    if not np.isfinite(werte).all():
        raise Unbrauchbar('Der Roboter meldet für die Fläche keine Zahlen.')
    if not np.isfinite(fehler).all():
        raise Unbrauchbar('Der Roboter sagt nicht, wie genau er die Fläche gemessen hat.')
    spanne = np.ptp(werte, axis=0)
    if np.any(spanne > SCHWANKT):
        raise Unbrauchbar(f'Die Messung der Fläche schwankt: Abstand {spanne[0] * 100:.1f} cm, Drehung '
                          f'{math.degrees(spanne[1]):.1f} Grad, Höhe {spanne[2] * 100:.1f} cm. Steht der Roboter still?')
    abstand, drehung, hoehe = (float(v) for v in np.median(werte, axis=0))
    if not HOEHE[0] <= hoehe <= HOEHE[1]:
        raise Unbrauchbar(f'Die Fläche soll {hoehe:.2f} m hoch sein. Der Arm greift nur zwischen {HOEHE[0]:.2f} und '
                          f'{HOEHE[1]:.2f} m.')
    if abs(drehung) > SCHIEF:
        raise Unbrauchbar(f'Der Roboter steht {abs(math.degrees(drehung)):.0f} Grad schief vor der Fläche, erlaubt sind '
                          f'{math.degrees(SCHIEF):.0f}.')
    return Flaeche(abstand, drehung, hoehe, tuple(float(v) for v in np.median(fehler, axis=0)))


def platz_aus(messungen):
    """(links, rechts, hinten) für Flaeche.platz aus mehreren Messungen, jede die Ecken [(x, y)] des freien Platzes.

    Je Seite zählt das Engste, hinten das Vorderste. Schweigt der Roboter dazu, nimmt der Arm nicht an, dass Platz ist.
    """
    if len(messungen) < PLATZ_ANZAHL:
        raise Unbrauchbar('Der Roboter sagt nicht, wie viel Platz neben ihm ist.')
    if not all(ecken and np.isfinite(ecken).all() and min(y for _, y in ecken) < 0.0 < max(y for _, y in ecken)
               for ecken in messungen):
        raise Unbrauchbar('Der Roboter meldet neben sich keinen brauchbaren Platz.')
    y = np.array([p[1] for ecken in messungen for p in ecken])
    return float(y[y > 0].min()), float(y[y < 0].max()), float(max(min(x for x, _ in ecken) for ecken in messungen))


def kamera_stimmt(scene, gesehen_z):
    """Die Handkamera sieht die Fläche beim ersten Blick selbst. Passt ihre Höhe nicht, bleibt der Arm stehen.

    Bis dahin ist er noch ganz vor der Kante (karte.py), ein Fehler in der Höhe schadet also nicht.
    """
    daneben = gesehen_z - scene.table_top_z
    if not abs(daneben) <= KAMERA:
        raise Unbrauchbar(f'Die Handkamera sieht die Fläche {abs(daneben) * 100:.1f} cm '
                          f'{"höher" if daneben > 0 else "tiefer"}, als der Roboter gemessen hat.')
