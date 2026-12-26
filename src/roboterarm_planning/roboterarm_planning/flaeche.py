"""Gemessene Abstellfläche: Tisch, Küchenzeile, Kommode. Ohne ROS (contracts/flaeche.md).

Der Roboter steht davor und misst drei Werte: Abstand und Drehung der Vorderkante und die Höhe. Der Arm plant mit dieser
Fläche statt mit der aus der Prüfszene. Was niemand gemessen hat, gilt als belegt: Unter der Fläche ist bis zum Boden
alles zu, ob dort ein Unterschrank steht, eine Schublade oder ein Stuhl.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

from . import szene

HOEHE = 0.40, 1.20              # m über dem Boden, alles andere ist ein Messfehler
NAHE = 0.22, 0.80               # m von der Schulter bis zur Kante. Näher hat der Arm vor der Fläche keinen Platz.
SCHIEF = math.radians(10.0)     # so weit darf der Roboter gegen die Kante gedreht stehen
ANZAHL = 5                      # so viele Messungen, der Median zählt
SCHWANKT = 0.020, math.radians(3.0), 0.010      # so weit dürfen sie auseinanderliegen: Abstand, Drehung, Höhe
RESERVE = 0.010, 0.030          # m: Um so viel rückt die Kante für die Planung zum Arm, mindestens und höchstens.
SEITLICH = 0.35                 # m neben der Schulter arbeitet der Arm, dort zählt auch der Fehler der Drehung
TIEFE, BREITE = 0.80, 2.40      # m, so groß gilt die Fläche. Wo sie endet, misst niemand.
KAMERA = 0.010                  # m, so weit darf die Handkamera die Fläche anders sehen als der Roboter
UNGEWISS = 0.020                # m, um so viel höher nimmt der Arm die Fläche an, bis die Handkamera sie gesehen hat


class Unbrauchbar(ValueError):
    """Mit dieser Messung darf der Arm nicht planen. Der Text sagt einer Person, warum."""


@dataclass(frozen=True)
class Flaeche:
    """Im Rahmen des Roboters wie im Körpermodell: x vorn, y links, Ursprung am Boden unter der Mitte."""
    abstand: float              # m geradeaus von der Mitte bis zur Kante
    drehung: float              # rad: Richtung in die Fläche hinein, 0 gerade voraus, positiv nach links
    hoehe: float                # m, Oberseite über dem Boden
    fehler: tuple = (0.004, math.radians(0.5), 0.001)       # Standardabweichung der drei Werte

    @property
    def reserve(self):
        """So viel näher plant der Arm die Kante, weil Abstand und Drehung nur auf wenige mm stimmen."""
        noetig = 2 * self.fehler[0] + SEITLICH * 2 * self.fehler[1]
        if not noetig <= RESERVE[1]:
            raise Unbrauchbar(f'Der Roboter hat die Kante nur auf {noetig * 100:.0f} cm genau gemessen, das reicht nicht.')
        return max(RESERVE[0], noetig)

    def in_szene(self, scene, reserve=None):
        """Dieselbe Szene mit dieser Fläche. Der Name bleibt „tisch“, was auch immer es ist. reserve: sonst die eigene."""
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
        return replace(scene, table_top_z=oben, table_front_x=weg / math.cos(drehung),
                       obstacles=tuple(b for b in scene.obstacles if b.name != 'tisch') + (block,))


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


def vorsicht(scene):
    """Ein Körper mehr für den Weg zum Suchblick: dieselbe Fläche, nur höher.

    Bis dahin kennt der Arm ihre Höhe nur vom Roboter. Liegt vorn ein Tablett, stimmt sie auf Zentimeter nicht.
    """
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')
    x, y, z = tisch.center
    return replace(tisch, name='vorsicht', center=(x, y, z + UNGEWISS / 2), size=(*tisch.size[:2], tisch.size[2] + UNGEWISS))


def kamera_stimmt(scene, gesehen_z):
    """Die Handkamera sieht die Fläche beim ersten Blick selbst. Passt ihre Höhe nicht, bleibt der Arm stehen."""
    daneben = gesehen_z - scene.table_top_z
    if not abs(daneben) <= KAMERA:
        raise Unbrauchbar(f'Die Handkamera sieht die Fläche {abs(daneben) * 100:.1f} cm '
                          f'{"höher" if daneben > 0 else "tiefer"}, als der Roboter gemessen hat.')
