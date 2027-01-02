"""Wiegen beim Anheben: Ist der Gegenstand im Greifer zu schwer für den Arm? Ohne ROS.

Jeder Motor meldet sein Moment. Gemessen wird zweimal am ruhenden Arm: am Griff, bevor die Finger schließen, und mit dem
Gegenstand 30 mm höher. Der Unterschied kommt fast nur von ihm. Was der Arm selbst wiegt, fällt heraus, denn er steht beide
Male fast gleich; seine Massen muss dafür niemand genau kennen.

Die Reibung verfälscht das, vor allem am Getriebe von J2. Jedes Gelenk zählt deshalb umso mehr, je länger sein Hebel und je
kleiner seine Reibung ist. Am Tisch entscheiden meist J4 und J6.

Steht ein Motor an seiner Momentgrenze, oder kommt der Greifer gar nicht hoch, trägt der Tisch noch mit. Dann wiegt der
Gegenstand mindestens so viel wie gemessen, oder etwas hält ihn fest. Ist er schwerer, als die Backen sicher halten, kann er
durch sie hindurchrutschen. Auch dann wiegt er mindestens so viel, denn die Motoren spüren nur die Reibung.
"""
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

ERDBESCHLEUNIGUNG = 9.81
ABGEHOBEN = 0.005       # so weit muss der Greifer gestiegen sein, damit der Gegenstand frei hängt, m
CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'gewicht.yaml'


class NichtGewogen(ValueError):
    """Ohne brauchbare Momente gibt es kein Gewicht. Der Aufrufer stellt den Gegenstand dann wieder ab."""


@dataclass(frozen=True)
class Stand:
    """Der ruhende Arm, gemittelt: Winkel in rad und Momente an den Gelenken in Nm, J1 bis J6."""
    winkel: tuple
    momente: tuple


@dataclass(frozen=True)
class Gewicht:
    kg: float
    mindestens: bool        # ein Motor stand an seiner Momentgrenze, der Gegenstand kam nicht vom Tisch, oder rutscht
    erlaubt_kg: float
    zu_schwer: bool
    rutscht: bool = False   # nur deshalb mindestens: Er ist schwerer, als die Backen sicher halten


def einstellungen(datei=None):
    if datei is None and not CONFIG.exists():
        from ament_index_python.packages import get_package_share_directory
        datei = Path(get_package_share_directory('roboterarm_planning')) / 'config' / 'gewicht.yaml'
    cfg = yaml.safe_load(Path(datei or CONFIG).read_text(encoding='utf-8'))
    if len(cfg['reibung_nm']) != 6 or not all(v > 0.0 for v in cfg['reibung_nm']):
        raise ValueError('gewicht.yaml: reibung_nm braucht sechs Werte über null')
    if not (cfg['erlaubt_kg'] > 0.0 and cfg['toleranz_kg'] >= 0.0 and cfg['eichung'] > 0.0 and
            0.0 < cfg['grenze_anteil'] <= 1.0 and cfg.get('rutscht_ab_kg', math.inf) > 0.0):
        raise ValueError('gewicht.yaml: ein Wert liegt außerhalb seines Bereichs')
    return cfg


class Waage:
    def __init__(self, arm, grenzen, cfg=None):
        """arm: rechnet mit grasp_point(winkel) die Lage des Greifpunkts. grenzen: Momentgrenze je Gelenk, Nm."""
        self.arm, self.grenzen = arm, np.asarray(grenzen, float)
        self.cfg = cfg or einstellungen()

    def hebel(self, winkel, h=1e-5):
        """So viel Moment braucht jedes Gelenk je kg am Greifpunkt, Nm/kg."""
        out = np.zeros(6)
        for i in range(6):
            hoch, tief = np.array(winkel, float), np.array(winkel, float)
            hoch[i] += h
            tief[i] -= h
            out[i] = ERDBESCHLEUNIGUNG * (self.arm.grasp_point(hoch)[2, 3] - self.arm.grasp_point(tief)[2, 3]) / (2.0 * h)
        return out

    def wiegen(self, leer, voll):
        """leer: Stand vor dem Schließen. voll: Stand nach dem Anheben, der Gegenstand hängt frei."""
        mehr = np.asarray(voll.momente, float) - np.asarray(leer.momente, float)
        hebel = self.hebel(voll.winkel)
        if not (np.all(np.isfinite(mehr)) and np.all(np.isfinite(hebel))):
            raise NichtGewogen('ein Motor meldet kein Moment')
        zaehlt = 1.0 / np.square(self.cfg['reibung_nm'])
        summe = float(np.sum(zaehlt * hebel * hebel))
        # Zwischen den beiden Messungen kann die Reibung in jedem Gelenk ihre Richtung wechseln, das ist zweimal ihr Betrag.
        if 2.0 / np.sqrt(max(summe, 1e-9)) > max(self.cfg['toleranz_kg'], 0.05):
            raise NichtGewogen('in dieser Stellung hat kein Gelenk genug Hebel')
        kg = max(0.0, self.cfg['eichung'] * float(np.sum(zaehlt * hebel * mehr)) / summe)
        erlaubt = float(self.cfg['erlaubt_kg'])
        am_ende = bool(np.any(np.abs(voll.momente) >= self.cfg['grenze_anteil'] * self.grenzen))
        zu_schwer = am_ende or kg > erlaubt + self.cfg['toleranz_kg']
        steht_noch = self.hoehe(voll.winkel) - self.hoehe(leer.winkel) < ABGEHOBEN
        if steht_noch and not zu_schwer:
            raise NichtGewogen('der Greifer ist nicht hochgekommen')
        rutscht = not (am_ende or steht_noch) and kg >= self.cfg.get('rutscht_ab_kg', math.inf)
        return Gewicht(kg, am_ende or steht_noch or rutscht, erlaubt, zu_schwer, rutscht)

    def hoehe(self, winkel):
        return float(self.arm.grasp_point(np.asarray(winkel, float))[2, 3])

    def durchhang(self, soll, ist):
        """So weit hängt der Greifpunkt unter seinem Sollwert, m. Je schwerer die Last, desto weiter."""
        return max(0.0, self.hoehe(soll) - self.hoehe(ist))
