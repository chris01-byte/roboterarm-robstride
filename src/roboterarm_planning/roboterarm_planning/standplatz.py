"""Wie weit vor einer Fläche soll der Roboter stehen, damit der Arm greifen kann? Ohne ROS.

Je höher die Fläche, desto weiter weg: Neben einer Küchenzeile von 0,91 m ist die Schulter nur 15 cm höher als die Platte,
und nahe Gegenstände lägen im Ellbogen. Die Bereiche stehen in config/standplatz.yaml, gerechnet mit
tools/greifraum/standplatz.py. Zwischen zwei Höhen zählt nur, was bei beiden geht.
"""
from functools import lru_cache
from pathlib import Path

import yaml


@lru_cache(maxsize=1)
def tabelle():
    local = Path(__file__).resolve().parents[1] / 'config' / 'standplatz.yaml'
    if not local.exists():
        from ament_index_python.packages import get_package_share_directory
        local = Path(get_package_share_directory('roboterarm_planning')) / 'config' / 'standplatz.yaml'
    return yaml.safe_load(local.read_text(encoding='utf-8'))


def bereich(hoehe, abstand, art='waagrecht'):
    """(von, bis) in m hinter der Kante: Dort greift der Arm überall, 10 cm nach jeder Seite. None: nirgends.

    art: 'waagrecht' mit waagrechter Hand, der Gegenstand bleibt aufrecht. 'geneigt' auch schräg von oben.
    """
    t = tabelle()
    hoehen = sorted(t['bereiche'])
    if not hoehen[0] <= hoehe <= hoehen[-1]:
        return None
    unten, oben = max(h for h in hoehen if h <= hoehe), min(h for h in hoehen if h >= hoehe)
    abstaende = t['abstaende']
    if not abstaende[0] <= abstand <= abstaende[-1]:
        return None
    links, rechts = max(a for a in abstaende if a <= abstand), min(a for a in abstaende if a >= abstand)
    teile = [t['bereiche'][h][art][abstaende.index(a)] for h in {unten, oben} for a in {links, rechts}]
    if any(b is None for b in teile):
        return None
    von, bis = max(b[0] for b in teile), min(b[1] for b in teile)
    return (von, bis) if von <= bis else None


def spielraum(hoehe, abstand, tiefe, art='waagrecht'):
    """So weit darf der Gegenstand weiter vorn oder hinten stehen als gemeldet, m. None: schon so nicht greifbar.

    Näher als der Anfang der Karte an der Kante steht nichts, das wäre fast schon heruntergefallen.
    """
    b = bereich(hoehe, abstand, art)
    if b is None or not b[0] <= tiefe <= b[1]:
        return None
    return min(b[1] - tiefe, tiefe - b[0] if b[0] > tabelle()['tiefen'][0] else b[1])


def bester(hoehe, tiefe):
    """Abstand der Schulter zur Kante mit dem größten Spielraum, m. None: Der Arm kommt nicht hin.

    Zuerst zählen Griffe mit waagrechter Hand. Bei gleichem Spielraum gilt der kürzere Abstand.
    """
    for art in ('waagrecht', 'geneigt'):
        wahl = [(spielraum(hoehe, a, tiefe, art), -a) for a in tabelle()['abstaende']]
        wahl = [w for w in wahl if w[0] is not None]
        if wahl:
            return -max(wahl)[1]
    return None
