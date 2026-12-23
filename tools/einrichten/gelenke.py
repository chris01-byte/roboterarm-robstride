"""Die sechs Gelenke, wie das Einrichtprogramm sie braucht.

Die Zahlen kommen aus motoren.yaml, der einen Quelle für alle Programme. Gelesen werden sie ohne PyYAML, weil das am
Mac fehlt. Ein Test vergleicht das mit joints.py.
"""
import math
import pkgutil
import re
from pathlib import Path
from typing import NamedTuple

QUELLE = Path(__file__).resolve().parent / '../../src/roboterarm_robstride/config/motoren.yaml'
LINKS = 10              # Der linke Arm bekommt die Nummern 11 bis 16, dann verwechselt sie auch ein gemeinsamer Bus nicht.


class Gelenk(NamedTuple):
    name: str
    nummer: int
    typ: str
    getriebe: float
    richtung: int       # direction in motoren.yaml
    null: float         # Gelenkwinkel, bei dem der Motor auf null gesetzt wird, Grad
    grenze: float       # Momentgrenze, die der Wächter vor jeder Freigabe schreibt, Nm


def lade(links=False):
    """Alle Gelenke {'J1': Gelenk, ...} und die Überwachungszeit des Treibers in Takten."""
    text = QUELLE.read_text(encoding='utf-8') if QUELLE.exists() else \
        pkgutil.get_data(__name__, QUELLE.name).decode('utf-8')
    gelenke = {}
    for nr, inhalt in re.findall(r'^ +arm_j(\d): *\{([^}]*)\}', text, re.M):
        w = dict(re.findall(r'(\w+): *([^,\s]+)', inhalt))
        gelenke[f'J{nr}'] = Gelenk(f'J{nr}', int(w['can_id']) + LINKS * links, w['model'], float(w['gear_ratio']),
                                   int(w['direction']), round(math.degrees(float(w['position_offset'])), 3),
                                   float(w['limit_torque']))
    return gelenke, int(re.search(r'^watchdog_ticks: *(\d+)', text, re.M)[1])
