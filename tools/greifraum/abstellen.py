#!/usr/bin/env python3
"""Rechnet, wie tief hinter der Kante der Arm abstellen kann, je Höhe der Fläche, und schreibt config/abstellen.yaml.

    ROBOTERARM_KOERPER=<Körpermodell des Roboters> python3 tools/greifraum/abstellen.py

Der Arm beginnt in der Fahrhaltung mit einer Dose, um 20 Grad geneigt gegriffen. Eine Tiefe zählt, wenn er sie an fünf Stellen von
11 cm außen bis 1 cm innen neben der Schulter senkrecht absetzen kann und der ganze Weg dorthin senkrecht geht, und das aus jedem
der ABSTAENDE: So ungenau kommt der Roboter an. Die Fläche ist leer, unter ihr ist alles zu. Dauert auf vier Kernen gut 5 Minuten.
"""
import argparse
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
SRC = Path(__file__).resolve().parents[2] / 'src'
sys.path[:0] = [str(SRC / p) for p in ('roboterarm_planning', 'roboterarm_nachmessen', 'roboterarm_kalibrierung')]
import numpy as np  # noqa: E402
from roboterarm_planning import aufrecht, flaeche, griff, szene  # noqa: E402
from roboterarm_planning.pruefung import held_surface  # noqa: E402

HOEHEN = (0.55, 0.60, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.95)
ABSTAND, ABSTAENDE = 0.42, (0.39, 0.42, 0.44)   # m von der Mitte des Roboters zur Kante: gewollt, und so ungenau kommt er an
TIEFEN = (0.05, 0.08, 0.11, 0.14, 0.17, 0.20)
SEITLICH = (-0.11, -0.08, -0.05, -0.02, 0.01)
RADIUS, HOCH, NEIGUNG = 0.0345, 0.115, math.radians(20)
ZIEL = SRC / 'roboterarm_planning' / 'config' / 'abstellen.yaml'
_WELT = {}


def reihe(auftrag):
    """Für eine Höhe und einen Abstand: die Tiefen, an denen alle fünf Stellen gehen."""
    from roboterarm_nachmessen import kuenstlich, platz, umsehen
    hoehe, abstand = auftrag
    if not _WELT:
        world = kuenstlich.World()
        _WELT.update(umsicht=umsehen.Umsicht(world), szene=szene.load(), huelle=aufrecht.Huelle(world.geometry))
    scene = flaeche.Flaeche(abstand, 0.0, hoehe).in_szene(_WELT['szene'])
    dose = szene.Cylinder('dose', (0.0, 0.0, 0.0), RADIUS, HOCH)
    ding = aufrecht.Ding.aus(dose, griff.grip_height(HOCH), NEIGUNG)
    suche = platz.Suche(_WELT['umsicht'], scene, ding, held_surface(dose, ding.unten, 0.003, NEIGUNG), aufrecht.fahrhaltung(NEIGUNG),
                        _WELT['huelle'], zufall=np.random.default_rng(0))
    orte = [(t, (scene.table_front_x + t, s)) for t in TIEFEN for s in SEITLICH]
    gehen = suche.erreicht([ort for _, ort in orte])
    return hoehe, abstand, [t for t in TIEFEN if all(ort in gehen for tief, ort in orte if tief == t)]


def bereich(tiefen):
    """Der längste Bereich ohne Lücke, [von, bis]."""
    laeufe, lauf = [], []
    for t in TIEFEN:
        lauf = lauf + [t] if t in tiefen else []
        laeufe.append(lauf)
    laenge = max(laeufe, key=len)
    return [laenge[0], laenge[-1]] if laenge else None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--hoehen', type=lambda s: tuple(float(v) for v in s.split(',')), default=HOEHEN)
    parser.add_argument('--nur-zeigen', action='store_true', help='nicht in die Tabelle schreiben')
    args = parser.parse_args()
    start, gehen = time.time(), {}
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1)) as pool:
        for hoehe, abstand, tiefen in pool.map(reihe, [(h, a) for h in args.hoehen for a in ABSTAENDE]):
            print(f'{hoehe:.2f} m aus {abstand:.2f} m: {tiefen}', flush=True)
            gehen.setdefault(hoehe, []).append(set(tiefen))
    tabelle = {h: bereich(set.intersection(*g)) for h, g in gehen.items()}
    text = ('# Wie tief hinter der Kante der Arm etwas abstellen kann, je Höhe der Fläche. Maße in m.\n'
            '# Geschrieben von tools/greifraum/abstellen.py, nicht von Hand ändern. Gelesen von standplatz.py in diesem Paket.\n'
            '# Der Roboter soll abstand vor der Kante stehen, von seiner Mitte aus. Die Bereiche gelten für alle abstaende.\n'
            f'abstand: {ABSTAND}\nabstaende: [{", ".join(str(a) for a in ABSTAENDE)}]\ntiefen:\n'
            + ''.join(f'  {h}: {"null" if b is None else b}\n' for h, b in sorted(tabelle.items())))
    print(text + f'{time.time() - start:.0f} s')
    if not args.nur_zeigen:
        ZIEL.write_text(text, encoding='utf-8')


if __name__ == '__main__':
    main()
