#!/usr/bin/env python3
"""Rechnet, von wo aus der Arm an Flächen jeder Höhe greifen kann, und schreibt config/standplatz.yaml.

    ROBOTERARM_KOERPER=<Körpermodell des Roboters> python3 tools/greifraum/standplatz.py [--hoehen 0.75,0.91] [--roh roh.json]

Je Höhe, Tiefe hinter der Kante und Abstand der Schulter prüft erreichbar.Pruefer eine Dose an fünf Stellen von 15 cm außen
bis 5 cm innen neben der Schulter. Eine Stelle zählt nur, wenn alle fünf gehen: So ungenau kommt der Roboter an. Unter der
Fläche ist alles zu. Dauert auf vier Kernen etwa vier Minuten.
"""
import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
SRC = Path(__file__).resolve().parents[2] / 'src'
sys.path[:0] = [str(SRC / p) for p in ('roboterarm_planning', 'roboterarm_nachmessen', 'roboterarm_kalibrierung')]
from roboterarm_planning import flaeche, szene  # noqa: E402
from roboterarm_planning.erreichbar import Pruefer  # noqa: E402

HOEHEN = (0.55, 0.60, 0.65, 0.70, 0.75, 0.80, 0.85, 0.88, 0.91, 0.93, 0.95, 1.00, 1.05)
TIEFEN = (0.04, 0.08, 0.12, 0.16, 0.20, 0.24, 0.28)
ABSTAENDE = (0.28, 0.31, 0.34, 0.37, 0.40, 0.43, 0.46, 0.49, 0.52)
SEITLICH = (-0.15, -0.10, -0.05, 0.0, 0.05)
ZIEL = SRC / 'roboterarm_planning' / 'config' / 'standplatz.yaml'
_WELT = {}


def stelle(auftrag):
    """Neigung der Hand beim Griff in Grad, None: kein Griff."""
    from roboterarm_nachmessen import kuenstlich
    hoehe, tiefe, abstand, seitlich = auftrag
    if not _WELT:
        _WELT['pruefer'], _WELT['szene'] = Pruefer(kuenstlich.World()), szene.load()
    scene = flaeche.Flaeche(abstand, 0.0, hoehe).in_szene(_WELT['szene'])
    gefunden = _WELT['pruefer'].griff(scene, abstand + tiefe, seitlich)
    return None if gefunden is None else gefunden[0].pitch_deg


def rechnen(hoehen, roh):
    """{höhe/tiefe/abstand/seitlich: Neigung oder null}. Was schon in roh steht, wird nicht noch einmal gerechnet."""
    beginn = time.monotonic()
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1)) as pool:
        for h in hoehen:
            offen = [(h, t, d, s) for t in TIEFEN for d in ABSTAENDE for s in SEITLICH if f'{h}/{t}/{d}/{s}' not in roh]
            roh.update(zip(('/'.join(map(str, a)) for a in offen), pool.map(stelle, offen, chunksize=5)))
            print(f'Höhe {h:.2f} m, {time.monotonic() - beginn:.0f} s', flush=True)
    return roh


def laengster(gut):
    """Der längste zusammenhängende Bereich von Tiefen, in dem alles geht."""
    beste, lauf = [], []
    for tiefe, ok in zip(TIEFEN, gut):
        lauf = lauf + [tiefe] if ok else []
        beste = max(beste, lauf, key=len)
    return [beste[0], beste[-1]] if beste else None


def zeilen(hoehen, roh):
    yield '# Wie weit hinter der Kante der Arm greift, je Höhe der Fläche und Abstand der Schulter zur Kante. Maße in m.'
    yield '# Geschrieben von tools/greifraum/standplatz.py, nicht von Hand ändern. Gelesen von standplatz.py in diesem Paket.'
    yield '# waagrecht: mit waagrechter Hand. geneigt: auch schräg von oben. Je Abstand ein Bereich [von, bis] oder null.'
    yield f'tiefen: {list(TIEFEN)}'
    yield f'abstaende: {list(ABSTAENDE)}'
    yield 'bereiche:'
    for h in hoehen:
        yield f'  {h}:'
        for art, ok in (('waagrecht', lambda n: n == 0), ('geneigt', lambda n: n is not None)):
            gut = [[all(ok(roh[f'{h}/{t}/{d}/{s}']) for s in SEITLICH) for t in TIEFEN] for d in ABSTAENDE]
            bereiche = [laengster(g) for g in gut]
            yield f'    {art + ":":11s}{json.dumps(bereiche)}'


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--hoehen', type=lambda t: tuple(float(v) for v in t.split(',')), default=HOEHEN)
    parser.add_argument('--roh', type=Path, help='Zwischenstand, JSON: hier geht es beim nächsten Mal weiter')
    parser.add_argument('--ziel', type=Path, default=ZIEL)
    args = parser.parse_args()
    roh = json.loads(args.roh.read_text()) if args.roh and args.roh.exists() else {}
    rechnen(args.hoehen, roh)
    if args.roh:
        args.roh.write_text(json.dumps(roh))
    args.ziel.write_text('\n'.join(zeilen(args.hoehen, roh)) + '\n', encoding='utf-8')
    print(f'geschrieben: {args.ziel}')


if __name__ == '__main__':
    main()
