#!/usr/bin/env python3
"""Umsehen an vielen gewürfelten Flächen, ohne ROS und ohne MoveIt: Wie oft findet der Arm einen Griff, und nach wie vielen Blicken?

    python3 tools/nachmessen/serie.py voll 1 50 [ideal]

Die Reihen (voll, fach, neben, fronten, runde, flaechen, tische) stehen in roboterarm_bringup/test/ablauf_ankunft.py. ideal: mit der
Kamera ohne verschmierte Kanten, wie bis zum 31.12.2026 angenommen. Damit lässt sich sehen, was die wirkliche den Arm kostet.

Geprüft wird an der Wahrheit, die der Arm nicht kennt: wie nah die Blicke und der Griffweg allem Fremden kommen, und ob die Karte etwas
für frei hält, wo etwas steht. Die Bahnen zwischen den Blicken plant erst MoveIt, die fehlen hier. Dauert auf vier Kernen etwa 5 s je Fall.
"""
import argparse
import math
import os
import sys
import warnings
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
SRC = Path(__file__).resolve().parents[2] / 'src'
sys.path[:0] = [str(SRC / p) for p in ('roboterarm_planning', 'roboterarm_nachmessen', 'roboterarm_kalibrierung', 'roboterarm_bringup/test')]
import numpy as np  # noqa: E402

import ablauf_ankunft as ankunft  # noqa: E402
from roboterarm_nachmessen import blick, kuenstlich, tiefe, umgebung, umsehen  # noqa: E402
from roboterarm_planning import flaeche, karte  # noqa: E402
from roboterarm_planning.pruefung import clearances, fill_in  # noqa: E402

REIHEN = {'voll': ankunft.voll, 'fach': ankunft.faecher, 'neben': ankunft.neben, 'fronten': ankunft.fronten, 'runde': ankunft.runde,
          'flaechen': ankunft.flaechen, 'tische': ankunft.tische}
BILDER = 3                      # aus so vielen mittelt der Arm eines (ablauf.Looker.pictures)
TIEF_DRIN = 0.004               # m in einem Ding: So viel weiter als seine Oberfläche darf nichts frei sein
_UMSICHT = {}


def fall(auftrag):
    reihe, nummer, ideal = auftrag
    warnings.simplefilter('ignore')
    if ideal not in _UMSICHT:                                           # je Prozess nur einmal, das Laden dauert Sekunden
        world = kuenstlich.World()
        world.camera = tiefe.ideal(world.camera) if ideal else world.camera
        _UMSICHT[ideal] = umsehen.Umsicht(world), world.scene
    umsicht, szene = _UMSICHT[ideal]
    world = umsicht.world
    a = next(f for f in REIHEN[reihe]() if f['nr'] == nummer)
    art, rng = ankunft.ARTEN[nummer % 3], np.random.default_rng(nummer)
    gier = float(rng.uniform(0, math.pi)) if art == 'schachtel' else 0.0
    wahr = ankunft.als_flaeche(a['wahr']).in_szene(szene, reserve=0.0, front=False)
    dinge = ankunft.fremdes(a, wahr, art)
    fremd = [umgebung.koerper(d) for d in dinge]
    aussen, innen = umgebung.platz(wahr, dinge)
    world.scene = wahr
    moeglich = not a.get('eng') and ankunft.moeglich(SimpleNamespace(world=world, umsicht=umsicht), wahr, tuple(fremd), art, a['steht'], gier)
    bekannt = flaeche.mit_seiten(ankunft.als_flaeche(a['gemessen'], ankunft.L2_FEHLER).in_szene(szene), (aussen + 0.013, innen - 0.013, -0.50))
    world.scene = bekannt
    ziel = tiefe.make_object(art, world.cfg['gegenstaende'][art], 'ziel', *a['steht'], wahr.table_top_z, gier)
    zu_sehen = [*platte(a, wahr, dinge), *dinge, ziel]
    haltungen, leiser = [], tiefe.averaged(world.camera, BILDER)

    def fahren(q, _):
        haltungen.append(q)
        return True

    def aufnehmen():
        lage = world.arm.camera(haltungen[-1])
        bild = tiefe.render(leiser, lage, zu_sehen, rng=rng, gripper=world.gripper_depth())
        return lage, world.trim(bild, lage), BILDER, world.gripper_filter(world.arm.link6(haltungen[-1]))
    try:
        fund = umsehen.erkunden(umsicht, bekannt, np.array(a['gemeldet']), art, fahren, aufnehmen, daneben=a.get('genau'))
    except flaeche.Unbrauchbar as fehler:
        fund = umsehen.Fund(grund=str(fehler))
    world.scene = szene
    nah = {}
    if fund.wahl:
        echt = replace(wahr, obstacles=tuple(fremd))
        for q in [*haltungen, *fill_in(fund.wahl[0][1], 3.0)]:
            for (_, name), weg in clearances(world.geometry, echt, blick.JOINTS, q, 0.05).items():
                nah[name] = min(weg, nah.get(name, 1.0))
    wer = min(nah, key=nah.get, default='')
    return {'nr': nummer, 'moeglich': bool(moeglich), 'griff': bool(fund.wahl), 'blicke': fund.blicke, 'grund': fund.grund,
            'nah_mm': round(1000 * nah[wer], 1) if nah else None, 'an': wer, 'falsch_frei': falsch_frei(fund.karte, fremd),
            'lage_mm': None if fund.messung is None else round(1000 * math.dist(fund.messung.center[:2], a['steht'][:2]), 1)}


def platte(a, wahr, dinge):
    """Was die Kamera vom Tisch sieht. Einen runden bringt umgebung.py selbst mit."""
    out = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in wahr.obstacles if b.name == 'boden']
    if any(d.name.startswith(umgebung.EIGENER_TISCH) for d in dinge):
        return out
    b = next(b for b in wahr.obstacles if b.name == 'tisch')
    dick, weg = a.get('platte') or b.size[2], (b.size[0] - ankunft.TISCHTIEF) / 2
    mitte = b.center[0] - weg * math.cos(b.yaw), b.center[1] - weg * math.sin(b.yaw), wahr.table_top_z - dick / 2
    return [*out, tiefe.Box(b.name, mitte, (ankunft.TISCHTIEF, b.size[1], dick), b.yaw)]


def falsch_frei(k, fremd):
    """Zellen über der Fläche, die der Arm für frei hält, obwohl sie mehr als TIEF_DRIN in etwas Fremdem liegen."""
    if k is None or not k.bilder:
        return 0
    frei = k.zustand == karte.FREI
    frei[:, :, :karte.OBEN] = False
    mitten = k.mitten()[frei.ravel()]
    return int(sum(b.contains(mitten, -TIEF_DRIN).sum() for b in fremd))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('reihe', choices=REIHEN)
    p.add_argument('von', type=int)
    p.add_argument('bis', type=int)
    p.add_argument('kamera', nargs='?', choices=['ideal'])
    p.add_argument('--prozesse', type=int, default=os.cpu_count())
    a = p.parse_args()
    with ProcessPoolExecutor(a.prozesse) as pool:
        alle = []
        for ergebnis in pool.map(fall, [(a.reihe, n, a.kamera == 'ideal') for n in range(a.von, a.bis + 1)]):
            alle.append(ergebnis)
            print(ergebnis, flush=True)
    m = [e for e in alle if e['moeglich']]
    nah = min((e['nah_mm'] for e in alle if e['nah_mm'] is not None), default=None)
    print(f'{a.reihe} {a.von} bis {a.bis}: {sum(e["griff"] for e in m)} von {len(m)} möglichen Griffen, '
          f'{np.mean([e["blicke"] for e in m]) if m else 0:.1f} Blicke im Mittel, '
          f'am engsten {nah} mm, falsch frei höchstens {max(e["falsch_frei"] for e in alle)} Zellen')


if __name__ == '__main__':
    main()
