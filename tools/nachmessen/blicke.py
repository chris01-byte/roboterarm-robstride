#!/usr/bin/env python3
"""Sucht den Vorrat an Haltungen zum Umsehen und schreibt config/blicke.txt.

    python3 tools/nachmessen/blicke.py [--proben 6000000]

Der Raum vor der Schulter, in dem die Kamera stehen kann, ist in Fächer von 10 cm geteilt, die Blickrichtung in Fächer von
20° abwärts und 30° zur Seite. Aus Millionen zufälliger Gelenkwinkel bleiben je Fach die Haltungen, bei denen der Arm am
wenigsten über die Kamera hinausragt: Beim ersten Blick muss er ganz vor der Kante bleiben. Sieht die Kamera dabei den eigenen
Arm, zählt die Haltung nicht, sonst hielte sie ihn für ein Hindernis. Weder Fläche noch Roboter kommen hier vor, das prüft
umsehen.py erst am Roboter. Dauert auf vier Kernen etwa fünf Minuten.
"""
import argparse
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

VON, BIS, SCHRITT = np.array([-0.05, -0.50, -0.45]), np.array([0.65, 0.30, 0.45]), 0.10     # Ort der Kamera, m
AB, AB_SCHRITT = (15.0, 75.0), 20.0                 # Grad unter der Waagrechten
SEITE, SEITE_SCHRITT = (-60.0, 90.0), 30.0          # Grad gegen geradeaus, positiv zur Robotermitte
RESERVE = np.radians(4.0)                           # m Abstand zu den Gelenkgrenzen
# So viele je Fach, und so verschieden müssen sie sein. Mit 2 und 40° fand sich in 1 von 38 Schrankfächern kein Blick, der zwischen
# den Nachbarn hindurch und unter dem oberen Boden bis zum Gegenstand reichte (27.12.2026).
JE_FACH, ANDERS = 5, np.radians(30.0)
ZIEL = SRC / 'roboterarm_nachmessen' / 'config' / 'blicke.txt'


def proben(auftrag):
    """Je Fach die besten Haltungen aus zufälligen Winkeln: (Fach, Überstand, Winkel)."""
    from roboterarm_nachmessen import kuenstlich, umsehen
    zufall, anzahl = auftrag
    world = kuenstlich.World()
    arm = world.arm
    q = np.random.default_rng(zufall).uniform(arm.lower + RESERVE, arm.upper - RESERVE, (anzahl, 6))
    lagen = arm.links(q)[-1]
    kamera = lagen @ arm.camera_nominal
    ort, blick = kamera[:, :3, 3], kamera[:, :3, 2]
    ab, seite = np.degrees(np.arcsin(-blick[:, 2])), np.degrees(np.arctan2(blick[:, 1], blick[:, 0]))
    gut = np.all((ort >= VON) & (ort < BIS), axis=1) & (ab >= AB[0]) & (ab < AB[1]) & (seite >= SEITE[0]) & (seite < SEITE[1])
    q, ort, ab, seite = q[gut], ort[gut], ab[gut], seite[gut]
    fach = np.column_stack([np.floor((ort - VON) / SCHRITT), (ab - AB[0]) // AB_SCHRITT, (seite - SEITE[0]) // SEITE_SCHRITT]).astype(int)
    fern = ~umsehen.sieht_sich_selbst(world, q)
    fach, q, ort = fach[fern], q[fern], ort[fern]
    vorn = umsehen.punkte(arm, q)[..., 0].max(axis=1) - ort[:, 0]       # so weit ragt der Arm über die Kamera hinaus
    return beste(fach, vorn, q, 12)


def beste(fach, vorn, q, je_fach):
    """Je Fach höchstens so viele, die am wenigsten überstehen und sich deutlich unterscheiden."""
    out = []
    reihe = np.lexsort((vorn, *fach.T))
    gewaehlt, zuletzt = [], None
    for i in reihe:
        hier = tuple(fach[i])
        if hier != zuletzt:
            gewaehlt, zuletzt = [], hier
        if len(gewaehlt) < je_fach and all(np.abs(q[i] - g).max() > ANDERS for g in gewaehlt):
            gewaehlt.append(q[i])
            out.append((hier, float(vorn[i]), q[i]))
    return out


def main():
    parser = argparse.ArgumentParser(description='Vorrat an Haltungen zum Umsehen')
    parser.add_argument('--proben', type=int, default=6_000_000)
    parser.add_argument('--ziel', type=Path, default=ZIEL)
    args = parser.parse_args()
    from roboterarm_kalibrierung.lagen import SELF_PAIRS
    from roboterarm_nachmessen import blick, kuenstlich
    beginn, je = time.monotonic(), 50_000
    alle = []
    with ProcessPoolExecutor(min(4, os.cpu_count() or 1)) as pool:
        for teil in pool.map(proben, [(n, je) for n in range(args.proben // je)]):
            alle += teil
    print(f'{len(alle)} Haltungen aus {args.proben} Proben, {time.monotonic() - beginn:.0f} s', flush=True)
    geometrie = kuenstlich.World().geometry
    frei = [h for h in alle if h[1] < 0.35]
    fach, vorn, q = np.array([h[0] for h in frei]), np.array([h[1] for h in frei]), np.array([h[2] for h in frei])
    zeilen = []
    for hier, _, winkel in beste(fach, vorn, q, 2 * JE_FACH):
        ganz = np.round(np.degrees(winkel))
        if geometrie.self_contact(dict(zip(blick.JOINTS, np.radians(ganz))), SELF_PAIRS) is None:
            zeilen.append((hier, [int(v) for v in ganz]))
    je_fach, ausgabe = {}, []
    for hier, ganz in zeilen:
        je_fach[hier] = je_fach.get(hier, 0) + 1
        if je_fach[hier] <= JE_FACH:
            ausgabe.append(ganz)
    kopf = ('# Haltungen zum Umsehen mit der Handkamera, Gelenkwinkel J1 bis J6 in Grad.\n'
            '# Geschrieben von tools/nachmessen/blicke.py, nicht von Hand ändern.\n')
    args.ziel.write_text(kopf + ''.join(' '.join(map(str, z)) + '\n' for z in ausgabe), encoding='utf-8')
    print(f'{len(ausgabe)} Haltungen in {len(je_fach)} Fächern, {time.monotonic() - beginn:.0f} s, {args.ziel}')


if __name__ == '__main__':
    main()
