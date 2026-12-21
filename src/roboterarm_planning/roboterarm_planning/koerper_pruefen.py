"""Ein Körpermodell gegen den Arm prüfen (contracts/koerpermodell.md). Ohne ROS.

    python3 -m roboterarm_planning.koerper_pruefen <koerpermodell.yaml> [--arm rechts] [--hub 0] [--json bericht.json]

Prüft das Format und den kleinsten Abstand zwischen der Oberfläche des Arms und dem Körper in:
  feste Haltungen   aus der SRDF
  Kalibrierlagen    aus roboterarm_kalibrierung/config/lagen_wand.yaml
  Arbeit am Tisch   Suchblicke, nähere Blicke, Griffe und Vorgriffe vor einer Dose auf dem Tisch der Prüfszene

Eine Berührung ist ein Fehler (Rückgabe 1). Unter 3 cm gibt es einen Hinweis, außer in der Ruhe: Dort hängt der
Arm mit Absicht nah am Körper. arm_base_link zählt nicht, er ist am Körper befestigt.
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

from . import koerper, szene

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
NAH = 0.03
SRC = Path(__file__).resolve().parents[2]       # src/ im Quellbaum


def _share(package):
    local = SRC / package
    if local.exists():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))


def feste_haltungen():
    root = ET.parse(_share('roboterarm_moveit_config') / 'config' / 'roboterarm.srdf').getroot()
    out = {}
    for state in root.findall('group_state'):
        values = {j.get('name'): float(j.get('value')) for j in state.findall('joint')}
        out[state.get('name')] = [values[n] for n in JOINTS]
    return out


def kalibrierlagen():
    raw = yaml.safe_load((_share('roboterarm_kalibrierung') / 'config' / 'lagen_wand.yaml').read_text(encoding='utf-8'))
    return {f'lage_{i + 1}': [math.radians(v) for v in lage['gelenke_deg']] for i, lage in enumerate(raw['lagen'])}


def arbeit_am_tisch(world):
    """Suchblicke, nähere Blicke, Griffe und Vorgriffe vor einer Dose an Stellen auf dem Tisch."""
    from roboterarm_nachmessen import blick
    from roboterarm_planning import griff
    sc = world.scene
    seeds = [np.radians(s) for s in blick.SEEDS_DEG]
    out = {}
    for hx in np.arange(0.06, 0.27, 0.05):
        for hy in np.arange(-0.22, 0.13, 0.05):
            x, y = sc.table_front_x + hx, hy
            where = f'{hx * 100:.0f}/{hy * 100:+.0f} cm'
            q, _ = blick.find_view(world, [x, y, sc.table_top_z + 0.06], blick.FIRST_LOOK,
                                   extra=[blick.unknown_volume((x, y), sc.table_top_z)])
            if q is not None:
                out[f'suchblick {where}'] = list(q)
                q2, _ = blick.find_view(world, [x, y, sc.table_top_z + 0.05], blick.SECOND_LOOK, start=q)
                if q2 is not None:
                    out[f'naeher {where}'] = list(q2)
            for g in griff.candidates((x, y), sc.table_top_z + 0.0575)[:7]:
                for target, tag in ((g.position, 'griff'), (g.pre, 'vorgriff')):
                    t = np.eye(4)
                    t[:3, :3] = g.rotation
                    t[:3, 3] = target
                    qq = world.arm.ik(t, 'grasp', seeds)
                    if qq is not None:
                        out[f'{tag} {where} {g.yaw_deg:+d}/{g.pitch_deg}'] = list(qq)
    return out


def abstand(punkte, lo, hi):
    """Kleinster Abstand der Punkte zum Quader; negativ, wenn ein Punkt darin liegt."""
    aussen = np.linalg.norm(np.maximum(np.maximum(lo - punkte, punkte - hi), 0.0), axis=1)
    innen = np.minimum(punkte - lo, hi - punkte).min(axis=1)
    d = np.where(np.all((punkte >= lo) & (punkte <= hi), axis=1), -innen, aussen)
    return float(d.min())


def naechster(geometry, koerper_boxen, q):
    """(Abstand, Glied, Körperteil) für die Haltung q."""
    best = (math.inf, '', '')
    for link, pts in geometry.world_points(dict(zip(JOINTS, q))).items():
        if link.endswith('base_link'):
            continue
        for name, lo, hi in koerper_boxen:
            d = abstand(pts, lo, hi)
            if d < best[0]:
                best = (d, link, name)
    return best


def pruefen(pfad, arm='rechts', hub=0.0, arbeit=True):
    """Bericht als dict: je Gruppe die Haltungen mit Abstand, dazu Fehler und Hinweise."""
    modell = koerper.load(pfad)                     # prüft das Format, wirft bei Fehlern
    vorher = os.environ.get(szene.KOERPER_ENV)
    os.environ[szene.KOERPER_ENV] = str(Path(pfad).resolve())    # auch Suchblicke und Griffe sehen diesen Körper
    try:
        return _pruefen(pfad, modell, arm, hub, arbeit)
    finally:
        if vorher is None:
            os.environ.pop(szene.KOERPER_ENV, None)
        else:
            os.environ[szene.KOERPER_ENV] = vorher


def _pruefen(pfad, modell, arm, hub, arbeit):
    from roboterarm_nachmessen import kuenstlich
    world = kuenstlich.World(hub=hub)
    scene = szene.load(koerper=pfad, arm=arm, hub=hub)
    boxen = []
    for body in scene.obstacles:
        if body.name.startswith('koerper_'):
            half = np.array(body.size) / 2
            boxen.append((body.name, np.array(body.center) - half, np.array(body.center) + half))
    gruppen = {'feste Haltungen': feste_haltungen(), 'Kalibrierlagen': kalibrierlagen()}
    if arbeit:
        gruppen['Arbeit am Tisch'] = arbeit_am_tisch(world)
    bericht = {'datei': str(pfad), 'roboter': modell.roboter, 'arm': arm, 'hub': hub, 'gruppen': {},
               'fehler': [], 'hinweise': []}
    for gruppe, haltungen in gruppen.items():
        zeilen = {}
        for name, q in haltungen.items():
            d, link, teil = naechster(world.geometry, boxen, q)
            zeilen[name] = {'abstand_mm': round(d * 1000, 1), 'glied': link, 'teil': teil,
                            'gelenke_deg': [round(math.degrees(v), 1) for v in q]}
            if d <= 0.0:
                bericht['fehler'].append(f'{gruppe}, {name}: {link} berührt {teil}')
            elif d < NAH and name != 'ruhe':
                bericht['hinweise'].append(f'{gruppe}, {name}: {link} {d * 1000:.0f} mm vor {teil}')
        bericht['gruppen'][gruppe] = zeilen
    return bericht


def zusammenfassung(bericht):
    lines = [f"Körpermodell {bericht['roboter']} ({bericht['datei']}), Arm {bericht['arm']}, Hub {bericht['hub']} m"]
    for gruppe, zeilen in bericht['gruppen'].items():
        if not zeilen:
            lines.append(f'  {gruppe}: keine')
            continue
        name, z = min(zeilen.items(), key=lambda kv: kv[1]['abstand_mm'])
        lines.append(f"  {gruppe}: {len(zeilen)}, kleinster Abstand {z['abstand_mm']:.0f} mm "
                     f"({name}: {z['glied']} vor {z['teil']})")
    lines += [f'  FEHLER {f}' for f in bericht['fehler']] + [f'  Hinweis {h}' for h in bericht['hinweise']]
    lines.append('Ergebnis: ' + ('in Ordnung' if not bericht['fehler'] else f"{len(bericht['fehler'])} Berührungen"))
    return '\n'.join(lines)


def _quellen():
    """Im Quellbaum ohne ROS-Arbeitsbereich: die Nachbarpakete importierbar machen."""
    for package in ('roboterarm_kalibrierung', 'roboterarm_nachmessen', 'roboterarm_description'):
        path = SRC / package
        if path.exists() and str(path) not in sys.path:
            sys.path.insert(0, str(path))


def main(argv=None):
    _quellen()
    ap = argparse.ArgumentParser(description='Körpermodell gegen den Arm prüfen')
    ap.add_argument('datei')
    ap.add_argument('--arm', default='rechts')
    ap.add_argument('--hub', type=float, default=0.0)
    ap.add_argument('--ohne-arbeit', action='store_true', help='ohne Suchblicke und Griffe am Tisch, schneller')
    ap.add_argument('--json', help='Bericht als JSON hierhin')
    args = ap.parse_args(argv)
    try:
        bericht = pruefen(args.datei, args.arm, args.hub, not args.ohne_arbeit)
    except (ValueError, FileNotFoundError) as e:
        print(f'FEHLER {e}')
        return 2
    print(zusammenfassung(bericht))
    if args.json:
        Path(args.json).write_text(json.dumps(bericht, indent=1, ensure_ascii=False), encoding='utf-8')
    return 1 if bericht['fehler'] else 0


if __name__ == '__main__':
    sys.exit(main())
