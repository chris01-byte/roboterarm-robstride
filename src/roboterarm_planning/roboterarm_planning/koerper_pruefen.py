"""Ein Körpermodell gegen den Arm prüfen (contracts/koerpermodell.md). Ohne ROS.

    python3 -m roboterarm_planning.koerper_pruefen <koerpermodell.yaml> [--arm rechts] [--hub 0] [--json bericht.json]

Prüft das Format und den kleinsten Abstand zwischen Arm und Körper in:
  feste Haltungen   aus der SRDF
  Kalibrierlagen    aus roboterarm_kalibrierung/config/lagen_wand.yaml
  Arbeit am Tisch   Suchblicke, nähere Blicke, Griffe und Vorgriffe vor einer Dose auf dem Tisch der Prüfszene

Jede Haltung zählt zweimal:
  Oberfläche        die Netze der Glieder, genau, der Greifer halb offen wie im Armmodell und ganz offen
  Umriss            die Kollisionskörper des URDF, mit denen MoveIt plant: der Greifer ganz offen, bis 7 cm je Seite.
                    Berührt der Umriss, plant MoveIt weder hin noch weg.

Eine Berührung ist ein Fehler (Rückgabe 1). Bei der Arbeit am Tisch gilt das nur für die Oberfläche: Griffe, deren
Umriss anstößt, lässt MoveIt aus, der Bericht zählt sie. Unter 3 cm gibt es einen Hinweis, außer in der Ruhe: Dort
hängt der Arm mit Absicht nah am Körper. arm_base_link zählt nicht, er ist am Körper befestigt.
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

from . import koerper, szene

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
NAH = 0.03
TISCH = 'Arbeit am Tisch'
RASTER = 0.003          # Punktabstand auf den Kollisionskörpern: der Umriss ist auf 2 mm genau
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


def flaeche(kind, dim, n=RASTER):
    """Punkte auf der Oberfläche eines Kollisionskörpers im Raster n: Quader (Kanten) oder Zylinder (Radius, Länge)."""
    def raster(half):
        return np.append(np.arange(-half, half, n), half)
    if kind == 'box':
        out = []
        for k in range(3):
            i, j = (m for m in range(3) if m != k)
            a, b = np.meshgrid(raster(dim[i] / 2), raster(dim[j] / 2), indexing='ij')
            for side in (-1, 1):
                p = np.zeros((a.size, 3))
                p[:, i], p[:, j], p[:, k] = a.ravel(), b.ravel(), side * dim[k] / 2
                out.append(p)
        return np.vstack(out)
    if kind != 'cylinder':
        raise ValueError(f'unbekannter Kollisionskörper {kind}')
    radius, length = dim[0], dim[1]
    phi = np.linspace(0.0, 2 * math.pi, max(12, math.ceil(2 * math.pi * radius / n)), endpoint=False)
    ring = np.column_stack([np.cos(phi), np.sin(phi)])
    z = raster(length / 2)
    r = np.append(np.arange(0.0, radius, n), radius)
    side = np.column_stack([np.repeat(ring * radius, len(z), axis=0), np.tile(z, len(phi))])
    disc = np.vstack([ring * q for q in r])
    return np.vstack([side] + [np.column_stack([disc, np.full(len(disc), s * length / 2)]) for s in (-1, 1)])


def fuellung(kind, dim, n):
    """Punkte im Inneren eines Kollisionskörpers im Raster n."""
    halb = np.array([dim[0], dim[0], dim[1] / 2] if kind == 'cylinder' else np.asarray(dim) / 2)
    achsen = [np.arange(-h, h, n) + (2 * h % n or n) / 2 for h in halb]
    p = np.stack(np.meshgrid(*achsen, indexing='ij'), axis=-1).reshape(-1, 3)
    return p[np.hypot(p[:, 0], p[:, 1]) <= dim[0]] if kind == 'cylinder' else p


def umriss(geometry, innen=None):
    """Punkte auf den Kollisionskörpern je Glied, im Rahmen des Glieds. innen: auch darin, in diesem Raster, m.

    Gegen etwas Kleines reicht die Oberfläche nicht: Es kann ganz im Inneren liegen.
    """
    return {link: np.vstack([p @ r.T + t for r, t, (kind, dim) in bodies for p in
                             [flaeche(kind, np.atleast_1d(dim))] + ([fuellung(kind, np.atleast_1d(dim), innen)] if innen else [])])
            for link, bodies in geometry.bodies.items() if bodies}


_WELT = None            # je Prozess eine Prüfwelt für die Arbeit am Tisch


def _welt_bauen(hub):
    global _WELT
    from roboterarm_nachmessen import kuenstlich
    _WELT = kuenstlich.World(hub=hub)


def arbeit_am_tisch(hub):
    """Suchblicke, nähere Blicke, Griffe und Vorgriffe vor einer Dose an Stellen auf dem Tisch, auf mehreren Kernen."""
    stellen = [(hx, hy) for hx in np.arange(0.06, 0.27, 0.05) for hy in np.arange(-0.22, 0.13, 0.05)]
    out = {}
    with ProcessPoolExecutor(min(8, os.cpu_count() or 1), initializer=_welt_bauen, initargs=(hub,)) as pool:
        for haltungen in pool.map(_tischstelle, stellen):
            out.update(haltungen)
    return out


def _tischstelle(stelle):
    """Haltungen für eine Stelle: hx hinter der Tischkante, hy zur Seite."""
    from roboterarm_nachmessen import blick
    from roboterarm_planning import griff
    hx, hy = stelle
    world = _WELT
    sc = world.scene
    seeds = [np.radians(s) for s in blick.SEEDS_DEG]
    out = {}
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


def _umkugel(punkte):
    """Je Glied Mitte und Radius einer Kugel um seine Punkte, im Rahmen des Glieds."""
    out = {}
    for link, pts in punkte.items():
        mitte = (pts.min(axis=0) + pts.max(axis=0)) / 2
        out[link] = (mitte, float(np.linalg.norm(pts - mitte, axis=1).max()))
    return out


def naechster(geometry, punkte, boxen, q, kugeln=None):
    """(Abstand, Glied, Körperteil) für die Haltung q. punkte: je Glied Punkte in seinem Rahmen.

    Zuerst die Paare, deren Umkugeln am nächsten liegen; ein Paar, das nach der Umkugel nicht näher sein
    kann als das bisher nächste, rechnet nicht mehr.
    """
    kugeln = kugeln or _umkugel(punkte)
    poses = geometry.poses(dict(zip(JOINTS, q)))
    paare = []
    for link in punkte:
        if link.endswith('base_link'):
            continue
        r, t = poses[link]
        mitte, radius = kugeln[link]
        c = r @ mitte + t
        for name, lo, hi in boxen:
            paare.append((abstand(c[None], lo, hi) - radius, link, name, lo, hi))
    best, welt = (math.inf, '', ''), {}
    for unten, link, name, lo, hi in sorted(paare, key=lambda x: x[0]):
        if unten >= best[0]:
            break
        if link not in welt:
            r, t = poses[link]
            welt[link] = punkte[link] @ r.T + t
        d = abstand(welt[link], lo, hi)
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


def ecke_im_umriss(geometry, boxen, q):
    """(Glied, Körperteil), wenn eine Ecke eines Quaders in einem Kollisionskörper steckt, sonst None.

    Ein Teil, das ganz in der Hand verschwindet, berührt keinen Punkt ihrer Oberfläche.
    """
    poses = geometry.poses(dict(zip(JOINTS, q)))
    for name, lo, hi in boxen:
        ecken = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        for link, teile in geometry.bodies.items():
            if link.endswith('base_link'):
                continue
            r, t = poses[link]
            lokal = (ecken - t) @ r
            for rb, tb, (kind, dim) in teile:
                p = (lokal - tb) @ rb
                if kind == 'box':
                    drin = np.all(np.abs(p) <= np.array(dim) / 2, axis=1)
                else:
                    drin = (np.hypot(p[:, 0], p[:, 1]) <= dim[0]) & (np.abs(p[:, 2]) <= dim[1] / 2)
                if drin.any():
                    return link, name
    return None


def koerper_boxen(scene):
    """Die Quader des Körpers in der Szene: (Name, untere Ecke, obere Ecke) im Armrahmen."""
    return [(b.name, np.array(b.center) - np.array(b.size) / 2, np.array(b.center) + np.array(b.size) / 2)
            for b in scene.obstacles if b.name.startswith('koerper_')]


def _pruefen(pfad, modell, arm, hub, arbeit):
    from roboterarm_nachmessen import kuenstlich
    world = kuenstlich.World(hub=hub)
    boxen = koerper_boxen(szene.load(koerper=pfad, arm=arm, hub=hub))
    gruppen = {'feste Haltungen': feste_haltungen(), 'Kalibrierlagen': kalibrierlagen()}
    if arbeit:
        gruppen[TISCH] = arbeit_am_tisch(hub)
    netz, um = world.geometry.points, umriss(world.geometry)
    kugeln_netz, kugeln_um = _umkugel(netz), _umkugel(um)
    bericht = {'datei': str(pfad), 'roboter': modell.roboter, 'arm': arm, 'hub': hub, 'gruppen': {},
               'fehler': [], 'hinweise': []}
    for gruppe, haltungen in gruppen.items():
        zeilen = {}
        for name, q in haltungen.items():
            genau = naechster(world.geometry, netz, boxen, q, kugeln_netz)
            offen = naechster(world.geometry, um, boxen, q, kugeln_um)
            drin = ecke_im_umriss(world.geometry, boxen, q) if offen[0] > 0.0 else None
            if drin:
                offen = (0.0, *drin)
            zeilen[name] = {'abstand_mm': round(genau[0] * 1000, 1), 'glied': genau[1], 'teil': genau[2],
                            'umriss_mm': round(offen[0] * 1000, 1), 'umriss_glied': offen[1], 'umriss_teil': offen[2],
                            'gelenke_deg': [round(math.degrees(v), 1) for v in q]}
            if genau[0] <= 0.0:
                bericht['fehler'].append(f'{gruppe}, {name}: {genau[1]} berührt {genau[2]}')
            elif offen[0] <= 0.0 and gruppe != TISCH:
                bericht['fehler'].append(f'{gruppe}, {name}: Umriss von {offen[1]} berührt {offen[2]}, '
                                         'mit offenem Greifer, so plant MoveIt nicht')
            elif genau[0] < NAH and name != 'ruhe':
                bericht['hinweise'].append(f'{gruppe}, {name}: {genau[1]} {genau[0] * 1000:.0f} mm vor {genau[2]}')
        bericht['gruppen'][gruppe] = zeilen
    return bericht


def zusammenfassung(bericht):
    lines = [f"Körpermodell {bericht['roboter']} ({bericht['datei']}), Arm {bericht['arm']}, Hub {bericht['hub']} m"]
    for gruppe, zeilen in bericht['gruppen'].items():
        if not zeilen:
            lines.append(f'  {gruppe}: keine')
            continue
        name, z = min(zeilen.items(), key=lambda kv: kv[1]['abstand_mm'])
        lines.append(f"  {gruppe}: {len(zeilen)}, Oberfläche mindestens {z['abstand_mm']:.0f} mm "
                     f"({name}: {z['glied']} vor {z['teil']})")
        frei = {n: v for n, v in zeilen.items() if v['umriss_mm'] > 0.0}
        if frei:
            name, z = min(frei.items(), key=lambda kv: kv[1]['umriss_mm'])
            lines.append(f"    Umriss wie MoveIt, Greifer offen: mindestens {z['umriss_mm']:.0f} mm "
                         f"({name}: {z['umriss_glied']} vor {z['umriss_teil']})")
        if gruppe == TISCH and len(frei) < len(zeilen):
            lines.append(f'    {len(zeilen) - len(frei)} davon lässt MoveIt aus, dort stößt der Umriss an')
    lines += [f'  FEHLER {f}' for f in bericht['fehler']] + [f'  Hinweis {h}' for h in bericht['hinweise']]
    n = len(bericht['fehler'])
    lines.append('Ergebnis: ' + ('in Ordnung' if not n else '1 Berührung' if n == 1 else f'{n} Berührungen'))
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
