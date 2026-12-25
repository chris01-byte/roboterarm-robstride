#!/usr/bin/env python3
"""Ablaufprüfung Griff nach der Tischanfahrt in der Simulation (D3, Stufe „gerechnet“).

Der HomeMy ist an den Tisch gefahren, der Arm hängt. ankuenfte.json sagt, was er dort vorfindet: 40 Ankünfte aus der
Fahrsimulation, mit Abstand und Drehung zur Kante, der Tischhöhe und dem Gegenstand. Dessen gemeldete Lage ist bis 9 cm
daneben: die Kopfkamera bis 7 cm, der Rest ist unterwegs falsch gezählte Strecke.

Je Ankunft wird aus Ruhe alles bis „Tragen am Tisch“ geplant und geprüft: Suchblick, nachmessen, näher heran, Vorgriff,
zustellen, anheben, tragen. Gefahren wird dabei nicht, jede Bahn beginnt am Ende der vorigen. Das Tiefenbild ist
künstlich. Der Arm kennt vor der ersten Messung nur die gemeldete Lage. Deshalb misst das Skript auch, wie nahe er auf
dem Weg zum Suchblick dem Gegenstand kommt, der in Wahrheit woanders steht.

Der Tisch gilt für die ganze Simulation, deshalb ein Start je Tischhöhe: 0.72, 0.75 und 0.78. In beiden Fenstern vorher:

    export ROBOTERARM_TISCH="$(python3 ablauf_ankunft.py --tisch 0.72)"

Dann:

    ros2 launch roboterarm_bringup planung_sim.launch.py
    python3 ablauf_ankunft.py ergebnis.json

Mit --fahren fährt der Arm die Griffe wie in ablauf_serie.py, von Ruhe bis Ruhe. Dafür diese Simulation starten:

    ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco

Verlangt sind 95 %, also 19 von 20: Der Gegenstand liegt im Bild der Gemini (D3), und der Griff gelingt.
"""
import argparse
import json
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

ARTEN = ('dose', 'becher', 'schachtel')
SEITLICH = 0.35         # m, so weit arbeitet der Arm neben der Schulter. Steht der Roboter schief, ist die Kante dort näher.
MINDESTENS = 0.95


def ankuenfte():
    return json.loads((Path(__file__).resolve().parent / 'ankuenfte.json').read_text(encoding='utf-8'))['ankuenfte']


def kante(ankunft):
    """Wo die Kante dem Arm am nächsten kommt, m vor der J1-Achse."""
    return ankunft['kante'] - SEITLICH * math.tan(math.radians(abs(ankunft['schief_deg'])))


def naechste_kante(hoehe):
    return min(kante(a) for a in ankuenfte() if a['tisch'] == hoehe)


class Zeuge:
    """Was die Ablaufskripte zum Mitschreiben brauchen, ohne Roboter: nur Fehler werden ausgegeben."""

    def __init__(self):
        self.failed, self.gruende = 0, []

    def ok(self, condition, text, detail=''):
        if not condition:
            self.failed += 1
            self.gruende.append(f'{text}: {detail}' if detail else text)
        return condition


def trocken(looker, planer, art, steht, gier, gemeldet, rng):
    """Ein Griff, nur geplant und geprüft. Gibt zurück, was dabei herauskam."""
    from roboterarm_nachmessen import messen, tiefe
    from roboterarm_nachmessen.ablauf import FIRST_LOOK, JOINTS, SECOND_LOOK, body_of, unknown_volume
    from roboterarm_planning import griff, griffablauf, szene
    from roboterarm_planning.pruefung import clearances, held_surface

    from ablauf_greifen import LIFT, RUHE, TRAGEN_AM_TISCH
    world, z, aus = looker.world, Zeuge(), {}
    sc, tisch = world.scene, world.scene.table_top_z
    dinge = [tiefe.make_object(art, world.cfg['gegenstaende'][art], 'ziel', *steht, tisch, gier)]
    # zu sehen sind nur Tisch und Boden, der Körper des Roboters kostet beim Zeichnen die meiste Zeit
    world.fixed = [tiefe.Box(b.name, b.center, b.size) for b in sc.obstacles if b.name in ('tisch', 'boden')]
    spec = sc.objects[art]
    halb = (spec['durchmesser'] if 'durchmesser' in spec else math.hypot(spec['breite'], spec['tiefe'])) / 2
    wahr = szene.Cylinder('wahr', (*steht, tisch + spec['hoehe'] / 2), halb, spec['hoehe'])
    nur = replace(sc, obstacles=(wahr,))

    def fahren(ziel, name, **mehr):
        bahn, nah = looker.plan(ziel, looker.joints, **mehr)
        if not z.ok(bahn.ok and nah is None, name, str(nah or bahn)):
            return None
        looker.joints = np.array(bahn.end)
        return bahn

    def messen_hier(stelle):
        cam = world.arm.camera(looker.joints)
        _, punkte, link6 = world.view(cam, dinge, rng)
        return messen.measure(punkte, stelle, art, world.cfg, world.gripper_filter(link6), tisch)

    def ablauf():
        looker.joints = np.array(RUHE)
        unbekannt = unknown_volume(gemeldet, tisch)
        planer.add([unbekannt])
        blick, _ = looker.view_pose([*gemeldet, tisch + 0.06], FIRST_LOOK, extra=[unbekannt])
        if not z.ok(blick is not None, 'Suchblick'):
            return
        bahn = fahren(blick, 'Weg zum Suchblick', extra=[unbekannt])
        if bahn is None:
            return
        nahe = [d for a, b in zip(bahn.positions, bahn.positions[1:]) for q in np.linspace(a, b, 3)
                for d in clearances(world.geometry, nur, JOINTS, q, 0.10).values()]
        aus['luft_mm'] = round(min(nahe, default=0.10) * 1000, 1)
        erste = messen_hier(gemeldet)
        aus['im_bild'] = erste.ok
        if not z.ok(erste.ok, 'im Bild der Gemini', erste.reason):
            return
        planer.remove(['unbekannt'])
        ziel = body_of(erste, art)
        planer.add([ziel])
        blick, _ = looker.view_pose([*erste.center[:2], tisch + erste.height / 2], SECOND_LOOK, extra=[ziel])
        zweite = messen_hier(erste.center[:2]) if blick is not None and fahren(blick, 'näher', extra=[ziel]) else erste
        zweite = zweite if zweite.ok else erste
        aus['messung_mm'] = round(math.dist(zweite.center[:2], steht) * 1000, 2)
        planer.remove(['ziel'])
        ziel = body_of(zweite, art)
        planer.add([ziel])
        hoch = tisch + griff.grip_height(zweite.height)
        griffe = griff.box_candidates(zweite.center[:2], hoch, zweite.yaw, zweite.width, zweite.length, LIFT) \
            if art == 'schachtel' else None
        out = griffablauf.plan_grasp(planer, 'ziel', zweite.center[:2], hoch, list(looker.joints), body=ziel, lift=LIFT,
                                     grasps=griffe, check=looker.enough_room)
        if not z.ok(out.ok, 'Griff', f'{out.reason} {out.tries}'):
            return
        g = out.grasp
        aus['griff'] = [round(g.yaw_deg), g.pitch_deg, round(math.dist(g.position, g.pre) * 1000)]
        if fahren(out.steps[0][1].end, 'Weg zum Vorgriff', extra=[ziel]) is None:
            return
        gehalten = [('arm_grasp_point', 'ziel_gehalten', held_surface(ziel, hoch - tisch, pitch=math.radians(g.pitch_deg)))]
        planer.attach('ziel', body=ziel, at=out.steps[1][1].end)
        looker.joints = np.array(out.end)
        fahren(TRAGEN_AM_TISCH, 'Tragen am Tisch', attached=gehalten)

    try:
        ablauf()
    finally:
        planer.remove(['ziel', 'unbekannt'])
    return aus | {'gruende': z.gruende, 'bestanden': not z.failed}


def main():
    parser = argparse.ArgumentParser(description='Griff nach der Tischanfahrt (D3) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--tisch', type=float, help='nur ROBOTERARM_TISCH für diese Tischhöhe ausgeben')
    parser.add_argument('--nur', type=lambda t: [int(v) for v in t.split(',')], help='nur diese Ankünfte')
    parser.add_argument('--fahren', action='store_true', help='den Arm fahren und greifen lassen, je Ankunft ein Gegenstand')
    args = parser.parse_args()
    if args.tisch is not None:
        print(f'{naechste_kante(args.tisch):.3f} {args.tisch}')
        return 0

    import rclpy
    from ablauf_greifen import bereit_machen
    from ablauf_serie import Serie, ein_griff, im_halt

    from roboterarm_nachmessen import kuenstlich
    from roboterarm_nachmessen.ablauf import Looker
    from roboterarm_planning.planer import Planer
    from roboterarm_robstride import netz

    class Trocken(Looker):
        """Fährt nicht: Wo der Arm steht, sagt das Skript."""

        def _on_joints(self, msg):
            pass

    netz.nur_dieser_rechner()
    rclpy.init()
    c = Serie()
    world = kuenstlich.World()
    planer, sc = Planer(c), world.scene
    looker = (Looker if args.fahren else Trocken)(c, planer, world)
    hoehe = round(sc.table_top_z - sc.floor_z, 3)
    hier = [a for a in ankuenfte() if a['tisch'] == hoehe and (not args.nur or a['nr'] in args.nur)]
    if args.fahren:
        bereit_machen(c, looker, planer)
    else:
        c.ok(planer.wait(90.0), 'MoveIt ist da')
    print(f'Tisch {hoehe:.2f} m hoch, Kante {sc.table_front_x:.3f} m vor der Schulter: {len(hier)} Ankünfte')
    c.ok(hier and sc.table_front_x <= naechste_kante(hoehe) + 0.001, 'der Tisch passt zu diesen Ankünften')
    griffe, beginn = [], time.monotonic()
    for a in hier:
        for art in ([ARTEN[a['nr'] % 3]] if args.fahren else ARTEN):
            rng = np.random.default_rng(a['nr'])
            gier = float(rng.uniform(0, math.pi)) if art == 'schachtel' else 0.0
            daneben = math.dist(a['steht'], a['gemeldet'])
            entry = {'nr': a['nr'], 'art': art, 'gemeldet_daneben_mm': round(daneben * 1000)}
            kopf = (f"Ankunft {a['nr']:2d}, {art}, {(a['steht'][0] - a['kante']) * 100:.0f} cm hinter der Kante, seitlich "
                    f"{a['steht'][1] * 100:+.0f} cm, gemeldet {daneben * 100:.1f} cm daneben")
            if args.fahren:
                print(kopf, flush=True)
                result = ein_griff(c, looker, planer, world, art, *a['steht'], gier, np.array(a['gemeldet']), entry)
                entry['bestanden'] = result is True and not entry['gruende'] and not entry['stoesse']
                entry['im_bild'] = 'messung_mm' in entry
                if not entry['bestanden']:
                    entry['halt'] = im_halt(c, looker, entry)
                    print(f'  -> misslungen: {"; ".join(entry["gruende"] + entry["stoesse"]) or "ohne Grund"}, '
                          f'{"endet im Halt" if entry["halt"] else "ENDET NICHT IM HALT"}', flush=True)
            else:
                entry.update(trocken(looker, planer, art, a['steht'], gier, np.array(a['gemeldet']), rng))
                print(f"  {'ja  ' if entry['bestanden'] else 'NEIN'} {kopf}, Luft {entry.get('luft_mm', math.nan):.0f} mm"
                      f"{'' if entry['bestanden'] else '  -> ' + '; '.join(entry['gruende'])}", flush=True)
            griffe.append(entry)
            if args.ergebnis:
                Path(args.ergebnis).write_text(json.dumps({'tisch': hoehe, 'kante': sc.table_front_x, 'griffe': griffe},
                                                          indent=1, ensure_ascii=False), encoding='utf-8')
    print(f'{time.monotonic() - beginn:.0f} s')
    for key, text in (('im_bild', 'der Gegenstand liegt im Bild der Gemini'), ('bestanden', 'der ganze Griff gelingt')):
        gut = sum(bool(g.get(key)) for g in griffe)
        c.ok(gut >= MINDESTENS * len(griffe), text, f'{gut} von {len(griffe)}')
    luft = [g['luft_mm'] for g in griffe if 'luft_mm' in g]
    if luft:
        c.ok(min(luft) >= 5.0, 'auf dem Weg zum Suchblick kommt der Arm dem Gegenstand nicht zu nahe',
             f'am engsten {min(luft):.0f} mm, {sum(v < 5.0 for v in luft)} von {len(luft)} unter 5 mm')
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
