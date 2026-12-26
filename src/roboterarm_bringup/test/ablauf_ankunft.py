#!/usr/bin/env python3
"""Ablaufprüfung Griff an gemessenen Flächen in der Simulation (D2 und D3, Stufe „gerechnet“).

Der Roboter steht vor einer Fläche, der Arm hängt. Wie hoch und wie weit weg sie ist, weiß der Arm nicht. Er fragt danach
(contracts/flaeche.md), und das Skript antwortet wie der L2 des HomeMy, mit dessen Messfehlern. Zwei Reihen:

  tische    40 Ankünfte aus der Fahrsimulation des HomeMy (ankuenfte.json), Tische von 0,72 bis 0,78 m
  flaechen  Flächen zwischen 0,55 und 0,94 m, vom Couchtisch bis zur Küchenzeile, zufällig gewürfelt. Der Roboter steht so
            weit davor, wie standplatz.py es nennt, und kommt so ungenau an wie in der ersten Reihe.
  fehler    Der Roboter misst nichts, misst im Fahren, steht schief, oder die Höhe ist 3 cm falsch: Der Arm muss stehen
            bleiben und den Grund nennen, und bis dahin darf er nichts berühren.

Der Gegenstand steht bis 9 cm neben der gemeldeten Stelle: die Kopfkamera liegt bis 7 cm daneben, der Rest ist unterwegs
falsch gezählte Strecke. Je Ankunft wird aus Ruhe alles bis zum Wegfahren geplant und geprüft: Suchblick, nachmessen,
Höhe mit der Handkamera vergleichen, näher heran, Vorgriff, zustellen, anheben, tragen, und „Tragen“, wenn der Roboter
zurückgefahren ist. Gefahren wird dabei nicht, jede Bahn beginnt am Ende der vorigen. Das Tiefenbild ist künstlich.

Gemessen wird dazu, wie nahe jede Bahn der wahren Fläche kommt und der Weg zum Suchblick dem Gegenstand, der in Wahrheit
woanders steht. In zwei Fenstern:

    ros2 launch roboterarm_bringup planung_sim.launch.py
    python3 ablauf_ankunft.py ergebnis.json --reihe flaechen

Mit --fahren fährt der Arm die Griffe wie in ablauf_serie.py, von Ruhe bis Ruhe. Dann steht die Fläche in der Physik fest,
deshalb ein Start je Ankunft. In beiden Fenstern vorher:

    export ROBOTERARM_TISCH="$(python3 ablauf_ankunft.py --reihe flaechen --wo 7)"
    ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco
    python3 ablauf_ankunft.py ergebnis.json --reihe flaechen --nur 7 --fahren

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
L2_FEHLER = 0.0044, math.radians(0.7), 0.0006       # Standardabweichung, die der L2 mitschickt: Kante, Drehung, Höhe
MITTE = -0.05               # m neben der Schulter: Dorthin bringt der Roboter den Gegenstand
WEGFAHREN = 0.68            # m von der Schulter zur Kante, erst dort geht der Arm nach „Tragen“
MINDESTENS = 0.95
LUFT_FLAECHE = 0.003        # m: So nahe darf eine Bahn der wahren Fläche kommen, der Gegenstand ausgenommen


def tische():
    """Die Ankünfte aus der Fahrsimulation, jede mit der wahren Fläche."""
    alle = json.loads((Path(__file__).resolve().parent / 'ankuenfte.json').read_text(encoding='utf-8'))['ankuenfte']
    for a in alle:
        a['wahr'] = a['kante'] / math.cos(math.radians(a['schief_deg'])), -a['schief_deg'], a['tisch']
        a['tief'] = a['steht'][0] - a['kante']
    return alle


def flaechen(anzahl=60):
    """Gewürfelte Flächen. Wie weit daneben der Roboter ankommt, meldet und misst, stammt aus den 40 Ankünften."""
    from roboterarm_planning import standplatz
    vorlagen, rng, aus = tische(), np.random.default_rng(26), []
    while len(aus) < anzahl:
        hoehe, tief = float(rng.uniform(0.55, 0.94)), float(rng.uniform(0.04, 0.25))
        soll = standplatz.bester(hoehe, tief)
        if soll is None:
            continue                                        # dorthin fährt der Roboter gar nicht erst
        v = vorlagen[int(rng.integers(len(vorlagen)))]
        kante = soll + v['kante'] - 0.28
        steht = kante + tief, MITTE + float(rng.uniform(-0.10, 0.10))
        aus.append({'nr': len(aus) + 1, 'tisch': round(hoehe, 3), 'kante': kante, 'schief_deg': v['schief_deg'], 'tief': tief,
                    'steht': [round(s, 4) for s in steht],
                    'gemeldet': [round(s + g - w, 4) for s, g, w in zip(steht, v['gemeldet'], v['steht'])],
                    'wahr': (kante / math.cos(math.radians(v['schief_deg'])), -v['schief_deg'], hoehe),
                    'gemessen': [m + n - w for m, n, w in zip(v['gemessen'], (kante, 0, hoehe), (v['kante'], 0, v['tisch']))]})
    return aus


def fehler():
    """Schlechte Messungen an drei Flächen. erwartet: was der Arm dazu sagen muss."""
    aus = []
    for vorlage in (flaechen()[i] for i in (0, 1, 2)):
        abstand, grad, hoehe = vorlage['gemessen']
        for name, gemessen, erwartet in (('misst nichts', None, 'misst keine Fläche'),
                                         ('misst im Fahren', (abstand, grad, hoehe, 0.03), 'schwankt'),
                                         ('steht schief', (abstand, 13.0, hoehe), 'Grad schief'),
                                         ('misst 3 cm zu tief', (abstand, grad, hoehe - 0.03), 'cm höher'),
                                         ('misst 3 cm zu hoch', (abstand, grad, hoehe + 0.03), 'cm tiefer')):
            aus.append(vorlage | {'nr': len(aus) + 1, 'gemessen': gemessen, 'erwartet': erwartet, 'name': name})
    return aus


def als_flaeche(werte, fehler=(0.0, 0.0, 0.0)):
    from roboterarm_planning.flaeche import Flaeche
    return Flaeche(werte[0], math.radians(werte[1]), werte[2], fehler)


class Kantensensor:
    """Meldet die Kante wie der L2 des HomeMy: fünfmal je Sekunde, mit dem Fehler der Ankunft und 1 mm Rauschen."""

    def __init__(self, node):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from roboterarm_planning.flaeche_lesen import RAHMEN, THEMA
        self.typ, self.rahmen, self.node, self.werte = PoseWithCovarianceStamped, RAHMEN, node, None
        self.pub, self.rng = node.create_publisher(PoseWithCovarianceStamped, THEMA, 5), np.random.default_rng(3)
        self.gezaehlt = 0
        node.create_timer(0.2, self.senden)

    def senden(self):
        if self.werte is None:
            return
        msg = self.typ()
        msg.header.frame_id, msg.header.stamp = self.rahmen, self.node.get_clock().now().to_msg()
        abstand, grad, hoehe, *schritt = self.werte
        self.gezaehlt += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x = abstand + float(self.rng.normal(0, 0.001)) - sum(schritt) * (self.gezaehlt % 5)       # schritt: er fährt noch
        p.z = hoehe + float(self.rng.normal(0, 0.0005))
        q.z, q.w = math.sin(math.radians(grad) / 2), math.cos(math.radians(grad) / 2)
        for i, s in zip((0, 35, 14), L2_FEHLER):
            msg.pose.covariance[i] = s * s
        self.pub.publish(msg)


class Zeuge:
    """Schreibt mit, woran es scheiterte."""

    def __init__(self):
        self.gruende = []

    def ok(self, condition, text, detail=''):
        if not condition:
            self.gruende.append(f'{text}: {detail}' if detail else text)
        return condition


def trocken(looker, planer, leser, ausgang, a, art, gier, rng):
    """Ein Griff, nur geplant und geprüft. ausgang: Szene, bevor der Arm die Fläche kennt. Gibt zurück, was herauskam."""
    from roboterarm_nachmessen import messen, tiefe
    from roboterarm_nachmessen.ablauf import FIRST_LOOK, JOINTS, SECOND_LOOK, body_of, unknown_volume
    from roboterarm_planning import flaeche, griff, griffablauf, szene
    from roboterarm_planning.pruefung import clearances, held_surface

    from ablauf_greifen import LIFT
    world, z, aus = looker.world, Zeuge(), {}
    steht, gemeldet = np.array(a['steht']), np.array(a['gemeldet'])
    wahr = als_flaeche(a['wahr']).in_szene(ausgang, reserve=0.0)
    platte = [next(b for b in wahr.obstacles if b.name == 'tisch')]         # wo die wahre Fläche gerade steht
    # Zu sehen sind nur Fläche und Boden, der Körper des Roboters kostet beim Zeichnen die meiste Zeit.
    world.fixed = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in wahr.obstacles if b.name in ('tisch', 'boden')]
    dinge = [tiefe.make_object(art, world.cfg['gegenstaende'][art], 'ziel', *steht, wahr.table_top_z, gier)]
    spec = wahr.objects[art]
    halb = (spec['durchmesser'] if 'durchmesser' in spec else math.hypot(spec['breite'], spec['tiefe'])) / 2
    ding = szene.Cylinder('ding', (*steht, wahr.table_top_z + spec['hoehe'] / 2), halb, spec['hoehe'])
    ohne_fuss = {('arm_base_link', 'tisch'), ('arm_base_link', 'ding')}

    def luft(bahn, koerper, bis):
        """Kleinster Abstand der genauen Oberfläche des Arms auf der ganzen Bahn, m, höchstens bis."""
        nur = replace(wahr, obstacles=(koerper,))
        return min((d for p, q in zip(bahn.positions, bahn.positions[1:]) for w in np.linspace(p, q, 3)
                    for d in clearances(world.geometry, nur, JOINTS, w, bis, skip=ohne_fuss).values()), default=bis)

    def merken(bahn):
        aus['flaeche_mm'] = min(aus.get('flaeche_mm', 50.0), round(luft(bahn, platte[0], 0.05) * 1000, 1))
        looker.joints = np.array(bahn.end)
        return bahn

    def fahren(ziel, name, **mehr):
        bahn, nah = looker.plan(ziel, looker.joints, **mehr)
        return merken(bahn) if z.ok(bahn.ok and nah is None, name, str(nah or bahn)) else None

    def messen_hier(stelle):
        cam = world.arm.camera(looker.joints)
        _, punkte, link6 = world.view(cam, dinge, rng)
        return messen.measure(punkte, stelle, art, world.cfg, world.gripper_filter(link6), world.scene.table_top_z)

    def ablauf():
        looker.joints = np.array(griffablauf.RUHE)
        try:
            looker.use(leser.messen(looker.spin_wall).in_szene(ausgang))
        except flaeche.Unbrauchbar as grund:
            z.ok(False, 'Fläche', str(grund))
            return
        sc, oben = world.scene, world.scene.table_top_z
        unbekannt = unknown_volume(gemeldet, oben)
        planer.add([unbekannt])
        umsicht = [unbekannt, flaeche.vorsicht(sc)]
        blick, _ = looker.view_pose([*gemeldet, oben + 0.06], FIRST_LOOK, extra=umsicht)
        if not z.ok(blick is not None, 'Suchblick'):
            return
        bahn = fahren(blick, 'Weg zum Suchblick', extra=umsicht)
        if bahn is None:
            return
        aus['luft_mm'] = round(luft(bahn, ding, 0.10) * 1000, 1)
        erste = messen_hier(gemeldet)
        aus['im_bild'] = erste.ok
        if not z.ok(erste.ok, 'im Bild der Gemini', erste.reason):
            return
        aus['hoehe_anders_mm'] = round((erste.table_z - oben) * 1000, 1)
        try:
            flaeche.kamera_stimmt(sc, erste.table_z)
        except flaeche.Unbrauchbar as grund:
            z.ok(False, 'Höhe', str(grund))
            return
        planer.remove(['unbekannt'])
        ziel = body_of(erste, art)
        planer.add([ziel])
        blick, _ = looker.view_pose([*erste.center[:2], oben + erste.height / 2], SECOND_LOOK, extra=[ziel])
        zweite = messen_hier(erste.center[:2]) if blick is not None and fahren(blick, 'näher', extra=[ziel]) else erste
        zweite = zweite if zweite.ok else erste
        aus['messung_mm'] = round(math.dist(zweite.center[:2], steht) * 1000, 2)
        planer.remove(['ziel'])
        ziel = body_of(zweite, art)
        planer.add([ziel])
        hoch = oben + griff.grip_height(zweite.height)
        am_tisch = griffablauf.traegt_am_tisch(sc)
        heben = LIFT if am_tisch else griffablauf.HOCH_HALTEN
        griffe = griff.box_candidates(zweite.center[:2], hoch, zweite.yaw, zweite.width, zweite.length, heben) \
            if art == 'schachtel' else None
        out = griffablauf.plan_grasp(planer, 'ziel', zweite.center[:2], hoch, list(looker.joints), body=ziel, lift=heben,
                                     grasps=griffe, check=looker.enough_room)
        if not z.ok(out.ok, 'Griff', f'{out.reason} {out.tries}'):
            return
        g = out.grasp
        aus['griff'] = [round(g.yaw_deg), g.pitch_deg, round(math.dist(g.position, g.pre) * 1000)]
        if fahren(out.steps[0][1].end, 'Weg zum Vorgriff', extra=[ziel]) is None:
            return
        for _, schritt in out.steps[1:]:
            merken(schritt)
        gehalten = [('arm_grasp_point', 'ziel_gehalten', held_surface(ziel, hoch - oben, pitch=math.radians(g.pitch_deg)))]
        planer.attach('ziel', body=ziel, at=out.steps[1][1].end)
        if am_tisch and fahren(griffablauf.TRAGEN_AM_TISCH, 'Tragen am Tisch', attached=gehalten) is None:
            return
        # Der Roboter fährt gerade zurück, der Arm hält still. Erst frei vor der Fläche geht es nach „Tragen“.
        looker.use(als_flaeche((WEGFAHREN, a['wahr'][1], a['wahr'][2])).in_szene(ausgang))
        platte[0] = looker.tables[0]
        fahren(griffablauf.TRAGEN, 'Tragen nach dem Zurückfahren', attached=gehalten)

    try:
        ablauf()
    finally:
        planer.remove(['ziel', 'unbekannt'])
    z.ok(aus.get('flaeche_mm', 50.0) >= LUFT_FLAECHE * 1000, 'zu nah an der wahren Fläche', f"{aus.get('flaeche_mm')} mm")
    return aus | {'gruende': z.gruende, 'bestanden': not z.gruende}


def main():
    parser = argparse.ArgumentParser(description='Griff an gemessenen Flächen (D2, D3) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--reihe', choices=['tische', 'flaechen', 'fehler'], default='tische')
    parser.add_argument('--nur', type=lambda t: [int(v) for v in t.split(',')], help='nur diese Ankünfte')
    parser.add_argument('--arten', type=lambda t: t.split(','), help='sonst je Ankunft einer von dreien, reihum')
    parser.add_argument('--wo', type=int, help='nur ROBOTERARM_TISCH für diese Ankunft ausgeben')
    parser.add_argument('--fahren', action='store_true', help='den Arm fahren und greifen lassen')
    args = parser.parse_args()
    alle = {'tische': tische, 'flaechen': flaechen, 'fehler': fehler}[args.reihe]()
    if args.wo is not None:
        a = next(a for a in alle if a['nr'] == args.wo)
        print(f"{a['kante']:.4f} {a['tisch']}")
        return 0

    import rclpy
    from ablauf_greifen import bereit_machen
    from ablauf_serie import Serie, ein_griff, im_halt

    from roboterarm_nachmessen import kuenstlich
    from roboterarm_nachmessen.ablauf import Looker
    from roboterarm_planning.flaeche_lesen import Flaechenleser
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
    planer, ausgang = Planer(c), world.scene
    looker = (Looker if args.fahren else Trocken)(c, planer, world)
    looker.spin_wall = lambda s: rclpy.spin_once(c, timeout_sec=s)
    sensor, leser = Kantensensor(c), Flaechenleser(c)
    hier = [a for a in alle if not args.nur or a['nr'] in args.nur]
    if args.fahren:
        bereit_machen(c, looker, planer)
    else:
        c.ok(planer.wait(90.0), 'MoveIt ist da')
    griffe, beginn = [], time.monotonic()
    for a in hier:
        for art in args.arten or [ARTEN[a['nr'] % 3]]:
            rng = np.random.default_rng(a['nr'])
            gier = float(rng.uniform(0, math.pi)) if art == 'schachtel' else 0.0
            daneben = math.dist(a['steht'], a['gemeldet'])
            entry = {'nr': a['nr'], 'art': art, 'hoehe': a['tisch'], 'kante': round(a['kante'], 3), 'tief': round(a['tief'], 3),
                     'gemeldet_daneben_mm': round(daneben * 1000)}
            kopf = (f"{a['nr']:2d}. {art}, Fläche {a['tisch']:.2f} m, Schulter {a['kante'] * 100:.0f} cm davor, Gegenstand "
                    f"{a['tief'] * 100:.0f} cm dahinter, gemeldet {daneben * 100:.1f} cm daneben")
            sensor.werte = a['gemessen']
            if args.fahren:
                print(kopf, flush=True)
                # In der Physik steht die Fläche gerade. Gemeldet wird sie mit denselben Fehlern, nur ohne die Drehung.
                sensor.werte = [a['kante'] + a['gemessen'][0] - a['wahr'][0], a['gemessen'][1] - a['wahr'][1], a['gemessen'][2]]
                looker.use(leser.messen(looker.spin_wall).in_szene(ausgang))
                result = ein_griff(c, looker, planer, world, art, *a['steht'], gier, np.array(a['gemeldet']), entry)
                entry['bestanden'] = result is True and not entry['gruende'] and not entry['stoesse']
                entry['im_bild'] = 'messung_mm' in entry
                if not entry['bestanden']:
                    entry['halt'] = im_halt(c, looker, entry)
                    print(f'  -> misslungen: {"; ".join(entry["gruende"] + entry["stoesse"]) or "ohne Grund"}, '
                          f'{"endet im Halt" if entry["halt"] else "ENDET NICHT IM HALT"}', flush=True)
            else:
                entry.update(trocken(looker, planer, leser, ausgang, a, art, gier, rng))
                if args.reihe == 'fehler':                      # hier ist Stehenbleiben richtig, aus dem richtigen Grund
                    kopf = f"{a['nr']:2d}. Fläche {a['tisch']:.2f} m, der Roboter {a['name']}: {'; '.join(entry['gruende'])}"
                    entry['bestanden'] = len(entry['gruende']) == 1 and a['erwartet'] in entry['gruende'][0]
                    entry['im_bild'] = True
                kopf += f", zur Fläche {entry['flaeche_mm']:.0f} mm" if 'flaeche_mm' in entry else ''
                print(f"  {'ja  ' if entry['bestanden'] else 'NEIN'} {kopf}"
                      f"{'' if entry['bestanden'] else '  -> ' + '; '.join(entry['gruende'])}", flush=True)
            griffe.append(entry)
            if args.ergebnis:
                bericht = json.dumps({'reihe': args.reihe, 'griffe': griffe}, indent=1, ensure_ascii=False)
                Path(args.ergebnis).write_text(bericht, encoding='utf-8')
    print(f'{time.monotonic() - beginn:.0f} s')
    for key, text in (('im_bild', 'der Gegenstand liegt im Bild der Gemini'), ('bestanden', 'der ganze Griff gelingt')):
        gut = sum(bool(g.get(key)) for g in griffe)
        c.ok(griffe and gut >= MINDESTENS * len(griffe), text, f'{gut} von {len(griffe)}')
    for key, text, grenze in (('luft_mm', 'auf dem Weg zum Suchblick bleibt der Arm vom Gegenstand weg', 5.0),
                              ('flaeche_mm', 'keine Bahn kommt der wahren Fläche zu nah', LUFT_FLAECHE * 1000)):
        werte = [g[key] for g in griffe if key in g]
        if werte:
            c.ok(min(werte) >= grenze, text, f'am engsten {min(werte):.0f} mm')
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
