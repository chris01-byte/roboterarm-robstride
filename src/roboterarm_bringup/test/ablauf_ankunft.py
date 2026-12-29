#!/usr/bin/env python3
"""Ablaufprüfung Griff an gemessenen Flächen in der Simulation (D2 und D3, Stufe „gerechnet“).

Der Roboter steht vor einer Fläche, der Arm hängt. Wie hoch und wie weit weg sie ist, weiß der Arm nicht. Er fragt danach
(contracts/flaeche.md), und das Skript antwortet wie der L2 des HomeMy, mit dessen Messfehlern. Die Reihen:

  tische    40 Ankünfte aus der Fahrsimulation des HomeMy (ankuenfte.json), Tische von 0,72 bis 0,78 m
  flaechen  Flächen zwischen 0,55 und 0,94 m, vom Couchtisch bis zur Küchenzeile, zufällig gewürfelt. Der Roboter steht so
            weit davor, wie standplatz.py es nennt, und kommt so ungenau an wie in der ersten Reihe.
  voll      Dieselben Flächen, aber es stehen fremde Dinge darauf und darum: Vasen, Flaschen, Teller, Pakete, eine Rückwand,
            Hängeschränke, ein Hochschrank daneben (umgebung.py). Davon sagt dem Arm niemand etwas, er muss es selbst sehen.
            Der Gegenstand ist hier auf 1,5 cm gemeldet, denn welcher von mehreren gemeint ist, klärt erst D4.
  fach      Schrankfächer und Regale, der Boden zwischen 0,55 und 1,05 m, 33 bis 80 cm breit, 26 bis 42 cm hoch, 28 bis 38 cm
            tief, darin bis zu drei andere Dinge (D2b). Auch davon weiß der Arm nichts, und der Roboter steht wie vor einem Tisch.
  neben     Neben dem Arm steht etwas vor der Kante, das der Roboter gemessen hat (D2c): an 24 Fächern die offene Tür, an 20
            Flächen eine Wand oder ein Kühlschrank.
  fronten   Unter der Kante und daneben ist geschlossen (D2d): 40 Fächer zwischen Türen und Schubladen, neben jedem zweiten
            steht seine eigene Tür offen, und 20 Arbeitsplatten über Schubladen, über mancher Kante ragt ein Pfannenstiel. Die
            Griffe stehen bis 9 cm vor. Auch davon sagt dem Arm niemand etwas.
  runde     Runde Tische (D2e), 60 bis 150 cm groß, an den meisten hohen Stühle. Gemeldet wird die Gerade, die den Tisch vorn
            berührt. Der Roboter kommt bis 25 oder 40 Grad neben der Richtung zur Tischmitte an. Von Rundung und Stühlen weiß der
            Arm nichts.
  fehler    Der Roboter misst nichts, misst im Fahren, steht schief, sagt nicht, wie viel Platz neben ihm ist, oder die Höhe
            ist 3 cm falsch: Der Arm muss stehen bleiben und den Grund nennen, und bis dahin darf er nichts berühren.

Der Gegenstand steht bis 9 cm neben der gemeldeten Stelle: die Kopfkamera liegt bis 7 cm daneben, der Rest ist unterwegs
falsch gezählte Strecke. Je Ankunft wird aus Ruhe alles bis zum Wegfahren geplant und geprüft: umsehen und nachmessen, Höhe
mit der Handkamera vergleichen, Vorgriff, zustellen, anheben, tragen, und „Tragen“, wenn der Roboter zurückgefahren ist.
Gefahren wird dabei nicht, jede Bahn beginnt am Ende der vorigen. Das Tiefenbild ist künstlich.

Gemessen wird dazu, wie nahe jede Bahn dem kommt, was in Wahrheit dort steht: der Fläche, dem Gegenstand und allem Fremden.
In zwei Fenstern:

    ros2 launch roboterarm_bringup planung_sim.launch.py
    python3 ablauf_ankunft.py ergebnis.json --reihe flaechen

Mit --fahren fährt der Arm die Griffe wie in ablauf_serie.py, von Ruhe bis Ruhe. Dann stehen Fläche und Fremdes in der Physik
fest, deshalb ein Start je Ankunft. In beiden Fenstern vorher:

    eval "$(python3 ablauf_ankunft.py --reihe flaechen --wo 7)"
    ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco
    python3 ablauf_ankunft.py ergebnis.json --reihe flaechen --nur 7 --fahren

Verlangt sind 95 %, also 19 von 20: Der Gegenstand liegt im Bild der Gemini (D3), und der Griff gelingt. In der Reihe voll
gibt es oft gar keinen Griff, ohne etwas anderes zu berühren. Dort muss der Arm 80 % der Griffe finden, die es gäbe, wenn er
alles wüsste, und in jeder Umgebung von allem wegbleiben.
"""
import argparse
import json
import math
import os
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

ARTEN = ('dose', 'becher', 'schachtel')
L2_FEHLER = 0.0044, math.radians(0.7), 0.0006       # Standardabweichung, die der L2 mitschickt: Kante, Drehung, Höhe
MITTE = -0.05               # m neben der Schulter: Dorthin bringt der Roboter den Gegenstand
# m von der Mitte des Roboters zur Kante, dort geht der Arm nach „Tragen“: So weit fährt er zurück, und so weit, wenn hinter
# ihm kein Platz ist. Dabei kommt er um bis zu WANDERT zur Seite ab (HomeMy, contracts/ros/table-approach.md, Regel 5).
HINTEN = float(os.environ.get('ROBOTERARM_HINTEN', 0.50))       # m: So weit hinter die Schulter soll der Roboter gesehen haben
WEGFAHREN, WANDERT = (0.68, 0.60), 0.005
MINDESTENS, MINDESTENS_VOLL = 0.95, 0.80
LUFT_FLAECHE = 0.003        # m: So nahe darf eine Bahn der wahren Fläche kommen, der Gegenstand ausgenommen
TISCHTIEF = 0.60                # m, so tief ist die Platte in Wahrheit, frei stehend
PLATTE = 0.025                  # m, so dick ist ein Tisch oder ein Regalboden, darunter ist nichts. Sonst ist unter der Kante alles zu
LUFT_FREMD = 0.005          # m: und so nahe allem anderen


def tische():
    """Die Ankünfte aus der Fahrsimulation, jede mit der wahren Fläche."""
    alle = json.loads((Path(__file__).resolve().parent / 'ankuenfte.json').read_text(encoding='utf-8'))['ankuenfte']
    for a in alle:
        a['platte'] = PLATTE
        a['wahr'] = a['kante'] / math.cos(math.radians(a['schief_deg'])), -a['schief_deg'], a['tisch']
        a['tief'] = a['steht'][0] - a['kante']
    return alle


def flaechen(anzahl=60, hoehen=(0.55, 0.94), tiefen=(0.04, 0.25), zufall=26):
    """Gewürfelte Flächen. Wie weit daneben der Roboter ankommt, meldet und misst, stammt aus den 40 Ankünften."""
    from roboterarm_planning import standplatz
    vorlagen, rng, aus = tische(), np.random.default_rng(zufall), []
    while len(aus) < anzahl:
        hoehe, tief = float(rng.uniform(*hoehen)), float(rng.uniform(*tiefen))
        soll = standplatz.bester(hoehe, tief)
        if soll is None:
            continue                                        # dorthin fährt der Roboter gar nicht erst
        v = vorlagen[int(rng.integers(len(vorlagen)))]
        kante = soll + v['kante'] - 0.28
        steht = kante + tief, MITTE + float(rng.uniform(-0.10, 0.10))
        aus.append({'nr': len(aus) + 1, 'tisch': round(hoehe, 3), 'kante': kante, 'platte': PLATTE if hoehe < 0.80 and len(aus) % 2 else None, 'schief_deg': v['schief_deg'], 'tief': tief,
                    'steht': [round(s, 4) for s in steht],
                    'gemeldet': [round(s + g - w, 4) for s, g, w in zip(steht, v['gemeldet'], v['steht'])],
                    'wahr': (kante / math.cos(math.radians(v['schief_deg'])), -v['schief_deg'], hoehe),
                    'gemessen': [m + n - w for m, n, w in zip(v['gemessen'], (kante, 0, hoehe), (v['kante'], 0, v['tisch']))]})
    return aus


def voll(anzahl=50):
    """Dieselben Flächen mit fremden Dingen darauf und darum."""
    aus = []
    for a in flaechen()[:anzahl]:
        rng = np.random.default_rng(1000 + a['nr'])
        winkel = float(rng.uniform(0, 2 * math.pi))
        gemeldet = [round(s + 0.015 * f(winkel), 4) for s, f in zip(a['steht'], (math.cos, math.sin))]
        aus.append(a | {'gemeldet': gemeldet, 'genau': 0.015, 'fremd': int(rng.integers(1 << 30))})
    return aus


def faecher(anzahl=40):
    """Schrankfächer und Regale, der Boden zwischen 0,55 und 1,05 m. Der Roboter steht so weit davor wie vor einem Tisch."""
    aus = []
    for a in flaechen(anzahl, hoehen=(0.55, 1.05), tiefen=(0.04, 0.20), zufall=27):
        rng = np.random.default_rng(3000 + a['nr'])
        winkel = float(rng.uniform(0, 2 * math.pi))
        gemeldet = [round(s + 0.015 * f(winkel), 4) for s, f in zip(a['steht'], (math.cos, math.sin))]
        aus.append(a | {'gemeldet': gemeldet, 'genau': 0.015, 'fremd': int(rng.integers(1 << 30)), 'fach': True,
                        'platte': PLATTE if a['nr'] % 2 else None})
    return aus


def neben(tueren=24, waende=16, enge=4, neben_schulter=0.20):
    """Fächer mit offener Tür auf der Seite des Arms, und Flächen, neben denen eine Wand oder ein Kühlschrank steht.

    Der Roboter steht so, dass der Gegenstand 20 cm außen neben der Schulter liegt (contracts/flaeche.md, Regel 8). Neben der
    Schulter sind dann mindestens 30 cm Platz bis zur Tür und 27 bis zur Wand. In den letzten Fällen sind es nur 11 bis 22,
    dort darf der Arm stehen bleiben.
    """
    aus = []
    for a in faecher(tueren) + flaechen(waende + enge, zufall=28):
        nr = len(aus) + 1
        rng, gier, quer = np.random.default_rng(4000 + nr), math.radians(a['wahr'][1]), -neben_schulter
        a = a | {'nr': nr, 'genau': 0.015, 'neben': 'tuer'}
        if 'fach' not in a:
            eng = nr > tueren + waende
            a |= {'neben': str(rng.choice(['wand', 'kuehlschrank'])), 'frei': float(rng.uniform(*((0.11, 0.22) if eng else (0.27, 0.45)))),
                  'eng': eng}
            winkel = float(rng.uniform(0, 2 * math.pi))
            a['gemeldet'] = [s + 0.015 * f(winkel) for s, f in zip(a['steht'], (math.cos, math.sin))]
            quer = max(quer, 0.10 - a['frei'])              # der Gegenstand steht mindestens 10 cm neben der Wand
        weg = (quer - a['steht'][1]) / math.cos(gier)       # an der Kante entlang, sie ist überall gleich weit weg
        for name in ('steht', 'gemeldet'):
            a[name] = [round(s + weg * r, 4) for s, r in zip(a[name], (-math.sin(gier), math.cos(gier)))]
        aus.append(a)
    return aus


def fronten(schraenke=40, platten=20):
    """Fächer zwischen geschlossenen Türen und Arbeitsplatten über Schubladen, alle mit Griffen, die bis 9 cm vor die Kante ragen.

    Davon sagt dem Arm niemand etwas (contracts/flaeche.md). Neben jedem zweiten Fach steht außen seine eigene Tür offen, über
    der Kante mancher Platte ragt ein Pfannenstiel heraus.
    """
    aus = []
    for a in faecher(schraenke) + flaechen(platten, hoehen=(0.80, 0.94), zufall=29):
        nr = len(aus) + 1
        rng = np.random.default_rng(5000 + nr)
        a = a | {'nr': nr, 'genau': 0.015, 'fronten': int(rng.integers(1 << 30)), 'platte': None}
        if 'fach' not in a:
            winkel = float(rng.uniform(0, 2 * math.pi))
            a['gemeldet'] = [round(s + 0.015 * f(winkel), 4) for s, f in zip(a['steht'], (math.cos, math.sin))]
            a['stiel'] = rng.random() < 0.4
        elif nr % 2:
            a['neben'] = 'tuer'
            gier = math.radians(a['wahr'][1])
            weg = (-0.20 - a['steht'][1]) / math.cos(gier)              # der Roboter steht wie in neben()
            for name in ('steht', 'gemeldet'):
                a[name] = [round(s + weg * r, 4) for s, r in zip(a[name], (-math.sin(gier), math.cos(gier)))]
        aus.append(a)
    return aus


def runde(anzahl=40, durchmesser=(0.60, 1.50), daneben=(-25.0, 40.0)):
    """Runde Tische, die Hälfte kleiner als 83 cm. Der Roboter meldet die Gerade quer zu sich, die sie vorn berührt (Regel 11).

    Er bleibt in der Richtung, aus der er kommt, wenn sie höchstens daneben Grad neben der vom Gegenstand zur Tischmitte liegt,
    nach außen und nach innen, und der Arm so hinreicht. Die Gerade liegt wie beim L2 des HomeMy im Mittel 4,5 mm zu weit hinten.
    """
    from roboterarm_planning import standplatz
    aus = []
    for a in flaechen(anzahl, hoehen=(0.55, 0.80), zufall=34):
        rng = np.random.default_rng(6000 + a['nr'])
        radius = (durchmesser[0] + (durchmesser[1] - durchmesser[0]) * float(rng.random()) ** 2) / 2
        zur_mitte = radius - max(0.05, min(a['tief'], radius))                  # m, mindestens 5 cm vom Rand
        winkel = math.radians(float(rng.uniform(*daneben)))
        while standplatz.bester(a['tisch'], radius - zur_mitte * math.cos(winkel)) is None:
            winkel *= 0.95
        tief = radius - zur_mitte * math.cos(winkel)
        kante = a['kante'] + standplatz.bester(a['tisch'], tief) - standplatz.bester(a['tisch'], a['tief'])
        weiter = kante + tief - a['steht'][0]
        gemessen = kante + min(0.010, float(rng.normal(0.0045, 0.002))), 0.0, a['gemessen'][2]
        a |= {'kante': kante, 'tief': tief, 'platte': PLATTE, 'schief_deg': 0.0, 'wahr': (kante, 0.0, a['tisch']), 'gemessen': gemessen,
              'winkel': math.degrees(winkel), 'rund': {'durchmesser': 2 * radius, 'versetzt': zur_mitte * math.sin(winkel)},
              'stuehle': 100 + a['nr'] if a['tisch'] > 0.66 else None}
        for name in ('steht', 'gemeldet'):
            a[name] = [round(a[name][0] + weiter, 4), a[name][1]]
        aus.append(a)
    return aus


def runder_tisch(a, wahr):
    """Platte und Fuß dieser Ankunft, None: Der Tisch ist gerade."""
    from roboterarm_nachmessen import umgebung
    return umgebung.runder_tisch(wahr, a['steht'], dick=PLATTE, **a['rund']) if 'rund' in a else None


def fremdes(a, wahr, art):
    """Die fremden Körper dieser Ankunft, immer dieselben. wahr: Szene mit der wahren Fläche."""
    from roboterarm_nachmessen import umgebung
    if 'rund' in a:
        return umgebung.stuehle(np.random.default_rng(a['stuehle']), wahr, runder_tisch(a, wahr)) if a['stuehle'] else []
    if 'frei' in a:
        return [umgebung.nebenan(wahr, a['steht'], a['neben'], a['frei'])]
    dinge, davor = [], np.random.default_rng(a.get('fronten', 0))
    if 'fremd' in a:
        rng, stellen = np.random.default_rng(a['fremd']), umgebung.fach if 'fach' in a else umgebung.wuerfeln
        dinge = stellen(rng, wahr, a['steht'], halbmesser(wahr, art))
    fronten_ = umgebung.fronten(davor, wahr, a['steht'], dinge or None) if 'fronten' in a else []
    if 'neben' in a:                                    # die eigene Tür verdeckt die ihres Nachbarn
        fronten_ = [b for b in fronten_ if not b.name.endswith('front_aussen')] + [umgebung.tuer(wahr, a['steht'], dinge)]
    if a.get('stiel'):
        fronten_.append(umgebung.pfannenstiel(davor, wahr, a['steht'], halbmesser(wahr, art)))
    return dinge + fronten_


def platz_gemessen(wahr, dinge, rng, kurz=0.0):
    """Wie weit links und rechts neben sich und wie weit nach hinten der L2 des HomeMy Platz misst, im Rahmen des Roboters.

    Nach seiner Prüfung misst er 0,3 bis 2,3 cm zu wenig, nie zu viel. Hinten reicht es bis HINTEN hinter die Schulter. Begann
    die Anfahrt schon 0,75 m vor der Kante, wie nach einem Griff am selben Tisch, sind es nur 21 bis 26 cm. kurz: so oft.
    """
    from roboterarm_nachmessen import umgebung
    aussen, innen = umgebung.platz(wahr, dinge)
    links, rechts = (wahr.foot[1] + y for y in (innen - rng.uniform(0.003, 0.023), aussen + rng.uniform(0.003, 0.023)))
    return links, rechts, wahr.foot[0] - (HINTEN if rng.random() >= kurz else rng.uniform(0.21, 0.26))


def gerade_gestellt(a, art):
    """Dasselbe für --fahren. In der Physik steht die Fläche gerade statt etwas schief, also dreht sich alles um den Gegenstand."""
    from roboterarm_nachmessen import umgebung
    from roboterarm_planning import szene
    schief = als_flaeche(a['wahr']).in_szene(szene.load(), reserve=0.0, front=False)
    gier = next(b for b in schief.obstacles if b.name == 'tisch').yaw
    return umgebung.gedreht((runder_tisch(a, schief) or []) + fremdes(a, schief, art), a['steht'], -gier)


def halbmesser(scene, art):
    spec = scene.objects[art]
    return (spec['durchmesser'] if 'durchmesser' in spec else math.hypot(spec['breite'], spec['tiefe'])) / 2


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
    for vorlage in flaechen()[:3]:
        aus.append(vorlage | {'nr': len(aus) + 1, 'erwartet': 'wie viel Platz', 'name': 'sagt nichts über den Platz neben sich',
                              'schweigt': True})
    return aus


def als_flaeche(werte, fehler=(0.0, 0.0, 0.0)):
    from roboterarm_planning.flaeche import Flaeche
    return Flaeche(werte[0], math.radians(werte[1]), werte[2], fehler)


class Kantensensor:
    """Meldet die Kante wie der L2 des HomeMy: fünfmal je Sekunde, mit dem Fehler der Ankunft und 1 mm Rauschen. Und den Platz
    neben dem Roboter, None: Dazu schweigt er."""

    def __init__(self, node):
        from geometry_msgs.msg import Point32, PolygonStamped, PoseWithCovarianceStamped
        from roboterarm_planning.flaeche_lesen import RAHMEN, THEMA, THEMA_PLATZ
        self.typ, self.rahmen, self.node, self.werte, self.platz = PoseWithCovarianceStamped, RAHMEN, node, None, None
        self.pub, self.rng = node.create_publisher(PoseWithCovarianceStamped, THEMA, 5), np.random.default_rng(3)
        self.vieleck, self.ecke, self.neben = PolygonStamped, Point32, node.create_publisher(PolygonStamped, THEMA_PLATZ, 5)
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
        if self.platz is not None:
            links, rechts, hinten = self.platz
            m = self.vieleck(header=msg.header)
            m.polygon.points = [self.ecke(x=x, y=y) for x, y in ((hinten, links), (p.x, links), (p.x, rechts), (hinten, rechts))]
            self.neben.publish(m)


class Zeuge:
    """Schreibt mit, woran es scheiterte."""

    def __init__(self):
        self.gruende = []

    def ok(self, condition, text, detail=''):
        if not condition:
            self.gruende.append(f'{text}: {detail}' if detail else text)
        return condition


def trocken(looker, planer, leser, sensor, ausgang, a, art, gier, rng):
    """Ein Griff, nur geplant und geprüft. ausgang: Szene, bevor der Arm die Fläche kennt. Gibt zurück, was herauskam."""
    from ablauf_greifen import LIFT
    from roboterarm_nachmessen import tiefe, umgebung, umsehen
    from roboterarm_nachmessen.ablauf import JOINTS
    from roboterarm_planning import flaeche, griff, griffablauf, szene
    from roboterarm_planning.pruefung import clearances, fill_in, held_surface
    world, z, aus = looker.world, Zeuge(), {}
    steht, gemeldet = np.array(a['steht']), np.array(a['gemeldet'])
    wahr = als_flaeche(a['wahr']).in_szene(ausgang, reserve=0.0, front=False)
    platte = next(b for b in wahr.obstacles if b.name == 'tisch')
    dinge = fremdes(a, wahr, art)
    fremd = [umgebung.koerper(d) for d in dinge]
    # Der Körper des Roboters kostet beim Zeichnen die meiste Zeit, und die Kamera sieht ihn nicht. Der Arm weiß nicht, wo die
    # Platte endet. In Wahrheit ist sie nur TISCHTIEF, dahinter sieht er über sie hinweg ins Leere.
    weg = (platte.size[0] - TISCHTIEF) / 2
    dick = a.get('platte') or platte.size[2]
    kurz = replace(platte, center=(platte.center[0] - weg * math.cos(platte.yaw), platte.center[1] - weg * math.sin(platte.yaw),
                                   wahr.table_top_z - dick / 2), size=(TISCHTIEF, platte.size[1], dick))
    tisch = runder_tisch(a, wahr) or [tiefe.Box(kurz.name, kurz.center, kurz.size, kurz.yaw)]
    platten = [umgebung.koerper(b) for b in tisch] if 'rund' in a else [platte]
    world.fixed = tisch + [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in wahr.obstacles if b.name == 'boden'] + dinge
    looker.dinge = [tiefe.make_object(art, world.cfg['gegenstaende'][art], 'ziel', *steht, wahr.table_top_z, gier)]
    looker.rng, looker.bahnen, looker.joints = rng, [], np.array(griffablauf.RUHE)
    hoehe = wahr.objects[art]['hoehe']
    ding = szene.Cylinder('ding', (*steht, wahr.table_top_z + hoehe / 2), halbmesser(wahr, art), hoehe)
    blind = flaeche.mit_seiten(wahr, (-0.6, 1.0, sensor.platz[2] - ausgang.foot[0])) if sensor.platz else wahr
    if fremd:                                       # neben einer Tür zu nah an der Schulter sieht er gar nicht erst hin
        aus['moeglich'] = not a.get('eng') and moeglich(looker, blind, fremd, art, steht, gier)
    # Neben und hinter der Schulter hat niemand nachgesehen. Dort könnte etwas stehen, also darf der Arm auch dort nie hin.
    fremd += [b for b in blind.obstacles if b.name == flaeche.HINTEN]
    fuss = {('arm_base_link', b.name) for b in (*platten, ding, *fremd)}

    def eng(bahnen, koerper, name, bis=0.05, gehalten=(), weg=((0.0, 0.0),)):
        """Kleinster Abstand der genauen Oberfläche des Arms zu diesen Körpern merken, mm. weg: So weit ist der Roboter
        zurückgefahren und dabei zur Seite gekommen."""
        werte = [bis]
        for x, y in weg:
            nur = replace(wahr, obstacles=tuple(replace(b, center=(b.center[0] + x, b.center[1] + y, b.center[2])) for b in koerper))
            werte += [v for bahn in bahnen for w in fill_in(bahn, 1.0)
                      for v in clearances(world.geometry, nur, JOINTS, w, bis, skip=fuss, attached=gehalten).values()]
        aus[name] = min(aus.get(name, bis * 1000), round(min(werte) * 1000, 1))

    def ablauf():
        try:
            looker.use(leser.messen(looker.spin_wall).in_szene(ausgang))
        except flaeche.Unbrauchbar as grund:
            z.ok(False, 'Fläche', str(grund))
            return
        try:
            fund = looker.umsehen(gemeldet, art, LIFT, a.get('genau'))
        except flaeche.Unbrauchbar as grund:
            z.ok(False, 'Höhe', str(grund))
            return
        finally:
            eng([b.positions for b in looker.bahnen], [ding], 'luft_mm', 0.10)
        aus.update(blicke=fund.blicke, im_bild=fund.messung is not None)
        if not z.ok(aus['im_bild'], 'im Bild der Gemini', fund.grund):
            return
        oben, m = world.scene.table_top_z, fund.messung
        aus.update(messung_mm=round(math.dist(m.center[:2], steht) * 1000, 2), hoehe_anders_mm=round((m.table_z - oben) * 1000, 1))
        if not z.ok(fund.plan, 'umsehen', fund.grund):
            return
        out, hoch = fund.plan, oben + griff.grip_height(m.height)
        g = out.grasp
        aus['griff'] = [round(g.yaw_deg), g.pitch_deg, round(math.dist(g.position, g.pre) * 1000)]
        geht, text = looker.run(out.steps[0][1], extra=[fund.ziel])
        if not z.ok(geht, 'Weg zum Vorgriff', text):
            return
        eng([looker.bahnen[-1].positions], [ding], 'luft_mm', 0.10)
        heran, anheben, weiter = (schritt for _, schritt in out.steps[1:])
        looker.bahnen += [heran, anheben]
        looker.joints = np.array(anheben.end)
        haut = held_surface(fund.ziel, hoch - oben, pitch=math.radians(g.pitch_deg))
        gehalten = [('arm_grasp_point', 'ziel_gehalten', haut)]
        planer.attach('ziel', body=fund.ziel, at=heran.end)
        gerueckt = [('arm_grasp_point', 'ziel_gerueckt', haut + [0.0, 0.0, umsehen.rueckt(g)])]
        eng([[heran.end, heran.end]], fremd, 'fremd_mm', gehalten=gerueckt)
        # An Tischen geht der Arm nach „Tragen am Tisch“, wenn dort Platz ist. Sonst hält er still, bis der Roboter weg ist.
        ab = len(looker.bahnen) - 1                                 # ab dem Anheben hat er den Gegenstand dabei
        aus['am_tisch'] = looker.tragen_am_tisch(gehalten)[0]
        if not aus['am_tisch']:
            looker.bahnen.append(weiter)
            looker.joints = np.array(weiter.end)
        eng([b.positions for b in looker.bahnen[ab:]], fremd, 'fremd_mm', gehalten=gehalten)
        z.ok(looker.umsicht.kommt_zurueck(fund.karte, looker.joints, haut, luft=0.0), 'der Roboter kann zurückfahren')
        zurueck = max(WEGFAHREN) - a['wahr'][0]                     # so weit fährt er, weiter hält der Arm nicht still
        eng([[looker.joints, looker.joints]], fremd, 'fremd_mm', gehalten=gehalten,
            weg=[(x, y) for x in np.append(np.arange(0.0, zurueck, 0.02), zurueck) for y in (-WANDERT, WANDERT)])
        still, am_griff, vorher = looker.joints, (looker.world.scene, looker.moveit_map), len(looker.bahnen)
        for weit in WEGFAHREN:
            looker.use(*am_griff)
            looker.joints = still
            daneben = np.random.default_rng([a['nr'], round(weit * 100)]).normal(0.0, L2_FEHLER)
            sensor.werte = [weit + daneben[0], a['wahr'][1] + math.degrees(daneben[1]), a['wahr'][2] + daneben[2]]
            sensor.platz = None                                     # zum Platz sagt der L2 nach dem Wegfahren nichts mehr
            try:
                neu = leser.messen(looker.spin_wall, platz=False).in_szene(ausgang)
            except flaeche.Unbrauchbar as grund:
                z.ok(False, 'Kante nach dem Wegfahren', str(grund))
                return
            geht, text = looker.tragen(neu, gehalten)
            z.ok(geht, f'Tragen, {weit * 100:.0f} cm vor der Kante', text)
            for koerper, name in ((platten, 'flaeche_mm'), (fremd, 'fremd_mm')):
                eng([b.positions for b in looker.bahnen[vorher:]], koerper, name, gehalten=gehalten,
                    weg=[(weit - a['wahr'][0], y) for y in (-WANDERT, WANDERT)])
            del looker.bahnen[vorher:]

    try:
        ablauf()
    finally:
        planer.remove(['ziel'])
    for koerper, name, grenze in ((platten, 'flaeche_mm', LUFT_FLAECHE), (fremd, 'fremd_mm', LUFT_FREMD)):
        if koerper and looker.bahnen:
            eng([b.positions for b in looker.bahnen], koerper, name)
            z.ok(aus[name] >= grenze * 1000, 'zu nah an der wahren Fläche' if name == 'flaeche_mm' else 'zu nah an etwas Fremdem',
                 f'{aus[name]} mm')
    return aus | {'gruende': z.gruende, 'bestanden': not z.gruende, 'fremdes': [b.name for b in fremd]}


def moeglich(looker, wahr, fremd, art, steht, gier):
    """Gäbe es einen Griff, wenn der Arm wüsste, was alles dort steht? Nur Haltungen, ohne die Wege dazwischen."""
    from roboterarm_nachmessen import messen, umsehen
    from roboterarm_nachmessen.blick import body_of
    from roboterarm_planning import griff
    from roboterarm_planning.pruefung import held_surface
    if looker.umsicht is None:
        looker.umsicht = umsehen.Umsicht(looker.world)
    spec, oben = wahr.objects[art], wahr.table_top_z
    breit, lang = sorted((spec['breite'], spec['tiefe'])) if 'breite' in spec else [spec['durchmesser']] * 2
    lange_seite = gier if 'breite' not in spec or spec['tiefe'] >= spec['breite'] else gier + math.pi / 2
    m = messen.Measurement(True, '', np.array([*steht, oben]), spec['hoehe'], breit, lang, lange_seite, oben)
    fremd = tuple(fremd)
    pruefer, alles = looker.umsicht.pruefer, replace(wahr, obstacles=wahr.obstacles + fremd)
    ziel = body_of(m, art)
    haut = held_surface(ziel, griff.grip_height(m.height))
    for g, haltungen in pruefer.freie(alles, pruefer.strecken(umsehen.griffe(m, art, oben)), ziel):
        punkte = (haut + [0.0, 0.0, umsehen.rueckt(g)]) @ g.rotation.T + g.position     # dorthin rückt eine schräge Schachtel
        if not any(b.contains(punkte).any() for b in fremd) and not looker.umsicht.blind_zurueck(wahr, haltungen[-1]):
            return True
    return False


def main():
    parser = argparse.ArgumentParser(description='Griff an gemessenen Flächen (D2, D3) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--reihe', choices=['tische', 'flaechen', 'voll', 'fach', 'neben', 'fronten', 'runde', 'fehler'], default='tische')
    parser.add_argument('--nur', type=lambda t: [int(v) for v in t.split(',')], help='nur diese Ankünfte')
    parser.add_argument('--arten', type=lambda t: t.split(','), help='sonst je Ankunft einer von dreien, reihum')
    parser.add_argument('--wo', type=int, help='nur ausgeben, was für diese Ankunft in der Physik steht, für --fahren')
    parser.add_argument('--fahren', action='store_true', help='den Arm fahren und greifen lassen')
    args = parser.parse_args()
    alle = {'tische': tische, 'flaechen': flaechen, 'voll': voll, 'fach': faecher, 'neben': neben, 'fronten': fronten, 'runde': runde,
            'fehler': fehler}[args.reihe]()
    if args.wo is not None:
        from roboterarm_nachmessen import umgebung
        a = next(a for a in alle if a['nr'] == args.wo)
        dinge = gerade_gestellt(a, (args.arten or [ARTEN[a['nr'] % 3]])[0])
        print(f"export ROBOTERARM_TISCH='{a['kante']:.4f} {a['tisch']}'")
        print(f"export {umgebung.FREMDES_ENV}='{umgebung.als_text(dinge)}'")
        return 0

    import rclpy
    from ablauf_greifen import bereit_machen
    from ablauf_serie import Serie, ein_griff, im_halt

    from roboterarm_nachmessen import kuenstlich, tiefe, umgebung
    from roboterarm_nachmessen.ablauf import Looker
    from roboterarm_planning.flaeche_lesen import Flaechenleser
    from roboterarm_planning.planer import Planer
    from roboterarm_robstride import netz

    class Trocken(Looker):
        """Fährt nicht: Jede Bahn wird geplant und geprüft, die nächste beginnt an ihrem Ende. Die Bilder zeichnet er selbst."""
        dinge, rng, bahnen = (), None, ()

        def _on_joints(self, msg):
            pass

        def _execute(self, result):
            self.bahnen.append(result)
            self.joints = np.array(result.end)
            return True

        def pictures(self, frames=3):
            w, cam = self.world, self.world.arm.camera(self.joints)
            leiser = replace(w.camera, noise_02=w.camera.noise_02 / math.sqrt(frames))
            bild = tiefe.render(leiser, cam, w.fixed + list(self.dinge), rng=self.rng, gripper=w.gripper_depth())
            return cam, bild, frames, w.gripper_filter(w.arm.link6(self.joints))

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
            wahr = als_flaeche(a['wahr']).in_szene(ausgang, reserve=0.0, front=False)
            dinge = umgebung.vorhanden() if args.fahren else fremdes(a, wahr, art)
            sensor.platz = None if a.get('schweigt') else platz_gemessen(wahr, dinge, np.random.default_rng(a['nr']),
                                                                               0.3 if args.reihe == 'neben' else 0.0)
            if args.fahren:
                print(kopf, flush=True)
                # In der Physik steht die Fläche gerade. Gemeldet wird sie mit denselben Fehlern, nur ohne die Drehung.
                sensor.werte = [a['kante'] + a['gemessen'][0] - a['wahr'][0], a['gemessen'][1] - a['wahr'][1], a['gemessen'][2]]
                c.fremdes = list(map(umgebung.koerper, dinge))
                andere = [umgebung.koerper(d) for d in dinge if not d.name.startswith(umgebung.EIGENER_TISCH)]
                if andere:                                      # rechnet einige Sekunden, danach muss die Uhr erst aufholen
                    gerade = als_flaeche((a['kante'], 0.0, a['tisch'])).in_szene(ausgang, reserve=0.0, front=False)
                    entry['moeglich'] = moeglich(looker, gerade, andere, art, a['steht'], gier)
                looker.use(leser.messen(looker.spin_wall).in_szene(ausgang))
                result = ein_griff(c, looker, planer, world, art, *a['steht'], gier, np.array(a['gemeldet']), entry, genau=a.get('genau'))
                entry['bestanden'] = result is True and not entry['gruende'] and not entry['stoesse']
                entry['im_bild'] = 'messung_mm' in entry
                if not entry['bestanden']:
                    entry['halt'] = im_halt(c, looker, entry)
                    print(f'  -> misslungen: {"; ".join(entry["gruende"] + entry["stoesse"]) or "ohne Grund"}, '
                          f'{"endet im Halt" if entry["halt"] else "ENDET NICHT IM HALT"}', flush=True)
            else:
                entry.update(trocken(looker, planer, leser, sensor, ausgang, a, art, gier, rng))
                if args.reihe == 'fehler':                      # hier ist Stehenbleiben richtig, aus dem richtigen Grund
                    kopf = f"{a['nr']:2d}. Fläche {a['tisch']:.2f} m, der Roboter {a['name']}: {'; '.join(entry['gruende'])}"
                    entry['bestanden'] = len(entry['gruende']) == 1 and a['erwartet'] in entry['gruende'][0]
                    entry['im_bild'] = True
                kopf += f", {entry['blicke']} Blicke" if 'blicke' in entry else ''
                kopf += f", zur Fläche {entry['flaeche_mm']:.0f} mm" if 'flaeche_mm' in entry else ''
                kopf += f", zu Fremdem {entry['fremd_mm']:.0f} mm ({', '.join(entry['fremdes'])})" if 'fremd_mm' in entry else ''
                print(f"  {'ja  ' if entry['bestanden'] else 'NEIN'} {kopf}"
                      f"{'' if entry['bestanden'] else '  -> ' + '; '.join(entry['gruende'])}", flush=True)
            griffe.append(entry)
            if args.ergebnis:
                bericht = json.dumps({'reihe': args.reihe, 'griffe': griffe}, indent=1, ensure_ascii=False)
                Path(args.ergebnis).write_text(bericht, encoding='utf-8')
    print(f'{time.monotonic() - beginn:.0f} s')
    for key, text in (('im_bild', 'der Gegenstand liegt im Bild der Gemini'), ('bestanden', 'der ganze Griff gelingt')):
        gibt_es = [g for g in griffe if g.get('moeglich', True)]
        gut, noetig = sum(bool(g.get(key)) for g in gibt_es), MINDESTENS_VOLL if args.reihe == 'voll' else MINDESTENS
        c.ok(griffe and gut >= noetig * len(gibt_es), text, f'{gut} von {len(gibt_es)}'
             + (f', in {len(griffe) - len(gibt_es)} Umgebungen gibt es keinen' if len(gibt_es) < len(griffe) else ''))
    for key, text, grenze in (('luft_mm', 'bis zum Griff bleibt der Arm vom Gegenstand weg', 5.0),
                              ('flaeche_mm', 'keine Bahn kommt der wahren Fläche zu nah', LUFT_FLAECHE * 1000),
                              ('fremd_mm', 'keine Bahn kommt etwas Fremdem zu nah', LUFT_FREMD * 1000)):
        werte = [g[key] for g in griffe if key in g]
        if werte:
            c.ok(min(werte) >= grenze, text, f'am engsten {min(werte):.0f} mm')
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
