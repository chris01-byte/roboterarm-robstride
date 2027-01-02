#!/usr/bin/env python3
"""Ablaufprüfung Griffserie und Fehlerfälle in der Simulation (C6, Stufe „gerechnet“).

Vorher in einem zweiten Fenster starten, mit echtem Kontakt aus MuJoCo:

    ros2 launch roboterarm_bringup greifen_sim.launch.py physik:=mujoco

Zuerst die Fehlerfälle: Es steht nichts an der gemeldeten Stelle, der Gegenstand ist nicht erreichbar, er rutscht
nach dem Anheben heraus, er ist zu schwer. Dazu ein schwerer, den der Arm noch heben darf, auch wenn beim Tragen
USB-Kabel und Strom des Greifers ausfallen. Jedes Ergebnis steht auf arm/griff (contracts/griff.md).

Dann Dose, Becher und Schachtel an zehn Plätzen, je dreimal: 90 Griffe. Jeder läuft wie in ablauf_greifen.py von
Ruhe bis Ruhe: umsehen und nachmessen, zustellen, mit Kraftgrenze schließen, 30 mm
anheben, tragen, zurück, absetzen, loslassen. Der Gegenstand steht jedes Mal neu, 1 bis 3 cm neben der gemeldeten
Stelle, und die Schachtel ist zufällig gedreht.

Zuletzt Not-Halt mitten im Anheben, denn danach gibt nur eine Person den Arm wieder frei.

Bestanden ist die Serie, wenn mindestens 90 % der Griffe gelingen und jeder Fehler im Halt endet: Der Arm steht
danach in Ruhe und ist nirgends angestoßen. Stöße meldet nur MuJoCo (sim/stoesse), die Regel-Attrappe kennt keine.

Alles dauert knapp zweieinhalb Stunden. Für einen Teil davon:

    python3 ablauf_serie.py ergebnis.json --runden 1 --plaetze 1,5,9 --arten schachtel --ohne-fehlerfaelle

Einzelne Griffe der ganzen Serie, mit denselben Lagen und Drehungen wie dort:

    python3 ablauf_serie.py ergebnis.json --nur 26,39 --ohne-fehlerfaelle

Nur einzelne Fehlerfälle: --runden 0 --faelle schwer,zu_schwer

Freigaben von Arm und Greifer gibt das Skript wie eine anwesende Person.
Es ist kein echter Bus, keine echte Kamera und kein echter Servo beteiligt.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from ablauf_greifen import LATCHED, RUHE, Check, bereit_machen, finish, koerper, one_round, richtig_gemeldet
from std_msgs.msg import String
from std_srvs.srv import SetBool

from roboterarm_nachmessen import kuenstlich
from roboterarm_nachmessen.ablauf import Looker
from roboterarm_planning import flaeche
from roboterarm_planning.griffmeldung import GEGRIFFEN
from roboterarm_planning.planer import Planer
from roboterarm_robstride import netz
from roboterarm_sim import uhr

ARTEN = ('dose', 'becher', 'schachtel')
# cm hinter der Tischkante und cm seitlich, alle greifbar laut Griffkarte der Dose (ablauf_planung.py). Greifen könnte der Arm
# bis 33 cm, aber auf dem 60 cm tiefen, frei stehenden Tisch sieht die Handkamera dort nicht genug.
PLAETZE = ((12, -25), (12, -5), (12, 15), (19, -15), (19, 5), (26, -25), (26, -5), (26, 15), (29, -10), (29, 0))
UNERREICHBAR = (45, -15)
MINDESTENS = 0.90


class Serie(Check):
    def __init__(self):
        super().__init__('ablauf_serie')
        self.stoesse = []           # [Teil des Arms, worauf, Anzahl, größte Kraft N, zuletzt bei s], nur aus MuJoCo
        self.create_subscription(String, 'sim/stoesse', lambda m: setattr(self, 'stoesse', json.loads(m.data)), LATCHED)
        self.zustand = {}
        self.create_subscription(String, 'sim/zustand', lambda m: setattr(self, 'zustand', json.loads(m.data)), LATCHED)

    def betriebsarten(self):
        """Betriebsart der sechs Motoren, 0: Reset, 2: Run."""
        return list(self.zustand.get('betriebsart', {}).values())

    def warte_auf(self, bedingung, sekunden):
        frist = uhr.Frist(self, sekunden)
        while frist.laeuft() and not bedingung():
            self.spin(0.05)
        return bedingung()


def neue_stoesse(vorher, nachher):
    """Was seit vorher dazukam, als Text."""
    alt = {(teil, worauf): anzahl for teil, worauf, anzahl, _kraft, _zeit in vorher}
    return [f'{teil} an {worauf} mit {kraft:.0f} N' for teil, worauf, anzahl, kraft, _zeit in nachher
            if anzahl > alt.get((teil, worauf), 0)]


def ein_griff(c, looker, planer, world, art, x, y, gier, melde, entry, fault=None, genau=None):
    """Ein Griff oder Fehlerfall. Trägt Ergebnis, Gründe und Stöße in entry ein und gibt das Ergebnis zurück.

    genau: so weit liegt melde höchstens daneben, m, None: wie bei der OAK.

    Fehlschläge darin zählen hier als misslungener Griff und nicht als Fehler des ganzen Laufs.
    """
    c.place(x, y, art, gier, entry.get('kg'))
    looker.spin(1.0)
    scene, ctx, zaehler, stoesse = [], {}, c.failed, list(c.stoesse)
    c.fehler.clear()
    beginn = time.monotonic()
    result = False
    try:
        result = one_round(c, looker, planer, world, melde, entry, scene, ctx, fault, art, genau)
    finally:
        if fault != 'nothalt':                                  # danach gibt nur eine Person wieder frei
            finish(c, looker, planer, scene, (x, y, art, gier), ctx)
    looker.spin(0.3)
    if fault != 'nothalt':
        entry['frei_anteil'], entry['frei_mm'] = c.frei_nachrechnen(looker, koerper(world, c, art))
    entry.update(gruende=list(c.fehler), stoesse=neue_stoesse(stoesse, c.stoesse),
                 dauer_s=round(time.monotonic() - beginn, 1))
    c.failed = zaehler
    return result


def im_halt(c, looker, entry):
    """Endete der Fehler im Halt? Der Arm steht still, kommt nach Ruhe, und nichts ist angestoßen.

    Den Rückweg sucht OMPL zufällig. Findet es beim ersten Mal keinen, darf es noch zweimal suchen, der Arm steht
    solange still. entry['rueckwege'] zählt mit.
    """
    looker.spin(0.5)
    entry['rueckwege'] = 0
    while np.degrees(np.abs(np.array(looker.joints) - RUHE)).max() >= 2.0 and entry['rueckwege'] < 2:
        entry['rueckwege'] += 1
        looker.zurueck(RUHE)
        looker.spin(0.5)
    a = np.array(looker.joints)
    looker.spin(0.5)
    b = np.array(looker.joints)
    abweichung = float(np.degrees(np.abs(b - RUHE)).max())
    entry.update(steht_still=bool(np.degrees(np.abs(b - a)).max() < 0.05), ruhe_abweichung_deg=round(abweichung, 2))
    return entry['steht_still'] and abweichung < 2.0 and not entry['stoesse']


def serie(c, looker, planer, world, args, report, sichern):
    rng, sc = np.random.default_rng(args.zufall), world.scene
    griffe = [(runde, platz, art) for runde in range(1, args.runden + 1) for platz in args.plaetze for art in args.arten]
    for nr, (runde, platz, art) in enumerate(griffe, 1):
        tief, seitlich = PLAETZE[platz - 1]
        x, y = sc.table_front_x + tief / 100, seitlich / 100
        gier = float(rng.uniform(0, math.pi)) if art == 'schachtel' else 0.0
        a, miss = rng.uniform(0, 2 * math.pi), rng.uniform(0.01, 0.03)
        melde = np.array([x + miss * math.cos(a), y + miss * math.sin(a)])
        if args.nur and nr not in args.nur:
            continue
        dreh = f', {math.degrees(gier):.0f}° gedreht' if art == 'schachtel' else ''
        print(f'{nr}/{len(griffe)}. {art}, Platz {platz} ({tief} cm hinter der Kante, seitlich {seitlich:+d} cm{dreh}), '
              f'gemeldet {miss * 100:.1f} cm daneben', flush=True)
        entry = {'nr': nr, 'runde': runde, 'platz': platz, 'art': art, 'gier_deg': round(math.degrees(gier), 1),
                 'gemeldet_daneben_mm': round(miss * 1000)}
        result = ein_griff(c, looker, planer, world, art, x, y, gier, melde, entry)
        entry['bestanden'] = result is True and not entry['gruende'] and not entry['stoesse']
        if not entry['bestanden']:
            entry['halt'] = im_halt(c, looker, entry)
            print(f'  -> misslungen: {"; ".join(entry["gruende"] + entry["stoesse"]) or "ohne Grund"}, '
                  f'{"endet im Halt" if entry["halt"] else "ENDET NICHT IM HALT"}', flush=True)
        report['griffe'].append(entry)
        sichern()


def fehlerfaelle(c, looker, planer, world, report, sichern, auswahl=()):
    """Jeder muss an der richtigen Stelle enden, und danach steht der Arm."""
    sc = world.scene

    def ort(platz):
        return sc.table_front_x + platz[0] / 100, platz[1] / 100

    def fall(name, titel, art, platz, melde, fault, erwartet, kg=None):
        if not will(name):
            return
        print(f'Fehlerfall: {titel}', flush=True)
        entry = {'fall': name, 'art': art} | ({} if kg is None else {'kg': kg})
        result = ein_griff(c, looker, planer, world, art, *ort(platz), 0.0, np.array(melde), entry, fault)
        entry['bestanden'] = bool(erwartet(result, entry)) and im_halt(c, looker, entry)
        c.ok(entry['bestanden'], f'{titel}: endet im Halt', '; '.join(entry['gruende'] + entry['stoesse']) or 'erkannt')
        steht = flaeche.zum_roboter(sc, (*ort(platz), sc.table_top_z)) if name == 'nicht_erreichbar' else None
        richtig_gemeldet(c, GEGRIFFEN if name in ('schwer', 'usb') else name, kg, steht)
        entry['meldung'] = c.gelesen
        report['fehlerfaelle'].append(entry)
        sichern()

    def will(name):
        return not auswahl or name in auswahl

    leer, voll = ort(PLAETZE[1]), PLAETZE[8]
    fall('nicht_gefunden', 'an der gemeldeten Stelle steht nichts', 'dose', voll, leer, None,
         lambda r, e: r is False and e['gruende'] and e['gruende'][0].startswith('umgesehen und gefunden'))
    fall('nicht_erreichbar', 'der Gegenstand steht zu weit hinten', 'dose', UNERREICHBAR, ort(UNERREICHBAR), None,
         lambda r, e: r is False and e['gruende'] and e['gruende'][0].startswith(('umgesehen', 'den Weg zu einem Griff')))
    for art in ('becher', 'schachtel'):
        fall('verloren', f'{art} rutscht nach dem Anheben heraus', art, PLAETZE[6], ort(PLAETZE[6]), 'verloren',
             lambda r, e: r == 'verloren' and not e['gruende'])
    # 0,80 kg hebt er noch, 1,2 kg stellt er wieder ab, und 4 kg bekommt er gar nicht vom Tisch
    fall('schwer', 'Dose mit 0,80 kg, das darf er noch', 'dose', PLAETZE[6], ort(PLAETZE[6]), None,
         lambda r, e: r is True and not e['gruende'], 0.80)
    fall('usb', 'Dose mit 0,80 kg, und beim Tragen fallen USB-Kabel und Strom des Greifers aus', 'dose', PLAETZE[6],
         ort(PLAETZE[6]), 'usb', lambda r, e: r is True and not e['gruende'], 0.80)
    for kg, platz in ((1.2, 6), (4.0, 3)):
        fall('zu_schwer', f'Dose mit {kg} kg', 'dose', PLAETZE[platz], ort(PLAETZE[platz]), None,
             lambda r, e: r == 'zu_schwer' and not e['gruende'] and e['versetzt_mm'] < 10.0, kg)


def nothalt(c, looker, planer, world, report, sichern):
    """Zuletzt, denn danach gibt nur eine Person wieder frei: Der Motorstrom fällt mitten im Anheben aus."""
    print('Fehlerfall: Not-Halt mitten im Anheben', flush=True)
    x, y = world.scene.table_front_x + PLAETZE[6][0] / 100, PLAETZE[6][1] / 100
    entry = {'fall': 'nothalt', 'art': 'dose'}
    result = ein_griff(c, looker, planer, world, 'dose', x, y, 0.0, np.array([x, y]), entry, 'nothalt')
    aus = c.warte_auf(lambda: c.betriebsarten() == [0] * 6, 5.0)
    looker.spin(3.0)
    q = np.array(c.truth)
    looker.spin(1.0)
    entry.update(motoren_aus=bool(aus and c.betriebsarten() == [0] * 6),
                 steht_still=bool(np.degrees(np.abs(np.array(c.truth) - q)).max() < 0.05),
                 im_griff=c.gripper_truth.get('gehalten') == 'ziel')
    entry['bestanden'] = result == 'nothalt' and entry['motoren_aus'] and entry['steht_still']
    c.ok(result == 'nothalt', 'die Fahrt bricht ab', '; '.join(entry['gruende']))
    c.ok(entry['motoren_aus'], 'alle Motoren sind aus und bleiben es, niemand gibt von selbst frei')
    c.ok(entry['steht_still'], 'der Arm liegt still', '; '.join(entry['stoesse']) or 'nirgends angestoßen')
    print(f'         Hinweis: Die Dose ist {"noch im Griff" if entry["im_griff"] else "nicht mehr im Griff"}.')
    report['fehlerfaelle'].append(entry)
    sichern()
    r = c.call(SetBool, 'greifer/freigeben', SetBool.Request(data=False))
    c.ok(r.success, 'Greifer abgeschaltet', r.message)


def auswerten(c, report):
    griffe = report['griffe']
    if griffe:
        print('\nGelungene Griffe je Art und Platz')
        arten, plaetze = [a for a in ARTEN if any(g['art'] == a for g in griffe)], sorted({g['platz'] for g in griffe})
        for art in arten:
            zeile = [[g['bestanden'] for g in griffe if g['art'] == art and g['platz'] == p] for p in plaetze]
            alle = [b for z in zeile for b in z]
            print(f'  {art:10s} ' + '  '.join(f'P{p} {sum(z)}/{len(z)}' for p, z in zip(plaetze, zeile))
                  + f'   zusammen {sum(alle)} von {len(alle)}')
        for key, text in (('messung_mm', 'Lage gemessen'), ('versatz_quer_mm', 'Versatz quer vor dem Schließen'),
                          ('angestossen_mm', 'vor dem Schließen verschoben'), ('versetzt_mm', 'nach dem Absetzen versetzt')):
            for art in arten:
                werte = [abs(g[key]) for g in griffe if g['art'] == art and key in g]
                if werte:
                    print(f'  {text}, {art}: Mittel {np.mean(werte):.2f} mm, höchstens {np.max(werte):.2f} mm')
        gut = sum(g['bestanden'] for g in griffe)
        report['bestanden'], report['griffe_gesamt'] = gut, len(griffe)
        c.ok(gut >= MINDESTENS * len(griffe), f'mindestens {MINDESTENS:.0%} der Griffe gelingen',
             f'{gut} von {len(griffe)}, {gut / len(griffe):.0%}')
        c.ok(all(g['bestanden'] or g['halt'] for g in griffe), 'jeder misslungene Griff endet im Halt')


def main():
    parser = argparse.ArgumentParser(description='Griffserie und Fehlerfälle (C6) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--runden', type=int, default=3, help='so oft jeder Gegenstand an jedem Platz')
    parser.add_argument('--plaetze', type=lambda t: [int(v) for v in t.split(',')], default=list(range(1, len(PLAETZE) + 1)))
    parser.add_argument('--arten', type=lambda t: t.split(','), default=list(ARTEN))
    parser.add_argument('--zufall', type=int, default=6, help='Startwert für Drehung und Meldefehler')
    parser.add_argument('--nur', type=lambda t: [int(v) for v in t.split(',')], help='nur diese Nummern der Serie')
    parser.add_argument('--ohne-fehlerfaelle', action='store_true')
    parser.add_argument('--faelle', type=lambda t: t.split(','), default=(), help='nur diese Fehlerfälle, ohne Not-Halt')
    args = parser.parse_args()
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Serie()
    world = kuenstlich.World()
    planer = Planer(c)
    looker = Looker(c, planer, world)
    report = {'griffe': [], 'fehlerfaelle': []}

    def sichern():
        if args.ergebnis:
            Path(args.ergebnis).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')

    bereit_machen(c, looker, planer)
    beginn = time.monotonic()
    if not args.ohne_fehlerfaelle:
        fehlerfaelle(c, looker, planer, world, report, sichern, args.faelle)
    serie(c, looker, planer, world, args, report, sichern)
    if not args.ohne_fehlerfaelle and not args.faelle:
        nothalt(c, looker, planer, world, report, sichern)
    auswerten(c, report)
    report['dauer_min'] = round((time.monotonic() - beginn) / 60, 1)
    sichern()
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
