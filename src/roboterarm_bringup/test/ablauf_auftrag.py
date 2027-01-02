#!/usr/bin/env python3
"""Aufträge an den Arm in der Simulation, gerufen wie vom Programm des Roboters (contracts/auftrag.md).

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup auftrag_sim.launch.py

Das Skript spielt den Roboter und eine anwesende Person: Es gibt Arm und Greifer frei, meldet die Kante der Fläche wie der L2
des HomeMY und schickt Aufträge. Der Arm holt einen Gegenstand, der Roboter „fährt zurück“, der Arm geht in die
Fahrhaltung und stellt ihn auf einer anderen Fläche ab.

Mit --abbruch nimmt der Roboter das Holen an einer Stelle zurück, mit --stoerungen geht beim Abstellen erst alles Mögliche schief.
Jedes Mal muss der Arm anhalten, behalten, was er hat, und auf den nächsten Auftrag hin wieder herausfinden. Mit --wackelkontakt
ist das USB-Kabel des Greifers mitten im Zugreifen und mitten im Loslassen kurz ab. Davon darf der Auftrag nichts merken. Mit --senkt
legt der Wächter den Arm mitten in einem Auftrag von selbst ab, weil der Akku einbricht oder ein Motor zu heiß wird. Dabei bleiben die
Finger zu.

Die ganze Zeit misst es mit, was wirklich geschieht: Wie schief steht der Gegenstand, hält ihn der Greifer, stößt etwas an?
Es ist kein echter Bus, keine echte Kamera und kein echter Servo beteiligt.
"""
import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from ablauf_ankunft import Kantensensor
from ablauf_greifen import LATCHED, bereit_machen
from ablauf_serie import Serie, neue_stoesse
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from roboterarm_interfaces.action import Abstellen, Haltung, Holen
from roboterarm_interfaces.msg import Ergebnis
from roboterarm_nachmessen import kuenstlich, umgebung
from roboterarm_nachmessen.ablauf import Looker
from roboterarm_planning import aufrecht, flaeche
from roboterarm_planning.planer import Planer
from roboterarm_robstride import netz
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool

ZURUECK = 0.68                  # m vor der Kante, so weit fährt HomeMY zurück
ZUM_ABSTELLEN = 0.42            # m vor der Kante steht der Roboter beim Abstellen
SCHIEF = 3.0                    # Grad, so weit darf der Gegenstand unterwegs höchstens kippen
LUECKE_S, UNTERWEGS_M = 0.4, 0.008      # so lange ist das USB-Kabel des Greifers bei --wackelkontakt ab, so weit sind die Finger dann schon
WEITER = {getattr(Ergebnis, n): n for n in ('WEITER', 'NOCHMAL', 'ANDERS_STEHEN', 'PERSON')}
FAHREN = {getattr(Ergebnis, n): n for n in ('STEHEN', 'ZURUECK', 'UEBERALL')}


class Wackelkontakt:
    """Zieht das USB-Kabel des Greifers, sobald die Finger beim Zugreifen und später beim Loslassen UNTERWEGS_M weit sind."""

    def __init__(self, c):
        self.c, self.usb = c, c.create_client(SetBool, 'sim/greifer/usb')
        self.wieder, self.ab, self.spanne = None, [], None

    def __call__(self):
        offen, schritt = self.c.gripper_truth.get('oeffnung_m'), self.c.zeiten[-1][0] if self.c.zeiten else ''
        if self.wieder is not None:
            if time.monotonic() > self.wieder:
                self.usb.call_async(SetBool.Request(data=True))
                self.wieder = None
        elif offen is None or schritt not in ('greifen', 'absetzen') or schritt in self.ab:
            self.spanne = None
        else:
            lo, hi = self.spanne or (offen, offen)
            self.spanne = min(lo, offen), max(hi, offen)
            if (hi - offen if schritt == 'greifen' else offen - lo) > UNTERWEGS_M:
                self.usb.call_async(SetBool.Request(data=False))
                self.wieder = time.monotonic() + LUECKE_S
                self.ab.append(schritt)


class Roboter(Serie):
    def __init__(self):
        super().__init__()
        self.klienten = {name: ActionClient(self, typ, f'arm/{name}')
                         for name, typ in (('holen', Holen), ('abstellen', Abstellen), ('haltung', Haltung))}
        self.schritte_, self.stand, self.laeuft = [], {}, None
        self.create_subscription(String, 'arm/auftrag', lambda m: setattr(self, 'stand', json.loads(m.data)), LATCHED)
        self.waechter = {}
        self.create_subscription(String, 'arm/waechter', lambda m: setattr(self, 'waechter', json.loads(m.data)), LATCHED)
        self.sensor = Kantensensor(self)
        self.umgebung, self.steht = self.create_publisher(String, umgebung.THEMA, LATCHED), [0.0, 0.0]
        self.kippt, self.neigung, self.arm = [], None, None
        self.zeiten, self.wackelt = [], None

    def mitmessen(self):
        """Solange der Greifer wirklich etwas hält: Wie schief steht es?"""
        if self.wackelt is not None:
            self.wackelt()
        if self.gripper_truth.get('gehalten') == 'ziel' and self.truth is not None and self.arm is not None:
            if self.neigung is None:                            # beim Zugreifen stand er senkrecht
                g = self.arm.grasp_point(self.truth)
                self.neigung = -math.asin(max(-1.0, min(1.0, g[2, 2])))
            self.kippt.append(math.degrees(aufrecht.kippt(self.arm, self.truth, self.neigung)[0]))
        else:
            self.neigung = None

    def spin(self, seconds):
        ende = time.monotonic() + 10 * seconds + 10
        bis = self.get_clock().now().nanoseconds + seconds * 1e9
        while self.get_clock().now().nanoseconds < bis and time.monotonic() < ende:
            rclpy.spin_once(self, timeout_sec=0.02)
            self.mitmessen()

    def fahren(self, abstand, hoehe=None, tempo=0.10):
        """Der Roboter fährt gerade, bis die Kante abstand m vor ihm ist. In der Simulation fährt stattdessen die Fläche."""
        ziel = [abstand - self.am_tisch[0], (self.am_tisch[2] if hoehe is None else hoehe) - self.am_tisch[2]]
        von, takt = list(self.steht), 0.05
        n = max(1, int(math.ceil(max(abs(z - v) for z, v in zip(ziel, von)) / (tempo * takt))))
        for i in range(1, n + 1):
            self.steht = [v + (z - v) * i / n for z, v in zip(ziel, von)]
            self.umgebung.publish(String(data=json.dumps(self.steht)))
            self.sensor.werte = [self.am_tisch[0] + self.steht[0], 0.0, self.am_tisch[2] + self.steht[1]]
            self.spin(takt)

    def warten(self, bis, frist=600.0):
        ende = time.monotonic() + frist
        while not bis() and time.monotonic() < ende:
            rclpy.spin_once(self, timeout_sec=0.02)
            self.mitmessen()
        return bis()

    def schicken(self, art, ziel):
        self.schritte_, self.zeiten, self.gemeldet = [], [], [time.monotonic()]
        k = self.klienten[art]
        if not k.wait_for_server(timeout_sec=60.0):
            raise RuntimeError(f'arm/{art} fehlt')
        gesendet = k.send_goal_async(ziel, feedback_callback=lambda m: self._schritt(m.feedback.schritt))
        self.warten(gesendet.done, 20.0)
        return gesendet.result()

    def jetzt(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _schritt(self, name):
        self.gemeldet.append(time.monotonic())
        if name and (not self.zeiten or self.zeiten[-1][0] != name):
            self.schritte_.append(name)
            self.zeiten.append((name, self.jetzt()))

    def laengste_stille(self):
        """So lange kam unterwegs höchstens kein Lebenszeichen vom Arm, s."""
        return max((b - a for a, b in zip(self.gemeldet, self.gemeldet[1:])), default=0.0)

    def dauern(self):
        """So lange dauerte jeder Schritt, s."""
        enden = [t for _, t in self.zeiten[1:]] + [self.jetzt()]
        return ', '.join(f'{name} {ende - beginn:.0f}' for (name, beginn), ende in zip(self.zeiten, enden))

    def ergebnis(self, griff):
        fertig = griff.get_result_async()
        if not self.warten(fertig.done):
            raise RuntimeError('keine Antwort auf den Auftrag')
        e = fertig.result().result.ergebnis
        print(f'         {e.grund}: {e.text} [{WEITER[e.weiter]}, {FAHREN[e.fahren]}, '
              f'{"hält etwas" if e.in_der_hand else "Hand leer"}]', flush=True)
        return fertig.result().status, e

    def auftrag(self, art, ziel):
        return self.ergebnis(self.schicken(art, ziel))

    def abbrechen(self, griff):
        """(Status, Ergebnis, so lange dauerte es bis zum Stand in s)"""
        beginn = self.get_clock().now().nanoseconds
        self.warten(griff.cancel_goal_async().done, 10.0)
        status, e = self.ergebnis(griff)
        return status, e, (self.get_clock().now().nanoseconds - beginn) * 1e-9

    def holen(self, art, x, y, daneben=0.0):
        """Auftrag für den Gegenstand bei x, y im Rahmen des Arms."""
        ziel = Holen.Goal(gegenstand=art.capitalize(), form=art)
        ziel.ort.header.frame_id = flaeche.RAHMEN
        ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z = flaeche.zum_roboter(self.scene, (x + daneben, y, self.scene.table_top_z))
        return ziel

    def steht_still(self, sekunden=1.0):
        a = np.array(self.truth)
        self.spin(sekunden)
        return float(np.degrees(np.abs(np.array(self.truth) - a)).max())


def ganz(c, art, x, y, report):
    """Holen, zurückfahren, Fahrhaltung."""
    print(f'\n{art.capitalize()}: holen und in die Fahrhaltung', flush=True)
    c.kippt, stoesse, eintrag = [], list(c.stoesse), {'fall': f'ganz {art}'}
    c.place(x, y, art)
    c.spin(1.0)
    beginn = c.get_clock().now().nanoseconds
    status, e = c.auftrag('holen', c.holen(art, x, y, 0.02))
    eintrag['holen_s'] = round((c.get_clock().now().nanoseconds - beginn) * 1e-9, 1)
    haelt = c.gripper_truth.get('gehalten') == 'ziel'
    c.ok(status == GoalStatus.STATUS_SUCCEEDED and e.grund == 'gegriffen' and e.fahren == Ergebnis.ZURUECK and e.in_der_hand and haelt,
         f'{art} geholt', f'{eintrag["holen_s"]} s, {e.gewicht_kg:.2f} kg, Schritte in s: {c.dauern()}')
    vorher = np.array(c.truth)
    c.fahren(ZURUECK)
    c.ok(np.degrees(np.abs(np.array(c.truth) - vorher)).max() < 0.2, 'der Arm hält still, während der Roboter zurückfährt')
    beginn = c.get_clock().now().nanoseconds
    status, e = c.auftrag('haltung', Haltung.Goal(haltung=Haltung.Goal.FAHREN))
    eintrag['haltung_s'] = round((c.get_clock().now().nanoseconds - beginn) * 1e-9, 1)
    soll = np.degrees(aufrecht.fahrhaltung(c.neigung or 0.0))
    daneben = float(np.abs(np.degrees(c.truth) - soll).max())
    c.ok(e.grund == 'eingenommen' and e.fahren == Ergebnis.UEBERALL and daneben < 1.5 and c.gripper_truth.get('gehalten') == 'ziel',
         'in der Fahrhaltung', f'{eintrag["haltung_s"]} s, {daneben:.1f} Grad daneben, Neigung {math.degrees(c.neigung or 0):.0f} Grad')
    schief = max(c.kippt, default=0.0)
    c.ok(schief < SCHIEF, 'der Gegenstand blieb senkrecht', f'höchstens {schief:.1f} Grad')
    neu = neue_stoesse(stoesse, c.stoesse)
    c.ok(not neu, 'nichts angestoßen', '; '.join(neu))
    eintrag.update(schief_grad=round(schief, 2), stoesse=neu)
    report['faelle'].append(eintrag)
    return c.failed == 0


def abstellen(c, art, hoehe, report):
    """Zum nächsten Tisch fahren, dort abstellen, wieder wegfahren."""
    print(f'\n{art.capitalize()}: auf eine Fläche von {hoehe:.2f} m abstellen', flush=True)
    c.kippt, stoesse, eintrag = [], list(c.stoesse), {'fall': f'abstellen {art}', 'hoehe': hoehe}
    c.fahren(1.20, tempo=0.5)
    c.fahren(1.20, hoehe, tempo=0.5)
    c.fahren(ZUM_ABSTELLEN, hoehe)
    beginn = c.jetzt()
    status, e = c.auftrag('abstellen', Abstellen.Goal())
    eintrag.update(abstellen_s=round(c.jetzt() - beginn, 1), schritte=c.dauern())
    c.ok(status == GoalStatus.STATUS_SUCCEEDED and e.grund == 'abgestellt' and e.fahren == Ergebnis.UEBERALL and not e.in_der_hand,
         f'{art} abgestellt', f'{eintrag["abstellen_s"]} s, Schritte in s: {eintrag["schritte"]}')
    eintrag['stille_s'] = round(c.laengste_stille(), 1)
    c.ok(eintrag['stille_s'] < 5.0, 'er meldete sich die ganze Zeit', f'höchstens {eintrag["stille_s"]} s lang nicht')
    schief = max(c.kippt, default=0.0)
    c.ok(schief < SCHIEF, 'der Gegenstand blieb senkrecht', f'höchstens {schief:.1f} Grad')
    c.spin(0.5)
    ding, oben = c.objects.get('ziel'), c.scene.table_top_z + c.steht[1]
    kante = c.scene.table_front_x + c.steht[0]
    if ding is not None:
        gemeldet = flaeche.zum_arm(c.scene, (e.ort.point.x, e.ort.point.y, e.ort.point.z))
        daneben = math.dist(ding[2:4], gemeldet[:2])
        c.ok(c.gripper_truth.get('zustaende', {}).get('ziel') == 'steht' and abs(ding[5] - oben) < 0.003, 'er steht auf der Fläche',
             f'{(ding[2] - kante) * 100:.0f} cm hinter der Kante, {(ding[5] - oben) * 1000:.1f} mm darüber')
        c.ok(e.ort.header.frame_id == flaeche.RAHMEN and daneben < 0.015, 'dort, wo der Arm sagt', f'{daneben * 1000:.0f} mm daneben')
        eintrag.update(hinter_der_kante_cm=round((ding[2] - kante) * 100, 1), daneben_mm=round(daneben * 1000, 1))
    ruhe = float(np.degrees(np.abs(np.array(c.truth))).max())
    c.ok(ruhe < 2.0, 'der Arm hängt wieder', f'{ruhe:.1f} Grad')
    c.fahren(ZURUECK, hoehe)
    neu = neue_stoesse(stoesse, c.stoesse)
    c.ok(not neu, 'nichts angestoßen', '; '.join(neu))
    eintrag.update(schief_grad=round(schief, 2), stoesse=neu)
    report['faelle'].append(eintrag)


def stoerungen(c, art, hoehe, report):
    """Zu nah heran, kein Platz, zweimal zurückgenommen: Jedes Mal behält er den Gegenstand und kommt zurück in die Fahrhaltung."""
    print(f'\n{art.capitalize()}: beim Abstellen auf {hoehe:.2f} m geht etwas schief', flush=True)
    c.kippt, stoesse, eintrag = [], list(c.stoesse), {'fall': f'Störungen {art}', 'hoehe': hoehe}

    def in_fahrhaltung():
        soll = np.degrees(aufrecht.fahrhaltung(c.neigung or 0.0))
        return float(np.abs(np.degrees(c.truth) - soll).max()) < 1.5 and c.gripper_truth.get('gehalten') == 'ziel'
    c.fahren(1.20, tempo=0.5)
    c.fahren(1.20, hoehe, tempo=0.5)
    c.fahren(0.365, hoehe)
    _, e = c.auftrag('abstellen', Abstellen.Goal())
    c.ok(e.grund == 'zu_nah' and e.fahren == Ergebnis.UEBERALL and in_fahrhaltung(), 'zu nah an der Kante: Er bewegt sich gar nicht erst')
    c.fahren(ZUM_ABSTELLEN, hoehe)
    ziel = Abstellen.Goal(umkreis=0.02)                         # genau dort steht schon etwas, sonst sucht er vergeblich zu tief
    dort = next(((d.x, d.y) for d in umgebung.vorhanden() if hasattr(d, 'radius') and d.x < c.scene.table_front_x + 0.20
                 and abs(d.y + 0.05) < 0.12), (c.scene.table_front_x + 0.30, -0.05))
    ziel.ort.header.frame_id = flaeche.RAHMEN
    ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z = flaeche.zum_roboter(c.scene, (dort[0] + c.steht[0], dort[1], c.scene.table_top_z + c.steht[1]))
    _, e = c.auftrag('abstellen', ziel)
    c.ok(e.grund in ('kein_platz', 'nicht_erreichbar') and e.fahren == Ergebnis.UEBERALL and e.in_der_hand and in_fahrhaltung(),
         'kein Platz, wo er hin soll: zurück in die Fahrhaltung', c.dauern())
    for schritt, sekunden in (('umsehen', 45.0), ('absetzen', 3.0)):
        griff = c.schicken('abstellen', Abstellen.Goal())
        if not c.ok(c.warten(lambda: nach(schritt, sekunden)(c)), f'zurückgenommen {sekunden:.0f} s nach „{schritt}“', c.dauern()):
            return
        hielt = c.gripper_truth.get('gehalten') == 'ziel'
        status, e, dauer = c.abbrechen(griff)
        haelt = c.gripper_truth.get('gehalten') == 'ziel'
        c.ok(status == GoalStatus.STATUS_CANCELED and e.grund == 'abgebrochen' and e.in_der_hand == haelt == hielt, 'er behält, was er hat',
             f'Antwort nach {dauer:.1f} s')
        c.ok(c.steht_still() < 0.2, 'der Arm steht')
        _, e = c.auftrag('haltung', Haltung.Goal())
        c.ok(e.grund == 'eingenommen' and e.fahren == Ergebnis.UEBERALL and in_fahrhaltung(), 'danach zurück in die Fahrhaltung')
    schief = max(c.kippt, default=0.0)
    c.ok(schief < SCHIEF, 'der Gegenstand blieb senkrecht', f'höchstens {schief:.1f} Grad')
    neu = neue_stoesse(stoesse, c.stoesse)
    c.ok(not neu, 'nichts angestoßen', '; '.join(neu))
    eintrag.update(schief_grad=round(schief, 2), stoesse=neu)
    report['faelle'].append(eintrag)


def neustart(c, art, report):
    """Das Programm des Arms fällt aus, während er den Gegenstand trägt. Danach weiß es noch, was er hält."""
    print(f'\n{art.capitalize()}: das Programm des Arms fällt aus und startet neu', flush=True)
    c.kippt, c.stand = [], {}
    subprocess.run(['pkill', '-KILL', '-f', 'lib/roboterarm_auftrag/arm'], check=False)
    beginn = time.monotonic()
    c.warten(lambda: c.stand.get('gegenstand') == art.capitalize() and c.stand.get('fahren') == 'ueberall', 60.0)
    dauer = time.monotonic() - beginn
    c.ok(c.stand.get('gegenstand') == art.capitalize() and c.stand.get('in_der_hand') is True and c.stand.get('fahren') == 'ueberall',
         'danach weiß er noch, was er hält', f'nach {dauer:.0f} s: {c.stand}')
    c.ok(c.gripper_truth.get('gehalten') == 'ziel' and c.steht_still() < 0.2, 'der Arm steht, der Gegenstand ist im Greifer')
    report['faelle'].append({'fall': f'Neustart {art}', 'wieder_da_s': round(dauer, 1)})


def abbruch(c, art, x, y, wann, report):
    """Der Roboter nimmt den Auftrag zurück, sobald wann(c) stimmt. Der Arm hält an, und die Haltung danach gelingt."""
    name, bedingung = wann
    print(f'\nAbbruch {name}', flush=True)
    c.kippt, stoesse, eintrag = [], list(c.stoesse), {'fall': f'Abbruch {name}'}
    c.fahren(c.am_tisch[0], tempo=1.0)
    c.place(x, y, art)
    c.spin(1.0)
    griff = c.schicken('holen', c.holen(art, x, y, 0.02))
    if not c.ok(c.warten(lambda: bedingung(c)), 'so weit kam er', c.dauern()):
        return
    hielt = c.gripper_truth.get('gehalten') == 'ziel'
    status, e, dauer = c.abbrechen(griff)
    haelt = c.gripper_truth.get('gehalten') == 'ziel'
    c.ok(status == GoalStatus.STATUS_CANCELED and e.grund == 'abgebrochen' and e.in_der_hand == haelt and haelt >= hielt,
         'abgebrochen, und er behält, was er hat', f'{"hält" if haelt else "nichts in der Hand"}, Antwort nach {dauer:.1f} s')
    still = c.steht_still()
    c.ok(still < 0.2, 'der Arm steht', f'{still:.2f} Grad in 1 s')
    status, e = c.auftrag('haltung', Haltung.Goal())
    if haelt:                                                   # noch am Tisch: erst nur so, dass der Roboter wegfahren darf
        c.ok(e.grund == 'zu_nah' and e.fahren == Ergebnis.ZURUECK and e.in_der_hand, 'er macht sich bereit zum Wegfahren')
        c.fahren(ZURUECK)
        status, e = c.auftrag('haltung', Haltung.Goal())
    c.ok(e.grund == 'eingenommen' and e.fahren == Ergebnis.UEBERALL and e.in_der_hand == haelt
         and (c.gripper_truth.get('gehalten') == 'ziel') == haelt, 'danach findet er in die Haltung zum Fahren')
    schief = max(c.kippt, default=0.0)
    c.ok(schief < SCHIEF, 'der Gegenstand blieb senkrecht', f'höchstens {schief:.1f} Grad')
    neu = neue_stoesse(stoesse, c.stoesse)
    c.ok(not neu, 'nichts angestoßen', '; '.join(neu))
    eintrag.update(antwort_s=round(dauer, 1), haelt=haelt, schief_grad=round(schief, 2), stoesse=neu)
    report['faelle'].append(eintrag)


def waechter_senkt(c, ursache, art, x, y, hoehe, wann, report):
    """Der Wächter legt den Arm mitten in einem Auftrag ab: Der Akku bricht ohne Warnung ein (akku), oder ein Motor wird zu heiß (hitze).

    Das Programm gibt dann auf und sagt warum. Ab dem Augenblick dürfen die Finger nicht mehr aufgehen: Der Arm steht nicht mehr, wo er
    abstellen sollte. Den Akku merkt der Wächter erst nach 5 s, die Hitze in einer.
    """
    name, schritt, bedingung = wann
    print(f'\nDer Wächter senkt den Arm ab ({ursache}), {name}', flush=True)
    stellen = {n: c.create_publisher(Float64, f'sim/{n}', 1) for n in ('spannung', 'temperatur')}
    if schritt in ('absetzen', 'hinfahren'):                    # dafür muss er erst etwas haben
        if not ganz(c, art, x, y, report):
            return
        c.fahren(ZUM_ABSTELLEN, hoehe)
        auftrag, ziel = 'abstellen', Abstellen.Goal()
    else:
        c.fahren(c.am_tisch[0], tempo=1.0)
        c.place(x, y, art)
        c.spin(1.0)
        auftrag, ziel = 'holen', c.holen(art, x, y, 0.02)
    stoesse, griff = list(c.stoesse), c.schicken(auftrag, ziel)
    if not c.ok(c.warten(lambda: bedingung(c)), 'so weit kam er', c.dauern()):
        return
    beginn, verlauf = time.monotonic(), []                      # (s, Stufe des Wächters, hält der Greifer wirklich etwas?), bei jedem Wechsel
    weite = []                                                  # m, so weit sind die Finger wirklich offen, ab dem Absenken

    def mitsehen():
        jetzt = c.waechter.get('zustand'), c.gripper_truth.get('gehalten') == 'ziel'
        if jetzt[0] in ('senkt', 'aus') and c.gripper_truth.get('oeffnung_m') is not None:
            weite.append(c.gripper_truth['oeffnung_m'])
        if not verlauf or verlauf[-1][1:] != jetzt:
            verlauf.append((round(time.monotonic() - beginn, 1), *jetzt))
    c.wackelt = mitsehen                                        # läuft bei jedem Umlauf mit
    stellen['spannung' if ursache == 'akku' else 'temperatur'].publish(Float64(data=32.0 if ursache == 'akku' else 95.0))
    status, e = c.ergebnis(griff)
    dauer = time.monotonic() - beginn
    c.warten(lambda: c.waechter.get('zustand') == 'aus' or c.waechter.get('liegt_auf'), 40.0)
    c.wackelt, w = None, c.waechter
    gesenkt = next((n for n, (_, stufe, _) in enumerate(verlauf) if stufe == 'senkt'), None)
    if not c.ok(gesenkt is not None, 'der Wächter senkt ab', str(verlauf)):
        return
    hielt = verlauf[gesenkt][2]
    grund, wort = ('akku_leer', 'Akku') if ursache == 'akku' else ('stoerung', '95 °C')
    c.ok(status == GoalStatus.STATUS_ABORTED and e.grund == grund and e.weiter == Ergebnis.PERSON and wort in e.text
         and e.fahren == Ergebnis.STEHEN and e.in_der_hand == hielt, 'das Programm gibt auf und sagt warum', f'nach {dauer:.0f} s')
    c.ok(w.get('zustand') == 'aus' or w.get('liegt_auf'), 'der Arm hängt oder liegt auf', f"{w.get('zustand')}, liegt auf: "
         f"{w.get('liegt_auf')}, {np.degrees(c.truth).round()}")
    if hielt:                                                   # eine Fingerkuppe verliert beim Sinken manchmal für einen Rechenschritt den Kontakt
        auf = 1000.0 * (max(weite) - weite[0])
        c.ok(auf < 2.0 and verlauf[-1][2], 'die Finger blieben dabei zu, und er hält ihn noch', f'höchstens {auf:.1f} mm weiter offen, {verlauf}')
    else:
        c.ok(not any(v[2] for v in verlauf), 'in der Hand hatte er nichts', str(verlauf))
    neu = neue_stoesse(stoesse, c.stoesse)
    print(f'         berührt beim Absinken: {"; ".join(neu) or "nichts"}', flush=True)
    report['faelle'].append({'fall': f'Wächter senkt ab, {ursache} {name}', 'antwort_s': round(dauer, 1), 'hielt': hielt,
                             'verlauf': verlauf, 'stoesse': neu})


def nach(schritt, sekunden):
    """Bedingung: so viele Sekunden, nachdem dieser Schritt begann."""
    def stimmt(c):
        beginn = next((t for name, t in c.zeiten if name == schritt), None)
        return beginn is not None and c.jetzt() - beginn >= sekunden
    return stimmt


def main():
    parser = argparse.ArgumentParser(description='Aufträge an den Arm (D5) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--arten', type=lambda t: t.split(','), default=['dose'])
    parser.add_argument('--hoehen', type=lambda t: [float(v) for v in t.split(',')], default=[0.80],
                        help='so hoch ist die Fläche, auf die er jeweils abstellt, m')
    parser.add_argument('--abbruch', help='statt eines ganzen Auftrags: Schritt und Sekunden danach, zum Beispiel tragen:2.5')
    parser.add_argument('--stoerungen', action='store_true', help='vor dem Abstellen geht erst einiges schief')
    parser.add_argument('--neustart', action='store_true', help='mit dem Gegenstand in der Hand fällt das Programm des Arms aus')
    parser.add_argument('--wackelkontakt', action='store_true', help='beim Zugreifen und beim Loslassen ist das USB-Kabel des Greifers kurz ab')
    parser.add_argument('--senkt', help='statt eines ganzen Auftrags: Ursache (akku, hitze), Schritt und Sekunden danach, zum Beispiel '
                                        'hitze:absetzen:0.5. „hinfahren“ und „absetzen“ meinen das Abstellen, alles andere das Holen')
    args = parser.parse_args()
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Roboter()
    world = kuenstlich.World()
    c.arm, c.scene = world.arm, world.scene
    planer = Planer(c)
    looker = Looker(c, planer, world)
    report = {'faelle': []}
    sc = world.scene
    c.am_tisch = [sc.table_front_x + sc.foot[0], 0.0, sc.table_top_z - sc.floor_z]
    c.sensor.werte = list(c.am_tisch)
    c.sensor.platz = (0.80, -0.80, -0.55)
    bereit_machen(c, looker, planer)
    ort = sc.table_front_x + 0.10, -0.05
    if args.wackelkontakt:
        c.wackelt = Wackelkontakt(c)
    if args.abbruch:
        schritt, sekunden = args.abbruch.split(':')
        abbruch(c, args.arten[0], *ort, (f'{sekunden} s nach „{schritt}“', nach(schritt, float(sekunden))), report)
    elif args.senkt:
        ursache, schritt, sekunden = args.senkt.split(':')
        waechter_senkt(c, ursache, args.arten[0], *ort, args.hoehen[0],
                       (f'{sekunden} s nach „{schritt}“', schritt, nach(schritt, float(sekunden))), report)
    else:
        for art, hoehe in zip(args.arten, args.hoehen):
            c.fahren(c.am_tisch[0], tempo=1.0)
            if not ganz(c, art, *ort, report):
                break
            if args.neustart:
                neustart(c, art, report)
            if args.stoerungen:
                stoerungen(c, art, hoehe, report)
            abstellen(c, art, hoehe, report)
    if c.wackelt is not None:
        c.ok(c.wackelt.ab == ['greifen', 'absetzen'], 'das USB-Kabel war zweimal mitten in der Fahrt ab', f'je {LUECKE_S} s bei {c.wackelt.ab}')
    report['bestanden'] = c.failed == 0
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if args.ergebnis:
        Path(args.ergebnis).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
