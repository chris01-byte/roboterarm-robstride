#!/usr/bin/env python3
"""Ablaufprüfung erster Griff in der Simulation (C5, Stufe „gerechnet“).

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup greifen_sim.launch.py

Eine Dose steht an einem Platz. Zehnmal von Ruhe aus: umsehen, bis der Weg zum Griff
bekannt ist, dabei nachmessen, Vorgriff, öffnen, gerade zustellen, mit Kraftgrenze
schließen, 30 mm anheben, wiegen, prüfen, tragen, zurück, absetzen,
öffnen, zurückziehen, Ruhe. Die Dose bleibt stehen, wo der Arm sie abstellt. Die
nächste Runde bekommt die Stelle wie von der OAK, 1 bis 3 cm daneben, und misst neu.

Danach die Fehlerfälle: die Dose ist vor dem Schließen weg, die Dose rutscht nach dem
Anheben heraus, eine Schachtel ist zu schwer, und beim Tragen fallen USB-Kabel und Strom
des Greifers aus. Die ersten beiden enden im Halt, die Schachtel stellt der Arm gleich
wieder ab. Danach geht er in Ruhe. Jedes Ergebnis steht mit einem Satz für die Person auf
arm/griff (contracts/griff.md).

Die ganze Zeit hört das Skript auf arm/frei (contracts/frei.md) und rechnet nach: Meldete der
Wächter den Arm als frei, war dann wirklich rundherum Luft?

Freigaben von Arm und Greifer gibt das Skript wie eine anwesende Person. Zum Ausprobieren reicht --runden 1.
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
from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from roboterarm_nachmessen import kuenstlich
from roboterarm_nachmessen.ablauf import ABSTAND, Looker
from roboterarm_planning import flaeche, gewicht, griff, griffablauf, griffmeldung, szene
from roboterarm_planning.planer import Planer
from roboterarm_planning.pruefung import clearances, held_surface
from roboterarm_robstride import joints, netz
from roboterarm_sim import uhr

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
RUHE = griffablauf.RUHE
ROUNDS = 10
FORCE = 20.0            # N je Finger
LIFT = 0.03             # C5: 30 mm anheben
SPARE = 0.020           # so viel weiter als die Dose öffnet der Greifer vor dem Zustellen
SCHWER = 1.2            # der zu schwere Gegenstand, kg. Erlaubt sind 0,85
SCHWER_ART = 'schachtel'        # eine glatte Dose halten die Silikonbacken bei 20 N nur bis 1,02 kg (greifer.yaml), sie
                                # rutscht heraus, bevor der Arm sie wiegt
GRENZEN = [j.limit_torque * j.gear_ratio for j in joints.load().joints]     # Momentgrenze je Gelenk, Nm
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SUCCEEDED, ABORTED = 4, 6
FAELLE = ('weg', 'verloren', 'zu_schwer', 'usb')
LUFT_FREI = 0.003       # m: 1 cm ist geplant, der Arm hängt bis 5,5 mm durch


class Check(Node):
    def __init__(self, name='ablauf_greifen'):
        super().__init__(name)
        self.failed = 0
        self.fehler = []            # Text jeder fehlgeschlagenen Prüfung
        self.truth = None
        self.objects = {}
        self.gripper_truth = {}
        self.status = {}
        self.create_subscription(JointState, 'sim/joint_states', lambda m: setattr(
            self, 'truth', np.array([m.position[m.name.index(n)] for n in JOINTS])), 10)
        self.create_subscription(String, 'sim/gegenstaende', self._on_objects, LATCHED)
        self.create_subscription(String, 'sim/greifer', lambda m: setattr(self, 'gripper_truth', json.loads(m.data)), 10)
        self.create_subscription(String, 'greifer/status', lambda m: setattr(self, 'status', json.loads(m.data)), 10)
        self.place_pub = self.create_publisher(String, 'sim/gegenstaende_setzen', LATCHED)
        self.gripper = ActionClient(self, GripperCommand, 'greifer/greifen')
        self.griffmeldung, self.gemeldet = griffmeldung.Griffmeldung(self), None
        self.gelesen = None                                   # die letzte Meldung, wie Roboter und App sie bekommen
        self.create_subscription(String, griffmeldung.THEMA, lambda m: setattr(self, 'gelesen', json.loads(m.data)), LATCHED)
        self.clients_ = {}
        self.frei, self.schritte = [], []                     # [(Zeit, frei, wahre Winkel, was er hält)], [(Zeit, Schritt)]
        self.in_der_hand, self.fremdes = (), []               # und was sonst noch dort steht, wovon der Arm nichts weiß
        self.create_subscription(Bool, 'arm/frei', self._on_frei, 50)
        self.gleichtakt = uhr.folge_simulationsuhr(self)      # Arm im Gleichtakt; der Greifer läuft nach der Wanduhr

    def _on_objects(self, msg):
        self.objects = {o[1]: o for o in json.loads(msg.data)}

    def call(self, srv_type, name, request, timeout=30.0):
        client = self.clients_.setdefault(name, self.create_client(srv_type, name))
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Dienst {name} fehlt')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()

    def _on_frei(self, msg):
        if self.truth is not None:
            self.frei.append((time.monotonic(), msg.data, self.truth, self.in_der_hand))

    def frei_nachrechnen(self, looker, ding):
        """War immer Luft, wenn der Wächter seit dem letzten Mal „frei“ meldete? ding: der Gegenstand. (Anteil der Zeit, mm)."""
        proben, schritte, self.frei, self.schritte = self.frei, self.schritte, [], []
        eng, wo, teile = math.inf, '', {}
        for zeit, frei, q, gehalten in proben:
            schritt = next((text for ende, text in schritte if ende >= zeit), 'danach')
            teile.setdefault(schritt, []).append(frei)
            if frei:
                nah = clearances(looker.world.geometry, looker.ohne_karte(), JOINTS, q, 0.03, skip=looker.skip, attached=gehalten,
                                 extra=self.fremdes + ([] if gehalten else [ding]))
                if nah and min(nah.values()) < eng:
                    (glied, was), eng = min(nah.items(), key=lambda n: n[1])
                    wo = f'{glied} vor {was} bei „{schritt}“'
        anteil = np.mean([p[1] for p in proben]) if proben else 0.0
        print('         frei: ' + ', '.join(f'{text} {100 * np.mean(v):.0f} %' for text, v in teile.items()), flush=True)
        self.ok(eng >= LUFT_FREI and anteil > 0.0, 'frei gemeldet nur mit Luft rundherum',
                f'{100 * anteil:.0f} % der Zeit frei, am engsten ' + (f'{eng * 1000:.1f} mm, {wo}' if wo else 'über 30 mm'))
        self.spin(0.2)                                          # das dauert Sekunden, danach muss die Uhr erst aufholen
        return round(float(anteil), 3), None if eng == math.inf else round(eng * 1000, 1)

    def ok(self, condition, text, detail=''):
        self.schritte.append((time.monotonic(), text))
        if not condition:
            self.failed += 1
            self.fehler.append(text + (f' [{detail}]' if detail else ''))
        print(('  ok     ' if condition else '  FEHLER ') + text + (f'  [{detail}]' if detail else ''), flush=True)
        return condition

    def release_arm(self):
        a = self.call(SetBool, 'arm/freigeben', SetBool.Request(data=True)).success      # über den Wächter (A4)
        self.spin(1.0)
        request = SwitchController.Request(activate_controllers=['arm_controller'],
                                           strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        return a and self.call(SwitchController, 'controller_manager/switch_controller', request).ok

    def controller_state(self, name):
        result = self.call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        return next((c.state for c in result.controller if c.name == name), 'fehlt')

    def grip(self, position, effort, timeout=40.0):
        """Greifer-Aktion: (Status, Ergebnis)."""
        if not self.gripper.wait_for_server(timeout_sec=10.0):
            return None, None
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = float(position), float(effort)
        sent = self.gripper.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return None, None
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done, timeout_sec=timeout)
        if not done.done():
            return None, None
        return done.result().status, done.result().result

    def place(self, x, y, art='dose', gier=0.0, kg=None):
        self.place_pub.publish(String(data=json.dumps([[art, 'ziel', x, y, gier] + ([] if kg is None else [None, kg])])))

    def melden(self, ergebnis, art, gewogen=None, ort=None):
        self.gemeldet = self.griffmeldung.melden(ergebnis, art.capitalize(), gewogen, ort)

    def nothalt_in(self, seconds):
        """Not-Halt: trennt nach so vielen Sekunden den Motorstrom, auch während das Skript auf eine Fahrt wartet."""
        strom = self.clients_.setdefault('sim/strom', self.create_client(SetBool, 'sim/strom'))
        if not strom.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('Dienst sim/strom fehlt')

        def aus():
            timer.cancel()
            strom.call_async(SetBool.Request(data=False))
        timer = self.create_timer(seconds, aus)

    def spin(self, seconds):
        uhr.warte(self, seconds)


def mit_text(ergebnis, text):
    """(ging es, Einzelheit) von Looker als Eintrag für Checks.ok."""
    return ergebnis[0], text, ergebnis[1]


def koerper(world, c, art='dose'):
    """Der Gegenstand, wo er wirklich steht, als Körper."""
    spec, (_, _, x, y, gier, *_) = world.cfg['gegenstaende'][art], c.objects['ziel']
    mitte = x, y, world.scene.table_top_z + spec['hoehe'] / 2
    if 'durchmesser' in spec:
        return szene.Cylinder('ziel', mitte, spec['durchmesser'] / 2, spec['hoehe'])
    return szene.Box('ziel', mitte, (spec['tiefe'], spec['breite'], spec['hoehe']), gier)


def across(world, q, xy):
    """Versatz der Dose zur Mitte zwischen den Pads, quer zu den Backen, m."""
    g = world.arm.grasp_point(q)
    u = g[:3, 1].copy()
    u[2] = 0.0
    u /= np.linalg.norm(u)
    return float((np.asarray(xy) - g[:2, 3]) @ u[:2])


def between_the_jaws(world, art, grasp):
    """So weit offen dürfen die Backen im Griff stehen, m: (kleinstes, größtes Maß), je 2 mm Spielraum.

    Eine Schachtel dreht sich beim Schließen gerade oder bleibt schräg im Griff, dann ist sie etwas breiter.
    """
    spec = world.cfg['gegenstaende'][art]
    if 'durchmesser' in spec:
        return spec['durchmesser'] - 0.002, spec['durchmesser'] + 0.002
    side = min((spec['tiefe'], spec['breite']), key=lambda s: abs(s - grasp.side))
    return side - 0.002, max(side, grasp.width) + 0.002


def one_round(c, looker, planer, world, hint, entry, scene, ctx, fault=None, art='dose', genau=None):
    """Ein ganzer Griff. scene: Körper, die gerade in MoveIt stehen. ctx: was der Rückweg wissen muss. genau: siehe ein_griff.

    fault: 'weg' (vor dem Schließen verschwunden), 'verloren' (rutscht nach dem Anheben heraus), 'nothalt' (Motorstrom weg,
    während der Arm anhebt) oder 'usb' (Kabel und Strom des Greifers fallen beim Tragen aus, der Griff muss trotzdem gelingen).

    Gibt True zurück, wenn alles bestand, beim Fehlerfall dessen Namen und 'zu_schwer', wenn der Arm den Gegenstand wieder
    abgestellt hat. Was daraus wurde, steht danach auf arm/griff.
    """
    c.gemeldet = None
    try:
        return _griff(c, looker, planer, world, hint, entry, scene, ctx, fault, art, genau)
    finally:
        if c.gemeldet is None:
            c.melden(griffmeldung.ABGEBROCHEN, art)


def _griff(c, looker, planer, world, hint, entry, scene, ctx, fault, art, genau):
    name, start = art.capitalize(), np.array(c.objects['ziel'][2:4])
    looker.spin(1.0)
    try:
        fund = looker.umsehen(hint, art, LIFT, genau)
    except flaeche.Unbrauchbar as grund:
        c.ok(False, 'die Handkamera sieht die Fläche dort, wo sie gemessen wurde', str(grund))
        return False
    entry.update(blicke=fund.blicke, ungesehen=fund.unbekannt)
    if not c.ok(fund.messung is not None, 'umgesehen und gefunden', fund.grund or f'{fund.blicke} Blicke'):
        c.melden(fund.meldung, art, ort=fund.ort(world.scene))
        return False
    second, table = fund.messung, world.scene.table_top_z
    err = float(np.linalg.norm(second.center[:2] - start))
    entry.update(messung_mm=round(err * 1000, 2), breite_gemessen_mm=round(second.width * 1000, 1))
    if not c.ok(fund.plan, 'den Weg zu einem Griff gesehen und geplant', fund.grund):
        c.melden(fund.meldung, art, ort=fund.ort(world.scene))
        return False
    c.ok(err < 0.005, 'Lage auf 5 mm', f'{err * 1000:.2f} mm, Breite {second.width * 1000:.1f} mm')     # von weitem ungenauer

    target, out = fund.ziel, fund.plan
    scene[:] = [target]
    grip_z = table + griff.grip_height(second.height)
    g = out.grasp
    ctx['g'] = g
    steps = dict(out.steps)
    ok, text = looker.run(steps['Vorgriff'], extra=[target])
    if not c.ok(ok, 'Vorgriff angefahren', text):
        return False
    looker.spin(1.0)
    c.ok(*mit_text(looker.nachstellen(steps['Vorgriff'].end), 'gegen den Durchhang nachgestellt'))
    looker.spin(0.5)

    c.ok(looker.arbeitet(), 'ab hier arbeitet der Arm')             # die Platine weiß es, bevor er dem Gegenstand nahe kommt
    across_jaws = g.width or second.width
    entry.update(greifer_dreh_deg=round(g.yaw_deg), greifer_neig_deg=g.pitch_deg)
    wide = min(across_jaws + SPARE, 0.085)
    status, res = c.grip(wide, 0.0)
    if not c.ok(status == SUCCEEDED, 'Greifer geöffnet', f'{res.position * 1000:.1f} mm' if res else 'keine Antwort'):
        return False
    planer.allow('ziel', 'arm_link6', True)
    ctx['near'] = True
    # Die geraden Stücke fährt er genau so, wie sie vor dem Griff geplant und geprüft wurden. Neu geplant säße der Gegenstand
    # um Bruchteile eines mm anders im Greifer, und zwischen anderen Dingen lehnte MoveIt den Weg nach oben manchmal ab.
    ok, text = looker.run(steps['Anfahrt'], extra=[target], skip={('arm_link6', 'ziel')})
    if not c.ok(ok, 'gerade zugestellt', text):
        return False
    looker.spin(1.0)
    entry['griff_daneben_mm'] = round(math.dist(world.arm.grasp_point(c.truth)[:3, 3], g.position) * 1000, 1)
    leer = looker.stand()                                       # für das Wiegen, noch ohne Gegenstand
    before = np.array(c.objects['ziel'][2:4])
    offset = across(world, c.truth, before)
    entry['versatz_quer_mm'] = round(offset * 1000, 2)
    entry['angestossen_mm'] = round(float(np.linalg.norm(before - start)) * 1000, 2)

    if fault == 'weg':
        c.place(0.0, 2.0, art)                                  # der Gegenstand ist plötzlich weg
        c.spin(0.5)
    status, res = c.grip(across_jaws, FORCE)
    if fault == 'weg':
        c.ok(status == ABORTED and res is not None and not res.stalled, 'leerer Griff erkannt',
             f'Öffnung {res.position * 1000:.1f} mm' if res else 'keine Antwort')
        c.melden(griffmeldung.LEER, art)
        return 'weg'
    gripped = status == SUCCEEDED and res is not None and res.stalled
    detail = f'Breite {res.position * 1000:.1f} mm, Kraft {res.effort:.1f} N' if res else 'keine Antwort'
    if not c.ok(gripped, 'mit Kraftgrenze geschlossen', detail):
        return False
    c.spin(0.5)
    after = np.array(c.objects['ziel'][2:4])
    entry.update(breite_mm=round(res.position * 1000, 1), kraft_n=round(res.effort, 1),
                 zentriert_mm=round(float(np.linalg.norm(after - before)) * 1000, 2))
    low, high = between_the_jaws(world, art, g)
    c.ok(entry['griff_daneben_mm'] < 3.0, 'Greifpunkt auf 3 mm wie geplant', f"{entry['griff_daneben_mm']} mm")
    c.ok(low <= res.position <= high and abs(res.effort - FORCE) <= 0.15 * FORCE, 'Breite und Kraft',
         f'{res.position * 1000:.1f} mm bei {low * 1000 + 2:.0f}{f" bis {high * 1000 - 2:.0f}" if high - low > 0.0041 else ""} mm, '
         f'{res.effort:.1f} N bei {FORCE:.0f} N, '
         f'{name} um {entry["zentriert_mm"]:.1f} mm zur Mitte geschoben')

    planer.attach('ziel')
    scene.clear()
    # Der Gegenstand wandert jetzt mit dem Greifer. MoveIt plant mit ihm, die eigene Prüfung prüft ihn ebenso mit.
    carried = [('arm_grasp_point', 'ziel_gehalten', held_surface(target, grip_z - table, pitch=math.radians(g.pitch_deg)))]
    c.in_der_hand = carried
    on_table = {('ziel_gehalten', 'tisch')}           # nur beim Anheben und Absetzen darf er den Tisch berühren
    lift = steps['Anheben']
    if fault == 'nothalt':
        c.nothalt_in(0.5 * lift.duration if lift.ok else 0.1)       # mitten in der Fahrt
    ok, text = looker.run(lift, skip=on_table, attached=carried)
    if fault == 'nothalt':
        return False if ok else 'nothalt'
    c.spin(1.0)
    waage = gewicht.Waage(world.arm, GRENZEN)
    try:
        voll = looker.stand()
        gewogen = waage.wiegen(leer, voll)
    except gewicht.NichtGewogen as grund:
        c.ok(False, 'gewogen', str(grund))
        abstellen(c, looker, planer, scene, ctx, target, carried, wide, art, lift)
        return False
    entry['gewicht_kg'] = round(gewogen.kg, 3)
    if gewogen.zu_schwer:                                       # auch wenn die Fahrt nach oben deshalb abbrach
        print(f'         Zu schwer: {gewogen.kg:.2f} kg{" oder mehr" if gewogen.mindestens else ""}, der Arm stellt '
              'es wieder ab.', flush=True)
        steht = abstellen(c, looker, planer, scene, ctx, target, carried, wide, art, lift)
        c.melden(griffmeldung.ZU_SCHWER if steht else griffmeldung.ABGEBROCHEN, art, gewogen)
        entry['versetzt_mm'] = round(float(np.linalg.norm(np.array(c.objects['ziel'][2:4]) - start)) * 1000, 2)
        return 'zu_schwer' if steht else False
    if not c.ok(ok, '30 mm angehoben', text):
        return False
    if fault == 'verloren':
        c.call(Trigger, 'sim/greifer/verlieren', Trigger.Request())
        end = time.time() + 3.0
        while time.time() < end and not c.status.get('verloren'):
            c.spin(0.1)
        c.ok(bool(c.status.get('verloren')), 'Verlust erkannt, Halt', 'die Finger schließen weiter')
        c.melden(griffmeldung.VERLOREN, art)
        c.in_der_hand = ()
        planer.detach('ziel')
        planer.remove(['ziel'])
        return 'verloren'
    # Mit der Last hängt der Arm weiter durch. Nachstellen wie am Vorgriff, und beim Tragen so viel mehr Abstand halten:
    # Auf freien Fahrten läuft der Vorhalt aus, und er hängt an ihrem Ende wieder ganz durch.
    durchhang = waage.durchhang(planer.reference() or lift.end, voll.winkel)
    ok, text = looker.nachstellen(lift.end, voll.winkel)
    if not c.ok(ok, 'gegen den Durchhang mit Last nachgestellt', f'{durchhang * 1000:.1f} mm, {text}'):
        return False
    c.spin(0.5)
    abstand = max(ABSTAND, durchhang + 0.005)
    lifted = c.objects['ziel'][5] - world.scene.table_top_z
    held = c.status.get('haelt') is True and c.gripper_truth.get('gehalten') == 'ziel'
    entry['angehoben_mm'] = round(lifted * 1000, 1)
    if not c.ok(held and lifted > 0.02, f'{name} im Greifer',
                f'{lifted * 1000:.1f} mm über dem Tisch, gewogen {gewogen.kg:.2f} kg'):
        return False
    c.melden(griffmeldung.GEGRIFFEN, art, gewogen)

    am_tisch, text = looker.tragen_am_tisch(carried, margin=abstand)
    entry['am_tisch'], dort = am_tisch, griffablauf.TRAGEN_AM_TISCH
    if am_tisch:
        c.ok(True, 'Tragen am Tisch', text)
    else:                                                       # über einer Küchenzeile oder zwischen anderen Dingen
        print(f'         Nicht nach „Tragen am Tisch“: {text}.', flush=True)
        hoch = steps['Halten']
        ok, text = looker.run(hoch, attached=carried)
        if not c.ok(ok, 'still über der Fläche gehalten', text):
            return False
        dort = hoch.end
    c.spin(1.0)
    # So fährt der Roboter gerade zurück. Dabei zählt, wo der Arm mit der Last wirklich steht, nicht wo er stehen soll.
    c.ok(*mit_text(looker.nachstellen(dort, looker.stand().winkel), 'zum Wegfahren genau dort, wo Platz ist'))
    c.spin(0.5)
    soll, ist = (world.arm.grasp_point(q)[:3, 3] for q in (dort, c.truth))
    entry['weg_daneben_mm'] = round(float(np.linalg.norm(ist - soll)) * 1000, 1)
    c.ok(entry['weg_daneben_mm'] < 3.0, 'er steht auch mit Last auf 3 mm dort', f"{entry['weg_daneben_mm']} mm")
    if not am_tisch:                                            # nach drive() sagt er es von selbst
        looker.frei_hier(attached=carried)
    c.spin(0.5)
    entry['beim_wegfahren_frei'] = frei = bool(c.frei and c.frei[-1][1])
    print(f'         Fährt der Roboter jetzt weg, ist der Arm {"frei" if frei else "nicht frei, um ihn herum ist es zu eng"}.', flush=True)
    c.ok(c.status.get('haelt') is True and c.gripper_truth.get('gehalten') == 'ziel', 'hält beim Tragen')
    if fault == 'usb' and not aussetzer(c):
        return False

    ok, text = looker.drive_back()                              # er stellt ihn wieder hin, wo er stand
    if not c.ok(ok, 'zurück über den Platz', text):
        return False
    c.spin(1.0)
    c.ok(*mit_text(looker.nachstellen(lift.end, looker.stand().winkel), 'dort noch einmal nachgestellt'))
    if not abstellen(c, looker, planer, scene, ctx, target, carried, wide, art):
        return False
    entry['versetzt_mm'] = round(float(np.linalg.norm(np.array(c.objects['ziel'][2:4]) - start)) * 1000, 2)
    return True


def aussetzer(c):
    """Beim Tragen zieht jemand das USB-Kabel des Greifers: Nach 2 s geht es von selbst weiter, nach 7 s nur mit einer Person.
    Zuletzt ist der Servo ohne Strom. Er hält trotzdem und weiß danach noch, wo er steht.

    Gezählt wird nach der Wanduhr, wie im Greifer."""
    def warte(sekunden, bis=lambda: False):
        ende = time.time() + sekunden
        while time.time() < ende and not bis():
            c.spin(0.1)

    def ziehen(sekunden, was='usb'):
        """Kabel oder Strom weg und wieder da. Was der Greifer dazwischen meldete und was danach."""
        c.call(SetBool, f'sim/greifer/{was}', SetBool.Request(data=False))
        warte(sekunden)
        ohne = c.status
        c.call(SetBool, f'sim/greifer/{was}', SetBool.Request(data=True))
        warte(5.0, lambda: c.status.get('verbunden'))
        warte(0.5)
        return ohne, c.status

    def neu_freigeben(text):
        r = c.call(SetBool, 'greifer/freigeben', SetBool.Request(data=True))
        warte(3.0, lambda: c.status.get('haelt') is True)
        return c.ok(r.success and c.status.get('haelt') is True and c.status.get('referenziert') and fest(), text, r.message)

    def fest():
        return c.gripper_truth.get('gehalten') == 'ziel' and abs(c.gripper_truth['kraft_n'] - kraft) < 1.0
    kraft = c.gripper_truth['kraft_n']
    ohne, danach = ziehen(2.0)
    c.ok(ohne.get('verbunden') is False and ohne.get('haelt') is None, 'USB-Kabel des Greifers ab: er meldet es',
         ohne.get('fehler', ''))
    c.ok(danach.get('freigegeben') is True and danach.get('haelt') is True and not danach.get('fehler') and fest(),
         'nach 2 s wieder dran: er hält von selbst weiter', f"{c.gripper_truth['kraft_n']:.1f} statt {kraft:.1f} N")
    _, danach = ziehen(7.0)
    c.ok(danach.get('verbunden') is True and danach.get('freigegeben') is False and fest(),
         'nach 7 s hält er weiter, bewegt sich aber nicht ohne eine Person', danach.get('fehler', ''))
    neu_freigeben('eine Person gibt neu frei, ohne neue Referenzfahrt')
    ohne, danach = ziehen(2.0, 'strom')
    c.ok(ohne.get('verbunden') is False and danach.get('freigegeben') is False and danach.get('referenziert') is True and fest(),
         'Servo 2 s ohne Strom: Er hält und weiß noch, wo er steht', danach.get('fehler', ''))
    return neu_freigeben('auch danach reicht die Freigabe, ohne ganz zu öffnen')


def abstellen(c, looker, planer, scene, ctx, target, carried, wide, art, lift=None):
    """Vom Platz über dem Griff gerade hinunter, loslassen, gerade zurück. True, wenn der Gegenstand danach steht.

    lift: die Bahn nach oben, wenn der Arm sie gerade erst gefahren ist. Mit einer Last, die er nicht heben kann, geht er sie
    genau so zurück; eine neue Bahn ließe MoveIt von dort nicht zu.
    """
    g, name = ctx['g'], art.capitalize()
    if lift is not None and planer.drive_back(lift):
        ok, text = True, 'denselben Weg zurück'
    else:
        ok, text = looker.run(planer.pose(g.position, g.quaternion, start=planer.start(looker.joints), linear=True),
                              skip={('ziel_gehalten', 'tisch')}, attached=carried)
    if not c.ok(ok, 'abgesetzt', text):
        return False
    planer.detach('ziel')
    c.in_der_hand = ()
    scene[:] = [target]
    status, res = c.grip(wide, 0.0)
    c.spin(0.5)
    stands = c.gripper_truth.get('zustaende', {}).get('ziel') == 'steht'
    if not c.ok(status == SUCCEEDED and stands, f'losgelassen, die {name} steht' if art != 'becher' else
                'losgelassen, der Becher steht'):
        return False
    ok, text = looker.run(planer.pose(g.pre, g.quaternion, start=planer.start(looker.joints), linear=True),
                          extra=[target], skip={('arm_link6', 'ziel')})
    planer.allow('ziel', 'arm_link6', False)
    ctx['near'] = not ok
    return c.ok(ok, 'zurückgezogen', text)


def finish(c, looker, planer, scene, home, ctx):
    """Jede Runde endet in Ruhe, auch nach einem Fehler. Was in MoveIt steht, steht dabei noch im Weg."""
    _, attached = planer.objects()
    c.in_der_hand = ()
    if attached:                                   # nach einem Abbruch: loslassen, dann geht es ohne Last zurück
        c.grip(0.085, 0.0)
        planer.remove(list(attached))
    g = ctx.get('g')
    if ctx.get('near') and g is not None:          # der Greifer steht noch um die Stelle: erst gerade zurück
        c.grip(0.085, 0.0)
        planer.allow('ziel', 'arm_link6', True)
        ok, text = looker.run(planer.pose(g.pre, g.quaternion, start=planer.start(looker.joints), linear=True),
                              extra=list(scene), skip={('arm_link6', 'ziel')})
        planer.allow('ziel', 'arm_link6', False)
        c.ok(ok, 'gerade zurückgezogen', text)
    ok, text = looker.zurueck(RUHE, extra=list(scene))
    c.ok(ok, 'zurück nach Ruhe', text)
    planer.remove(['ziel'])
    scene.clear()
    state = c.gripper_truth.get('zustaende', {}).get('ziel')
    if state != 'steht':                           # umgefallen oder weg: neu hinstellen
        c.place(*home)
        c.spin(1.0)


def richtig_gemeldet(c, ergebnis, kg=None, steht=None):
    """Steht das Ergebnis so auf arm/griff, wie Roboter und App es lesen? kg: das wahre Gewicht. steht: wo der Gegenstand
    vor dem Roboter wirklich steht, wenn der Arm ihn von hier aus nicht greifen kann; auf 1 cm muss das in der Meldung stehen.

    Das Gewicht muss auf 0,1 kg stimmen. Nur was der Arm gar nicht heben kann, ab 2 kg, darf er mit „mindestens“ zu leicht
    nennen: Ein Motor gibt nach, oder es rutscht durch die Backen."""
    m = c.gelesen or {}
    gemeldet = m.get('gewicht_kg') or 0.0
    passt = m.get('ergebnis') == ergebnis and bool(m.get('text')) and (
        kg is None or abs(gemeldet - kg) <= 0.10 or kg > 2.0 and bool(m.get('gewicht_mindestens')) and gemeldet < kg)
    if steht is not None:
        wo = m.get('ort') or {}
        daneben = math.dist([wo.get(k, math.inf) for k in 'xyz'], steht)
        c.ok(wo.get('rahmen') == 'base_footprint' and daneben <= 0.01, 'und wo er wirklich steht', f'{daneben * 1000:.1f} mm daneben')
    return c.ok(passt, f'gemeldet: {ergebnis}', m.get('text', 'nichts'))


def bereit_machen(c, looker, planer):
    """Wartet auf alle Teile der Simulation und gibt Arm und Greifer frei wie eine anwesende Person."""
    print('Warte auf MoveIt, Attrappen, Greifer und Regler ...', flush=True)
    end = time.time() + 90
    while time.time() < end:
        try:
            if planer.wait(1.0) and c.truth is not None and looker.depth is not None \
                    and c.status.get('verbunden') and c.controller_state('arm_controller') == 'inactive':
                break
        except RuntimeError:
            pass
        looker.spin(0.5)
    looker.spin(2.0)

    print('0. Freigaben wie durch eine Person')
    c.ok(c.release_arm(), 'Arm: Hardware und Bahnregler aktiv')
    c.ok(c.status.get('freigegeben') is False, 'Greifer startet ohne Moment')
    r = c.call(SetBool, 'greifer/freigeben', SetBool.Request(data=True))
    c.ok(r.success, 'Greifer freigegeben', r.message)
    r = c.call(Trigger, 'greifer/referenzfahrt', Trigger.Request(), timeout=40.0)
    c.ok(r.success, 'Referenzfahrt', r.message)


def main():
    parser = argparse.ArgumentParser(description='Erster Griff und Fehlerfälle (C5) in der Simulation')
    parser.add_argument('ergebnis', nargs='?', help='Datei für die Messwerte, JSON')
    parser.add_argument('--runden', type=int, default=ROUNDS, help='so viele Griffe vor den Fehlerfällen')
    parser.add_argument('--faelle', type=lambda t: t.split(','), default=FAELLE, help='nur diese: ' + ','.join(FAELLE))
    args = parser.parse_args()
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Check()
    world = kuenstlich.World()
    planer = Planer(c)
    looker = Looker(c, planer, world)
    sc = world.scene
    rng = np.random.default_rng(5)
    report = {'runden': []}
    bereit_machen(c, looker, planer)

    x0, y0 = sc.table_front_x + 0.18, -0.04
    c.place(x0, y0)
    looker.spin(1.0)
    passed = 0
    for n, fault in enumerate([None] * args.runden + [f for f in FAELLE if f in args.faelle]):
        art = SCHWER_ART if fault == 'zu_schwer' else 'dose'
        if fault in ('verloren', 'zu_schwer', 'usb'):
            c.place(x0, y0, art, kg=SCHWER if fault == 'zu_schwer' else None)
            looker.spin(1.0)
        truth = np.array(c.objects['ziel'][2:4])
        a, miss = rng.uniform(0, 2 * math.pi), rng.uniform(0.01, 0.03)
        hint = truth + miss * np.array([math.cos(a), math.sin(a)])
        title = {None: f'Griff {n + 1}', 'weg': 'Fehlerfall: Dose vor dem Schließen weg',
                 'verloren': 'Fehlerfall: Dose rutscht nach dem Anheben heraus',
                 'zu_schwer': f'Fehlerfall: {SCHWER_ART.capitalize()} wiegt {SCHWER} kg',
                 'usb': 'Fehlerfall: USB-Kabel und Strom des Greifers fallen beim Tragen aus'}[fault]
        print(f'{n + 1}. {title}, gemeldet {miss * 100:.1f} cm daneben', flush=True)
        entry = {'runde': n + 1, 'fehlerfall': fault, 'gemeldet_daneben_mm': round(miss * 1000)}
        scene, ctx = [], {}
        try:
            result = one_round(c, looker, planer, world, hint, entry, scene, ctx, fault, art)
        finally:
            finish(c, looker, planer, scene, (x0, y0), ctx)
        if fault is None and result is True:
            passed += 1
        c.spin(0.2)
        richtig_gemeldet(c, {None: griffmeldung.GEGRIFFEN, 'usb': griffmeldung.GEGRIFFEN,
                             'weg': griffmeldung.LEER}.get(fault, fault),
                         0.40 if fault is None else SCHWER if fault == 'zu_schwer' else None)
        entry['bestanden'] = result is True or result == fault
        entry['frei_anteil'], entry['frei_mm'] = c.frei_nachrechnen(looker, koerper(world, c))
        report['runden'].append(entry)

    rounds = [e for e in report['runden'] if e['fehlerfall'] is None]
    print()
    for key, text in (('messung_mm', 'Lage gemessen'), ('versatz_quer_mm', 'Versatz quer vor dem Schließen'),
                      ('zentriert_mm', 'Dose beim Schließen verschoben'), ('versetzt_mm', 'Dose nach dem Absetzen versetzt')):
        values = [abs(e[key]) for e in rounds if key in e]
        if values:
            print(f'{text}: Mittel {np.mean(values):.2f} mm, höchstens {np.max(values):.2f} mm')
    c.ok(passed == args.runden, f'{args.runden} von {args.runden} Griffen', f'{passed} bestanden')
    report['bestanden'] = passed
    r = c.call(SetBool, 'greifer/freigeben', SetBool.Request(data=False))
    c.ok(r.success, 'Greifer abgeschaltet', r.message)
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if args.ergebnis:
        Path(args.ergebnis).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
