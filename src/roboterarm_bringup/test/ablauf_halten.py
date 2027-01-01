#!/usr/bin/env python3
"""Fällt der Arm? Löst bei gehobenem Arm jede Ausfallursache aus und misst, wie weit und wie schnell er nachgibt.

Oberste Regel (Entscheidung vom 24.12.2026): Der Arm fällt nur, wenn ihm der Strom fehlt. Sonst hält er oder senkt sich
langsam ab. Vorher in einem zweiten Fenster starten, nach echter Uhr, denn der Wächter und der Treiber messen ihre Fristen
nach ihr:

    ros2 launch roboterarm_bringup sim.launch.py gleichtakt:=false

Mit board:=true läuft alles über die Brücke und ein nachgebildetes USB-Board; dann kommen dessen Ursachen dazu. Ohne
Argumente prüft das Skript alle Ursachen der Reihe nach, sonst nur die genannten, zum Beispiel: ablauf_halten.py bus hitze

Mit --abzug 2 hängt jedes abstürzende Programm vorher noch 2 s. So ist es bei einem echten Fehler im Programm: Linux schreibt
erst seinen Speicher weg, und solange sind alle seine Leitungen offen. kill -9 beendet es dagegen sofort.

Es ist kein echter Bus und kein echter Motor beteiligt.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from roboterarm_robstride import netz

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ablauf_sim import BEREIT, HARDWARE, JOINTS, Check, arm_programs, fmt  # noqa: E402

HOCH = [0.0, 60.0, 0.0, 60.0, 90.0, 0.0]            # die zweite Haltung, etwa 0,5 rad neben Bereit
RUHIG = 1.0                                         # so viel darf ein Gelenk bei einem Aussetzer nachgeben, Grad
LANGSAM = 1.0                                       # so schnell darf der Arm höchstens sinken, rad/s. Im freien Fall sind es 11
WAHR = 1.5                                          # so weit darf joint_states danebenliegen, solange der Arm steht, Grad
LUECKE = 0.5                                        # und so lange schweigen, s: Länger wartet HomeMY nicht


class Mitleser(Node):
    """Was joint_states sagt, und wie der Arm wirklich steht. In einem eigenen Faden, denn der Ablauf wartet manchmal selbst."""

    def __init__(self):
        super().__init__('ablauf_mitleser')
        self.wahr, self.steht_seit = None, None     # die wahre Stellung, und seit wann sie sich nicht ändert
        self.offen = deque()                        # (Zeit, rad daneben), was noch nicht zählt
        self.ab_jetzt()
        self.create_subscription(JointState, 'sim/joint_states', self.on_wahr, 20)
        self.create_subscription(JointState, 'joint_states', self.on_winkel, 50)
        dreher = SingleThreadedExecutor()
        dreher.add_node(self)
        threading.Thread(target=dreher.spin, daemon=True).start()

    def ab_jetzt(self):
        self.daneben, self.luecke, self.zuletzt = 0.0, 0.0, time.monotonic()
        self.offen.clear()

    def on_wahr(self, msg):
        q, now = dict(zip(msg.name, msg.position)), time.monotonic()
        if self.wahr is None or max(abs(q[n] - self.wahr[n]) for n in JOINTS) > math.radians(0.5):
            self.wahr, self.steht_seit = q, now
            self.offen.clear()
        while self.offen and self.offen[0][0] < now - 0.15:
            self.daneben = max(self.daneben, math.degrees(self.offen.popleft()[1]))

    def on_winkel(self, msg):
        """Es zählt nur, solange der Arm davor und danach steht: Bewegt er sich, ist die wahre Stellung hier schon etwas alt."""
        now = time.monotonic()
        self.luecke, self.zuletzt = max(self.luecke, now - self.zuletzt), now
        if self.wahr is not None and now - self.steht_seit > 0.3:
            q = dict(zip(msg.name, msg.position))
            falsch = max(abs(q[n] - self.wahr[n]) for n in JOINTS) if all(math.isfinite(q[n]) for n in JOINTS) else math.inf
            self.offen.append((now, falsch))


class Halten(Check):
    def __init__(self):
        super().__init__()
        self.schnellste, self.messen = 0.0, False
        self.abzug = 0.0                            # s, so lange hängt ein Programm, bevor es weg ist
        self.create_subscription(String, 'sim/zustand', self.on_zustand, 10)
        self.fehler = self.create_publisher(String, 'sim/motorfehler', 1)
        self.temperatur = self.create_publisher(Float64, 'sim/temperatur', 1)
        self.spannung = self.create_publisher(Float64, 'sim/spannung', 1)
        self.kabel = self.create_publisher(String, 'sim/kabelbruch', 1)
        self.auftraege = ActionClient(self, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        self.stellung = Mitleser()
        self.stellung_ab_jetzt = self.stellung.ab_jetzt

    def stellung_stimmt(self, darf_schweigen):
        m = self.stellung
        luecke = max(m.luecke, time.monotonic() - m.zuletzt)
        self.ok(m.daneben < WAHR and (darf_schweigen or luecke < LUECKE), 'joint_states sagt, wo der Arm wirklich steht' +
                (', oder schweigt' if darf_schweigen else ''), f'höchstens {m.daneben:.1f} Grad daneben, längste Lücke {luecke:.2f} s')

    def on_zustand(self, msg):
        if self.messen:
            self.schnellste = max(self.schnellste, json.loads(msg.data).get('schnellste', 0.0))

    # ---- messen ------------------------------------------------------------------------------------------------------

    def anfang(self):
        """Ab jetzt zählt jede Bewegung. Die Meldung, die gerade läuft, gehört noch zu vorher."""
        self.messen = False
        self.wait(0.6)
        self.q0, self.schnellste, self.messen, self.weiteste = self.q_true(), 0.0, True, 0.0

    def warten(self, sekunden):
        """Wartet und merkt sich die größte Abweichung von der Stellung am Anfang."""
        ende = time.monotonic() + sekunden
        while time.monotonic() < ende:
            self.wait(0.05)
            self.weiteste = max(self.weiteste, max(abs(a - b) for a, b in zip(self.q_true(), self.q0)))

    def gehalten(self, was, grad=RUHIG):
        self.warten(0.6)
        self.ok(self.weiteste < grad, f'{was}: Der Arm bleibt oben',
                f'gab höchstens {self.weiteste:.2f} Grad nach, bis {self.schnellste:.2f} rad/s, {self.stufe()}')

    def stufe(self):
        w = self.waechter or {}
        return f"{w.get('zustand', '?')}: {w.get('grund')}" if w.get('grund') else w.get('zustand', '?')

    def bis(self, stufe, frist=10.0):
        ende = time.monotonic() + frist
        while (self.waechter or {}).get('zustand') != stufe and time.monotonic() < ende:
            self.warten(0.1)
        return (self.waechter or {}).get('zustand') == stufe

    # ---- bedienen ----------------------------------------------------------------------------------------------------

    def dienst(self, name, an, frist=60.0):
        return self.call(SetBool, name, SetBool.Request(data=an), timeout=frist)

    def regler(self, an):
        name = ['arm_controller']
        return self.call(SwitchController, 'controller_manager/switch_controller', SwitchController.Request(
            activate_controllers=name if an else [], deactivate_controllers=[] if an else name,
            strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5)), timeout=20.0).ok

    def weiter(self, was, grad=RUHIG):
        """Eine Person gibt aus dem Halten neu frei und schaltet den Bahnregler ein. Der Arm bleibt dabei oben."""
        antwort = self.dienst('arm/freigeben', True)
        self.ok(antwort.success, f'{was}: Eine Person gibt neu frei, ohne dass der Arm loslässt', antwort.message)
        self.ok(self.regler(True) and self.bis('geregelt'), f'{was}: Der Bahnregler übernimmt', self.stufe())
        self.gehalten(f'{was}, auch bei der neuen Freigabe', grad)

    def bahn(self, ziel, sekunden):
        return JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
            positions=[math.radians(v) for v in ziel], velocities=[0.0] * 6,
            time_from_start=Duration(sec=int(sekunden), nanosec=int(sekunden % 1 * 1e9)))])

    def auftrag(self, ziel, sekunden):
        """Eine Fahrt als Auftrag, wie MoveIt sie schickt. Liefert den Future mit dem Ergebnis."""
        gesendet = self.auftraege.send_goal_async(FollowJointTrajectory.Goal(trajectory=self.bahn(ziel, sekunden)))
        self.erledigt(gesendet, 5.0)
        return gesendet.result().get_result_async()

    def erledigt(self, future, frist):
        """So viele Sekunden dauerte es. None, wenn es bis zur Frist nicht fertig war."""
        beginn = time.monotonic()
        while not future.done() and time.monotonic() - beginn < frist:
            self.wait(0.02)
        return time.monotonic() - beginn if future.done() else None

    def fahren(self, ziel, sekunden=5.0, warten=True):
        self.trajectory.publish(self.bahn(ziel, sekunden))
        if warten:
            self.wait(sekunden + 1.0)
        return max(abs(a - b) for a, b in zip(self.q_true(), ziel))

    def heben(self, ziel=BEREIT, last=0.0):
        """Freigegeben, geregelt und in Bereit. Hängt der Arm, wird er zuerst freigegeben. last: kg am Greifpunkt."""
        self.messen = False
        if (self.waechter or {}).get('zustand', '?') != 'geregelt' or self.modes() != [2] * 6:
            antwort = self.dienst('arm/freigeben', True)
            self.wait(0.5)
            if not (antwort.success and self.regler(True)):
                self.ok(False, 'freigeben und heben', antwort.message)
                return False
            self.wait(0.5)
        fehler = max(abs(a - b) for a, b in zip(self.q_true(), ziel))
        if fehler > 1.5:
            fehler = self.fahren(ziel, 6.0)
        self.payload.publish(Float64(data=last))
        self.ok(fehler < 1.5, f'gehoben in Bereit{f", mit {last} kg" if last else ""}', fmt(self.q_true()))
        self.wait(1.0 if last else 0.0)
        self.anfang()
        return fehler < 1.5

    def abgesenkt(self, was, antwort=None, j4=8.0):
        """j4: so nahe an null muss er stehen, Grad. Nur gebremst statt geführt bleibt er durch die Reibung etwas höher."""
        self.warten(0.6)                            # bis zur nächsten Meldung der Attrappe
        q = self.q_true()
        self.ok((antwort is None or antwort.success) and self.modes() == [0] * 6 and abs(q[1]) < 12 and abs(q[3]) < j4,
                f'{was}: Der Arm hängt, die Motoren sind aus',
                f'{antwort.message if antwort else self.stufe()} {fmt(q)} {self.modes()}')
        self.ok(self.schnellste < LANGSAM, f'{was}: Er sank langsam', f'höchstens {self.schnellste:.2f} rad/s')
        self.messen = False


def prozess(name):
    return [int(folder.name) for n, folder, _ in arm_programs() if n == name]


def abschiessen(c, name):
    alte = prozess(name)
    if c.abzug:
        for pid in alte:
            os.kill(pid, signal.SIGSTOP)
        c.warten(c.abzug)
    for pid in alte:
        os.kill(pid, signal.SIGKILL)
    c.ok(len(alte) == 1, f'{name} abgeschossen ({f"hängt {c.abzug:g} s, dann " if c.abzug else ""}kill -9)', f'Prozess {alte}')
    return alte


def kommt_wieder(c, name, alte, frist=15.0):
    ende = time.monotonic() + frist
    while not (neue := [p for p in prozess(name) if p not in alte]) and time.monotonic() < ende:
        c.warten(0.2)
    c.ok(len(neue) == 1, f'{name} startet von selbst neu', f'Prozess {neue}')


# ---- die Ursachen ----------------------------------------------------------------------------------------------------

def bus(c):
    """Der Bus fällt kurz aus, während der Arm steht."""
    c.heben()
    c.dienst('sim/bus', False)
    c.warten(0.5)
    c.dienst('sim/bus', True)
    c.gehalten('Bus 0,5 s weg')
    c.ok(c.stufe() == 'geregelt' and c.hardware_state() == 'active', 'es geht ohne Person weiter', c.stufe())


def bus_fahrt(c):
    """Der Bus fällt mitten in einer Fahrt aus. Der Arm bleibt stehen und springt danach nicht hinterher."""
    for sekunden in (0.15, 2.0):
        c.heben()
        c.fahren(HOCH, 3.0, warten=False)
        c.wait(1.5)
        c.dienst('sim/bus', False)
        c.wait(0.15)
        c.anfang() if sekunden > 1.0 else None
        c.messen = True
        c.wait(sekunden)
        if sekunden > 1.0:
            c.warten(0.0)
            c.ok(c.weiteste < RUHIG, f'Bus in der Fahrt {sekunden} s weg: Der Arm steht', f'{c.weiteste:.2f} Grad')
        c.dienst('sim/bus', True)
        c.wait(2.5)
        # Ohne Board fehlt die Brücke, die nach einer Lücke den Sollwert sanft heranführt.
        c.ok(c.schnellste < (1.5 if c.bruecke else 4.0), f'Bus in der Fahrt {sekunden} s weg: Danach kein Sprung' if c.bruecke
             else f'Bus in der Fahrt {sekunden} s weg, ohne die Brücke', f'höchstens {c.schnellste:.2f} rad/s')
        c.ok(c.stufe() == 'geregelt', 'es geht ohne Person weiter', c.stufe())
    c.ok(c.fahren(HOCH, 4.0) < 1.5, 'die nächste Fahrt kommt an', fmt(c.q_true()))


def bus_kurze_fahrt(c):
    """Der Bus fällt in einer kurzen Fahrt aus. Das Programm erfährt, dass sie nicht ankam, sonst öffnet es den Greifer."""
    kurz = [BEREIT[0] - 4.0, *BEREIT[1:]]
    c.heben()
    ergebnis = c.auftrag(kurz, 2.0)
    c.ok(c.erledigt(ergebnis, 4.0) is not None and ergebnis.result().status == GoalStatus.STATUS_SUCCEEDED,
         'mit Bus kommt sie an', fmt(c.q_true()))
    c.heben()
    c.fahren(BEREIT, 2.0)
    ergebnis = c.auftrag(kurz, 2.0)
    c.wait(1.0)
    c.dienst('sim/bus', False)
    dauer = c.erledigt(ergebnis, 3.0)
    c.ok(dauer is not None and dauer < 0.95 and ergebnis.result().status != GoalStatus.STATUS_SUCCEEDED,
         'ohne Bus bricht sie ab, bevor sie zu Ende wäre', f'nach {dauer:.2f} s' if dauer else 'gar nicht')
    c.anfang()
    c.warten(0.5)
    c.ok(len(c.waechter.get('stumm') or []) == 6, 'der Wächter nennt die stummen Motoren', str(c.waechter.get('stumm')))
    c.ok(c.weiteste < RUHIG, 'der Arm steht', f'{c.weiteste:.2f} Grad')
    ergebnis = c.auftrag(kurz, 1.0)
    dauer = c.erledigt(ergebnis, 3.0)
    c.ok(dauer is not None and ergebnis.result().status != GoalStatus.STATUS_SUCCEEDED,
         'auch eine neue Fahrt bricht ab, solange der Bus fehlt', f'nach {dauer:.2f} s' if dauer else 'gar nicht')
    c.dienst('sim/bus', True)
    c.warten(1.0)
    c.gehalten('Bus wieder da')
    ergebnis = c.auftrag(kurz, 2.0)
    c.ok(c.erledigt(ergebnis, 4.0) is not None and ergebnis.result().status == GoalStatus.STATUS_SUCCEEDED,
         'die nächste Fahrt kommt an, ohne Person', f'{fmt(c.q_true())}, {c.stufe()}')


def lange_weg(c, dienst, was):
    c.heben(last=0.85)
    c.dienst(dienst, False)
    c.warten(8.0)
    c.gehalten(f'{was} 8 s weg, mit 0,85 kg')
    c.ok(c.hardware_state() != 'active', 'der Treiber hat nach 5 s aufgegeben', c.hardware_state())
    c.dienst(dienst, True)
    c.ok(c.bis('haelt'), 'der Wächter hält', c.stufe())
    c.warten(2.0)
    c.gehalten(f'{was} wieder da')
    c.weiter(was, 3.0)                              # einmal so viel, wie die Last den Arm ohnehin durchdrückt
    c.payload.publish(Float64(data=0.0))
    # Die Last verschwindet hier schlagartig, und J6 federt mit 1 rad/s zurück. Begönne die Fahrt genau dann, rechnete der Bahnregler mit
    # diesem Tempo weiter und bräche ab, weil der Arm nicht nachkommt. Das geschah in einem von 60 Läufen.
    c.wait(0.5)
    c.ok(c.fahren(HOCH, 4.0) < 1.5, 'die nächste Fahrt kommt an', fmt(c.q_true()))


def bus_lang(c):
    """Der Bus fällt so lange aus, dass der Treiber aufgibt."""
    lange_weg(c, 'sim/bus', 'Bus')


def usb(c):
    """Jemand zieht das USB-Kabel und steckt es wieder ein: einmal kurz, einmal lange."""
    c.heben()
    c.dienst('sim/usb', False)
    c.warten(2.0)
    c.dienst('sim/usb', True)
    c.warten(2.5)
    c.gehalten('USB-Kabel 2 s gezogen')
    c.ok(c.stufe() == 'geregelt' and c.hardware_state() == 'active', 'es geht ohne Person weiter', c.stufe())
    lange_weg(c, 'sim/usb', 'USB-Kabel')


def regler_aus(c):
    """Jemand schaltet den Bahnregler ab."""
    c.heben()
    c.regler(False)
    c.warten(2.0)
    c.gehalten('Bahnregler aus')
    c.ok(c.regler(True) and c.bis('geregelt'), 'er lässt sich einfach wieder einschalten', c.stufe())
    c.gehalten('Bahnregler wieder an', 2.0)


def hardware_aus(c):
    """Ein Programm schaltet die Hardware am Wächter vorbei ab."""
    c.heben()
    ziel = State(id=State.PRIMARY_STATE_INACTIVE, label='inactive')
    c.call(SetHardwareComponentState, 'controller_manager/set_hardware_component_state',
           SetHardwareComponentState.Request(name=HARDWARE, target_state=ziel), timeout=30.0)
    c.warten(2.0)
    c.gehalten('Hardware abgeschaltet')
    c.weiter('Hardware abgeschaltet', 2.5)


def treiber_haengt(c):
    """Der Rechner ist so überlastet, dass der Treiber 2 s steht."""
    c.heben()
    pid = prozess('ros2_control_node')[0]
    os.kill(pid, signal.SIGSTOP)
    c.warten(2.0)
    c.gehalten('Treiber steht 2 s')
    c.ok(c.stufe().startswith('pause'), 'der Wächter hält solange', c.stufe())
    os.kill(pid, signal.SIGCONT)
    c.warten(2.0)
    c.gehalten('Treiber läuft wieder')
    c.ok(c.stufe() == 'geregelt', 'es geht ohne Person weiter', c.stufe())


def steht(c, name, was):
    """Das Programm steht 2 s, einmal in Ruhe und einmal mitten in einer Fahrt. Solange kommt nichts zu den Motoren."""
    pid = prozess(name)[0]
    for fahrt in (False, True):
        c.heben()
        wann = f'{was} steht 2 s{" mitten in der Fahrt" if fahrt else ""}'
        if fahrt:
            c.fahren(HOCH, 3.0, warten=False)
            c.wait(1.5)
        os.kill(pid, signal.SIGSTOP)
        try:
            c.wait(0.2)
            c.anfang()
            c.warten(1.4)
        finally:
            os.kill(pid, signal.SIGCONT)
        c.ok(c.weiteste < RUHIG, f'{wann}: Der Arm bleibt oben', f'gab höchstens {c.weiteste:.2f} Grad nach')
        c.wait(2.5)
        c.ok(c.schnellste < (1.5 if c.bruecke else 4.0), f'{wann}: Danach springt nichts',
             f'höchstens {c.schnellste:.2f} rad/s')
        c.ok(c.bis('geregelt', 8.0) and c.hardware_state() == 'active', 'es geht ohne Person weiter', c.stufe())
    c.ok(c.fahren(HOCH, 4.0) < 1.5, 'die nächste Fahrt kommt an', fmt(c.q_true()))


def waechter_haengt(c):
    """Der Wächter steht 2 s."""
    steht(c, 'waechter', 'Der Wächter')


def bruecke_haengt(c):
    """Die Brücke zum USB-Board steht 2 s."""
    steht(c, 'usb_bruecke', 'Die Brücke')


def kabelbruch(c):
    """Im Arm löst sich das Buskabel vor J3. J3 bis J6 hören nichts mehr, Strom haben sie noch."""
    c.heben()
    c.kabel.publish(String(data='arm_j3'))
    c.warten(8.0)
    c.gehalten('Buskabel im Arm lose')
    c.ok(c.bis('haelt') and c.waechter.get('stumm') == ['arm_j3', 'arm_j4', 'arm_j5', 'arm_j6'],
         'der Wächter hält und nennt die stummen Motoren', f"{c.stufe()}, {c.waechter.get('stumm')}")
    c.anfang()
    antwort = c.dienst('arm/freigeben', False)
    c.ok(not antwort.success and 'arm_j3' in antwort.message, 'eine Person senkt ab, die Motoren bleiben an',
         antwort.message)
    c.warten(0.6)
    q = c.q_true()
    c.ok(abs(q[1]) < 15.0 and abs(q[3] - c.q0[3]) < 2.0 and c.modes() == [2] * 6,
         'J2 ist langsam unten, J4 hält noch seinen Winkel', f'{fmt(q)}, höchstens {c.schnellste:.2f} rad/s')
    c.kabel.publish(String(data=''))
    c.ok(c.bis('aus', 25.0), 'wieder eingesteckt sinkt auch der Rest, dann gehen die Motoren aus', c.stufe())
    c.abgesenkt('Buskabel im Arm lose', j4=15.0)


def treiber_tot(c):
    """Der Treiber stürzt ab. Eine Person lässt den Arm absenken, dann startet die Steuerung neu."""
    c.heben()
    folder = next(folder for n, folder, _ in arm_programs() if n == 'ros2_control_node')
    befehl = (folder / 'cmdline').read_text().split('\0')[:-1]
    umgebung = dict(e.split('=', 1) for e in (folder / 'environ').read_text().split('\0') if '=' in e)
    abschiessen(c, 'ros2_control_node')
    c.warten(3.0)
    c.gehalten('Treiber abgestürzt')
    c.steuerung = subprocess.Popen(befehl, env=umgebung, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for lader in ('joint_state_broadcaster', 'arm_controller'):
        subprocess.run(['ros2', 'run', 'controller_manager', 'spawner', lader, '--inactive'], env=umgebung, timeout=60,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    c.warten(1.0)
    c.gehalten('Steuerung neu gestartet')
    c.weiter('Steuerung neu gestartet', 2.5)


def treiber_tot_absenken(c):
    """Ohne Treiber und ohne controller_manager senkt der Wächter den Arm trotzdem ab."""
    c.heben()
    abschiessen(c, 'ros2_control_node')
    c.warten(1.0)
    c.gehalten('Treiber abgestürzt')
    c.abgesenkt('Ohne Treiber abgesenkt', c.dienst('arm/freigeben', False))


def waechter_tot(c):
    """Der Wächter stürzt ab. Die Motoren halten von selbst, er startet neu und hält weiter."""
    c.heben()
    alte = abschiessen(c, 'waechter')
    c.waechter = None
    kommt_wieder(c, 'waechter', alte)
    c.ok(c.bis('haelt', 15.0), 'er merkt, dass der Arm noch hält', c.stufe())
    c.gehalten('Wächter abgestürzt')
    c.weiter('Wächter neu gestartet', 2.5)


def bruecke_tot(c):
    """Die Brücke zum USB-Board stürzt ab."""
    c.heben()
    alte = abschiessen(c, 'usb_bruecke')
    kommt_wieder(c, 'usb_bruecke', alte)
    c.warten(5.0)
    c.gehalten('Brücke abgestürzt')
    if c.stufe() != 'geregelt':
        c.weiter('Brücke neu gestartet', 2.5)


def motor(c):
    """Ein einzelner Motor schaltet sich ab. Die anderen halten, eine Person lässt absenken."""
    c.heben()
    c.fehler.publish(String(data='arm_j6'))
    c.warten(3.0)
    andere = max(abs(a - b) for a, b in list(zip(c.q_true(), c.q0))[:5])
    c.ok(andere < 2.0, 'Motor von J6 aus: Die anderen Gelenke halten', f'{andere:.2f} Grad, {c.stufe()}')
    c.ok(c.waechter.get('ohne_kraft') == ['arm_j6'], 'der Wächter nennt ihn', str(c.waechter.get('ohne_kraft')))
    antwort = c.dienst('arm/freigeben', True)
    c.ok(not antwort.success and 'arm_j6' in antwort.message, 'neu freigeben geht so nicht', antwort.message)
    c.ok(c.counted(['enable'])['arm_j6'] == c.counted(['enable'])['arm_j1'], 'niemand gab ihn von selbst frei')
    c.anfang()
    c.abgesenkt('Mit fünf Motoren abgesenkt', c.dienst('arm/freigeben', False))
    c.fehler.publish(String(data=''))
    c.wait(0.5)


def hitze(c):
    """Die Motoren werden zu warm."""
    c.heben()
    c.temperatur.publish(Float64(data=85.0))
    c.warten(3.0)
    c.gehalten('85 °C')
    c.ok(bool(c.waechter.get('zu_warm')) and c.stufe() == 'geregelt', 'er warnt', str(c.waechter.get('zu_warm')))
    c.temperatur.publish(Float64(data=101.0))
    c.ok(c.bis('senkt', 5.0) and c.bis('aus', 20.0), 'bei 101 °C senkt der Wächter den Arm von selbst ab', c.stufe())
    c.temperatur.publish(Float64(data=30.0))
    c.wait(1.0)
    c.abgesenkt('Zu warm')


def akku(c):
    """Der Akku wird leer und trennt am Ende alles. Bis dahin hat sich der Arm abgelegt. Ein kurzer Einbruch stört ihn nicht."""
    def volt(wert):
        c.spannung.publish(Float64(data=wert))
    volt(36.0)
    c.heben(last=0.4)
    c.warten(11.0)
    c.ok(c.waechter.get('akku') == 'gut' and abs(c.waechter.get('spannung_v') - 36.0) < 0.1, 'er liest die Spannung im Betrieb mit',
         f"{c.waechter.get('spannung_v')} V, {c.waechter.get('akku')}")
    c.anfang()
    volt(30.0)
    c.warten(3.0)
    volt(36.0)
    c.warten(8.0)
    c.gehalten('3 s lang nur 30 V, wie beim Anfahren der Räder')
    c.ok(c.stufe() == 'geregelt' and c.waechter.get('akku') == 'gut', 'das ist kein leerer Akku', c.stufe())
    jetzt, gewarnt, sinkt, unten = 36.0, None, None, None
    while jetzt > 27.5:                             # 12 V in der Minute, viel schneller, als ihn der Roboter leeren kann
        c.warten(0.5)
        jetzt -= 0.1
        volt(jetzt)
        w = c.waechter or {}
        gewarnt = gewarnt or (w.get('akku') == 'niedrig' and w.get('zustand') == 'geregelt' and jetzt)
        sinkt = sinkt or (w.get('zustand') == 'senkt' and jetzt)
        unten = unten or (w.get('zustand') == 'aus' and jetzt)
    c.ok(bool(gewarnt) and gewarnt > 33.5, 'zuerst warnt er nur', f'bei {gewarnt or 0:.1f} V')
    c.ok(bool(sinkt) and 31.0 < sinkt < 33.0, 'dann senkt er den Arm ab', f'ab {sinkt or 0:.1f} V')
    c.ok(bool(unten) and unten > 28.0, 'und ist unten, bevor der Akku bei 27,5 V trennt', f'bei {unten or 0:.1f} V')
    c.stellung_stimmt(False)
    c.dienst('sim/strom', False)
    c.warten(2.0)
    c.abgesenkt('Akku leer')
    c.payload.publish(Float64(data=0.0))
    c.dienst('sim/strom', True)
    c.ok(c.bis('aus', 15.0), 'der Strom ist wieder da', c.stufe())
    for wert, darf in ((34.0, False), (41.0, True)):
        volt(wert)
        c.wait(12.0)
        antwort = c.dienst('arm/freigeben', True)
        c.ok(antwort.success == darf and (darf or 'Akku' in antwort.message), f'mit {wert:.0f} V '
             f'{"gibt er wieder frei" if darf else "gibt er nicht frei"}', antwort.message)
    c.dienst('arm/freigeben', False)


def abschalten(c):
    """Eine Person schaltet bei gehobenem Arm ab, mit 0,85 kg am Greifpunkt."""
    c.heben(last=0.85)
    c.abgesenkt('Abgeschaltet', c.dienst('arm/freigeben', False))
    c.payload.publish(Float64(data=0.0))


def grenze(c):
    """Der Treiber lehnt einen Sollwert hinter seiner Grenze ab und gibt auf."""
    c.heben()
    ziel = list(BEREIT)
    ziel[0] = 20.0
    c.fahren(ziel, 6.0, warten=False)
    c.ok(c.bis('haelt', 12.0), 'der Treiber gibt auf, der Wächter hält', c.stufe())
    c.anfang()
    c.warten(2.0)
    c.gehalten('Sollwert hinter der Grenze')
    antwort = c.dienst('arm/freigeben', True)
    c.ok(not antwort.success, 'der Treiber behält den Sollwert, eine neue Freigabe scheitert', antwort.message)
    c.gehalten('auch dabei')
    c.abgesenkt('Danach abgesenkt', c.dienst('arm/freigeben', False))


def strom(c):
    """Der Motorstrom fällt aus. Nur dann fällt der Arm."""
    c.heben()
    c.dienst('sim/strom', False)
    c.warten(4.0)
    c.ok(c.weiteste > 30.0, 'Strom weg: Jetzt fällt der Arm, das kann kein Programm verhindern',
         f'bis {c.schnellste:.1f} rad/s')
    c.dienst('sim/strom', True)
    c.ok(c.bis('aus', 15.0), 'der Wächter merkt es', c.stufe())
    c.ok(c.modes() == [0] * 6, 'und niemand gibt von selbst frei', str(c.modes()))
    c.stellung_ab_jetzt()                           # bis zu 5 s lang wiederholte der Treiber die Stellung vor dem Sturz
    c.anfang()
    antwort = c.dienst('arm/freigeben', True)
    c.ok(antwort.success and c.regler(True) and c.bis('geregelt'), 'eine Person gibt neu frei', antwort.message)
    c.warten(1.5)
    c.ok(c.weiteste < 2.0, 'Der Arm bleibt dabei hängen und springt nicht dorthin zurück, wo er war',
         f'höchstens {c.weiteste:.2f} Grad, bis {c.schnellste:.2f} rad/s')


MIT_BOARD = [usb, bruecke_haengt, bruecke_tot]
URSACHEN = [bus, bus_fahrt, bus_kurze_fahrt, bus_lang, kabelbruch, *MIT_BOARD, regler_aus, hardware_aus, treiber_haengt,
            waechter_haengt, waechter_tot, abschalten, hitze, akku, motor, strom, treiber_tot,
            grenze]                                 # danach steht J1 so, dass sich nichts mehr freigeben lässt
EINZELN = [treiber_tot_absenken]                    # danach fehlt der Treiber
SCHWEIGT = [bus, bus_fahrt, bus_kurze_fahrt, bus_lang, kabelbruch, *MIT_BOARD, akku, strom]     # hier hört niemand die Motoren


def main():
    alle = URSACHEN + EINZELN
    parser = argparse.ArgumentParser(description='Fällt der Arm? Alle Ursachen oder nur die genannten')
    parser.add_argument('ursachen', nargs='*', help='zum Beispiel: bus hitze')
    parser.add_argument('--abzug', type=float, default=0.0, help='so viele Sekunden hängt ein Programm, bevor es abstürzt')
    args = parser.parse_args()
    namen = args.ursachen
    if falsch := set(namen) - {u.__name__ for u in alle}:
        print('Unbekannt:', ', '.join(sorted(falsch)), '\nEs gibt:', ', '.join(u.__name__ for u in alle))
        return 2
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Halten()
    c.abzug = args.abzug
    print('Warte auf Attrappe und Regler ...', flush=True)
    ende = time.time() + 40
    while time.time() < ende:
        try:
            if c.truth and c.zustand and c.waechter and c.controller_state('joint_state_broadcaster') == 'inactive' and \
                    c.controller_state('arm_controller') == 'inactive':
                break
        except (RuntimeError, StopIteration):
            pass
        c.wait(0.5)
    c.wait(3.0)
    wahl = [u for u in alle if u.__name__ in namen] if namen else \
        [u for u in URSACHEN if c.bruecke or u not in MIT_BOARD]
    for ursache in wahl:
        print(f"{ursache.__name__}: {ursache.__doc__.splitlines()[0]}", flush=True)
        zerstoert = (c.zustand.get('usb_board') or {}).get('zerstoert', 0)
        c.stellung_ab_jetzt()
        try:
            ursache(c)
        except (RuntimeError, IndexError, StopIteration, KeyError) as fehler:
            c.ok(False, f'{ursache.__name__} abgebrochen', repr(fehler))
        c.stellung_stimmt(ursache in SCHWEIGT)
        if c.bruecke:                               # nur ein Hinweis: Ein ausgelasteter Rechner bremst hier auch das Board
            c.wait(0.6)
            zerstoert = c.zustand['usb_board']['zerstoert'] - zerstoert
            print(f'         Hinweis: Das nachgebildete Board verlor dabei {zerstoert} Nachrichten.', flush=True)
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if getattr(c, 'steuerung', None):
        c.steuerung.terminate()
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
