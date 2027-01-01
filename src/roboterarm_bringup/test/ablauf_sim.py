#!/usr/bin/env python3
"""Ablaufprüfung in der Simulation: Attrappe, Treiber robstride_ros2 und Bahnregler zusammen.

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup sim.launch.py

Oder mit board:=true, dann läuft alles über die Brücke und ein nachgebildetes USB-Board. Wie das echte empfängt es nichts,
solange es eine Antwort weitergibt; keine Nachricht darf dadurch verloren gehen. Dann dieses Skript ausführen.
Es prüft der Reihe nach:

  1. Der Start gibt keinen Motor frei. Kein Programm des Arms hängt am gemeinsamen Speicher von Fast DDS, und keines
     ist aus dem Heimnetz erreichbar (docs/netzwerk.md).
  2. Eine Freigabe am Wächter vorbei, direkt beim controller_manager, scheitert (A4). Solange ein Programm des Arms
     auf das Heimnetz hört, verweigert auch der Wächter die Freigabe.
  3. Erst die Freigabe über den Wächter gibt frei, der Arm bleibt dabei ruhig. Vorher hat jeder Motor seine
     Momentgrenze bekommen und bestätigt (A4).
  4. Der Bahnregler hält die Stellung.
  5. Eine Fahrt in die Haltung Bereit kommt an.
  6. Mit 0,85 kg am Greifpunkt bleibt die Abweichung klein, kein Motor steht an seiner Momentgrenze.
  7. Ein kurzer Aussetzer am Bus (0,3 s) im Betrieb: Der Arm hält, und es geht ohne Person weiter. Alle anderen
     Ausfallursachen prüft ablauf_halten.py.
  8. Der Motorstrom fällt im Betrieb kurz aus (0,3 s). Nur dann fällt der Arm. Der Treiber will die Motoren von selbst
     wieder freigeben, der Wächter sperrt das (A4). Bei der neuen Freigabe hat der Treiber noch den alten Sollwinkel. Der
     Wächter gibt ihn ohne Moment weiter, bis der Bahnregler läuft, und der hält die gemessene Stellung: Der Arm bleibt
     hängen (A4). joint_states meldet die Gelenkwinkel wieder.
  9. Fällt der Bus so lange aus, dass der Treiber aufgibt, hält der Arm weiter.
 10. Kommt der Bus zurück, hält ihn der Wächter, bis eine Person neu freigibt. Der Arm bleibt dabei oben. Mit Board
     dasselbe, wenn jemand das USB-Kabel zieht und wieder einsteckt.
 11. Der Motorstrom fällt bei gehobenem Arm kurz aus (0,15 s): J2 zählt danach in der falschen Motorumdrehung und
     meldet am hängenden Arm -72°. Der Wächter verweigert die Freigabe, bis der Strom am hängenden Arm aus- und
     wieder eingeschaltet ist. Zählen die Motoren wie ab Werk von 0 bis 360°, verweigert er auch dann (A4).
 12. Eine zu schwere Last (3 kg) in Bereit: J4 gibt an seiner Momentgrenze nach, kein Motor gibt mehr als seine
     Grenze (A4). Eine Person schaltet ab, der Arm senkt sich, dann gehen die Motoren aus.
 13. Ein Sollwert hinter der Grenze des Treibers (J1 nach +20°, Grenze +10° und 3° Abstand): Der Treiber gibt auf, der
     Arm hält.
 14. Danach scheitert jede neue Freigabe, weil der Treiber den abgelehnten Sollwert behält. Erst ein Neustart
     der Steuerung hilft. Der Arm hält dabei weiter, und eine Person kann ihn absenken.

Im Gleichtakt (Vorgabe der Startdatei) wartet das Skript in Simulationszeit, Fahrten und Aussetzer
dauern dann in der Simulation immer gleich lang, auch auf einem ausgelasteten Rechner.

Es ist kein echter Bus und kein echter Motor beteiligt.
"""
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from roboterarm_robstride import joints, netz
from roboterarm_sim import uhr

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
BEREIT = [0.0, 35.0, 0.0, 90.0, 90.0, -20.0]
GEHOBEN = [0.0, 85.0, 0.0, 60.0, 45.0, 0.0]          # J2 wie bei den Kamerablicken am Tisch, J5 unter 90
HARDWARE = 'RoboterarmRobstride'
RELEASING = ('enable', 'motion', 'write_param', 'stop', 'set_zero')
PROGRAMS = ('attrappe', 'attrappe_mujoco', 'welt_mujoco', 'usb_bruecke', 'waechter', 'ros2_control_node',
            'robot_state_publisher')
OPEN_PROGRAM = 'import rclpy; from rclpy.node import Node; rclpy.init(); rclpy.spin(Node("offen"))'


class Check(Node):
    def __init__(self):
        super().__init__('ablauf_sim')
        self.truth, self.states, self.zustand = None, None, None
        self.failed = 0
        self.create_subscription(JointState, 'sim/joint_states', lambda m: setattr(self, 'truth', m), 10)
        self.create_subscription(JointState, 'joint_states', lambda m: setattr(self, 'states', m), 10)
        self.create_subscription(String, 'sim/zustand', lambda m: setattr(self, 'zustand', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.waechter = None
        self.create_subscription(String, 'arm/waechter', lambda m: setattr(self, 'waechter', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.bruecke = None                                  # nur mit board:=true
        self.create_subscription(String, 'arm/usb_bruecke', lambda m: setattr(self, 'bruecke', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.trajectory = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
        self.payload = self.create_publisher(Float64, 'sim/nutzlast', 1)
        self.clients_ = {}
        self.gleichtakt = uhr.folge_simulationsuhr(self)      # im Gleichtakt in Simulationszeit warten

    def wait(self, seconds):
        uhr.warte(self, seconds)

    def call(self, srv_type, name, request, timeout=10.0):
        client = self.clients_.setdefault(name, self.create_client(srv_type, name))
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Dienst {name} fehlt')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError(f'Dienst {name} antwortet nicht')
        return future.result()

    def ok(self, condition, text, detail=''):
        self.failed += 0 if condition else 1
        print(('  ok     ' if condition else '  FEHLER ') + text + (f'  [{detail}]' if detail else ''), flush=True)

    def q_true(self):
        return [math.degrees(self.truth.position[self.truth.name.index(n)]) for n in JOINTS]

    def q_seen(self):
        if self.states is None:
            return [float('nan')] * 6
        return [math.degrees(self.states.position[self.states.name.index(n)]) for n in JOINTS]

    def seen_matches_truth(self):
        return max(abs(a - b) for a, b in zip(self.q_seen(), self.q_true())) < 0.2

    def hardware_state(self):
        result = self.call(ListHardwareComponents, 'controller_manager/list_hardware_components', ListHardwareComponents.Request())
        return next(c.state.label for c in result.component if c.name == HARDWARE)

    def controller_state(self, name):
        result = self.call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        return next((c.state for c in result.controller if c.name == name), 'fehlt')

    def counted(self, kinds):
        return {j: sum(self.zustand['gezaehlt'].get(j, {}).get(k, 0) for k in kinds) for j in JOINTS}

    def modes(self):
        return [self.zustand['betriebsart'][j] for j in JOINTS]

    def release(self):
        """Freigabe wie durch eine anwesende Person: Hardware über den Wächter, dann der Bahnregler."""
        result = self.call(SetBool, 'arm/freigeben', SetBool.Request(data=True), timeout=30.0)
        self.wait(1.0)
        request = SwitchController.Request(activate_controllers=['arm_controller'],
                                           strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        switched = self.call(SwitchController, 'controller_manager/switch_controller', request, timeout=20.0)
        self.wait(2.0)
        return result.success, switched.ok and self.controller_state('arm_controller') == 'active'

    def blocked(self):
        return (self.waechter or {}).get('gesperrt', 0)


def stage(c):
    return (c.waechter or {}).get('zustand')


def gap(c, seconds=0.3):
    """Ein kurzer Aussetzer am Bus. Erwartet: Der Arm hält, und es geht von selbst weiter."""
    c.wait(1.0)
    before, enables = c.q_true(), c.counted(['enable'])
    c.call(SetBool, 'sim/bus', SetBool.Request(data=False))
    c.wait(seconds)
    c.call(SetBool, 'sim/bus', SetBool.Request(data=True))
    c.wait(2.0)
    moved = max(abs(a - b) for a, b in zip(c.q_true(), before))
    c.ok(moved < 0.5 and c.modes() == [2] * 6, 'der Arm hält, alle Motoren bleiben in Run', f'{moved:.2f} Grad, {c.modes()}')
    c.ok(c.hardware_state() == 'active' and stage(c) == 'geregelt' and c.counted(['enable']) == enables,
         'es geht von selbst weiter', str(stage(c)))


def power_dip(c, seconds):
    """Ein kurzer Stromausfall im Betrieb. Erwartet: Der Arm fällt, Fehler, keine Wiederfreigabe ohne Person."""
    c.wait(1.0)
    enables = c.counted(['enable'])
    blocked = c.blocked()
    c.ok(c.hardware_state() == 'active' and c.modes() == [2] * 6, 'vorher: Hardware aktiv, alle Motoren in Run')
    c.call(SetBool, 'sim/strom', SetBool.Request(data=False))
    c.wait(seconds)
    c.call(SetBool, 'sim/strom', SetBool.Request(data=True))
    c.wait(2.0)
    c.ok(c.modes() == [0] * 6, 'nach dem Stromausfall sind alle Motoren in Reset', str(c.modes()))
    state = c.hardware_state()
    c.ok(state != 'active', 'der Treiber hat aufgegeben und einen Fehler gemeldet', state)
    c.ok(c.blocked() > blocked, 'der Wächter hat die Wiederfreigabe des Treibers gesperrt',
         f'{c.blocked() - blocked} Freigabebefehle gesperrt')
    c.ok(c.counted(['enable']) == enables, 'kein Freigabebefehl kam bei einem Motor an')
    c.wait(3.0)
    c.ok(c.modes() == [0] * 6 and stage(c) == 'aus', 'die Motoren bleiben in Reset, der Wächter hat es bemerkt',
         f"{c.modes()}, {c.waechter['grund']}")
    q = c.q_true()
    c.ok(abs(q[1]) < 12 and abs(q[3]) < 8, 'der Arm ist in die Hängestellung gefallen', fmt(q))


def outage(c, service, what, seconds=8.0):
    """Der Weg zu den Motoren fällt lange aus. Der Arm hält, auch danach und auch bei der neuen Freigabe."""
    before, enables = c.q_true(), c.counted(['enable'])

    def moved():
        return max(abs(a - b) for a, b in zip(c.q_true(), before))
    c.call(SetBool, service, SetBool.Request(data=False))
    c.wait(seconds)
    c.ok(c.modes() == [2] * 6 and moved() < 0.5, 'der Arm hält von selbst, alle Motoren bleiben in Run', f'{moved():.2f} Grad')
    state = c.hardware_state()
    c.ok(state != 'active' and stage(c) == 'haelt', 'der Treiber hat aufgegeben, der Wächter nicht',
         f"{state}, {c.waechter['grund']}")

    print(f'10. {what} ist wieder da')
    c.call(SetBool, service, SetBool.Request(data=True))
    c.wait(4.0)
    c.ok(stage(c) == 'haelt' and moved() < 0.5, 'der Wächter hält, bis eine Person entscheidet', f'{moved():.2f} Grad')
    hw, ctrl = c.release()
    c.ok(hw and ctrl and stage(c) == 'geregelt', 'eine Person gibt neu frei, Hardware und Bahnregler sind aktiv', str(stage(c)))
    c.ok(moved() < 2.5 and c.modes() == [2] * 6, 'der Arm blieb dabei oben', f'{moved():.2f} Grad')
    c.ok(c.counted(['enable']) == enables, 'kein Motor bekam dafür einen neuen Freigabebefehl')
    reports_again(c)


def reports_again(c):
    """Nach Fehler und neuer Freigabe: Kommen frische Gelenkwinkel, und stimmen sie?"""
    c.states = None
    c.wait(0.5)
    c.ok(c.states is not None and c.seen_matches_truth(), 'joint_states meldet die Gelenkwinkel wieder',
         'keine Nachricht' if c.states is None else fmt(c.q_seen()))


def arm_programs():
    """Alle laufenden Programme des Arms in dieser Domäne: (Name, Ordner in /proc, Umgebung)."""
    for folder in Path('/proc').glob('[0-9]*'):
        try:
            names = [Path(a).name for a in (folder / 'cmdline').read_text(errors='replace').split('\0')[:2]]
            env = dict(e.split('=', 1) for e in (folder / 'environ').read_text(errors='replace').split('\0') if '=' in e)
        except OSError:                                                      # beendet oder fremd
            continue
        name = next((n for n in names if n in PROGRAMS), None)
        if name and env.get('ROS_DOMAIN_ID', '0') == os.environ.get('ROS_DOMAIN_ID', '0'):
            yield name, folder, env


def shared_memory():
    """Programme des Arms: alle, die am gemeinsamen Speicher von Fast DDS, und ob ihre Umgebung das verlangt."""
    programs, users, asked = [], [], False
    for name, folder, env in arm_programs():
        try:
            maps = (folder / 'maps').read_text(errors='replace')
        except OSError:
            continue
        programs.append(name)
        if '/fastrtps_' in maps or '/fastdds_' in maps:
            users.append(name)
            asked |= env.get(netz.SCHALTER) == 'offen'
    return programs, users, asked


def heard_from_outside(c, timeout=0.0):
    """Programme des Arms, die ein anderer Rechner erreichen könnte. Wartet höchstens timeout s, bis es eines gibt."""
    end = time.time() + timeout
    while not (found := netz.erreichbare(c.context.get_domain_id())) and time.time() < end:
        time.sleep(0.1)
    return found


def nothing_destroyed(c, erlaubt=0):
    """Mit Board: Es verliert, was der Rechner sendet, während es eine Antwort weitergibt (gemessen am 24.12.2026).

    Schweigen die Motoren, wartet die Brücke nur kurz. Melden sie sich wieder, darf es einzelne treffen, der nächste
    Sollwert kommt 10 ms später."""
    if c.bruecke:
        c.wait(1.0)
        c.ok(c.zustand['usb_board']['zerstoert'] <= erlaubt, 'das Board hat keine Nachricht zerstört' if not erlaubt else
             f'auch über alle Ausfälle hat das Board höchstens {erlaubt} Nachrichten zerstört', str(c.zustand['usb_board']))


def fmt(values):
    return ' '.join(f'{v:.1f}' for v in values)


def refused(c, what, *words):
    """Eine Person will freigeben. Der Wächter verweigert es, nennt den Grund, und kein Motor bekommt einen Befehl."""
    enables, passed = c.counted(['enable']), c.waechter['durchgelassen']
    result = c.call(SetBool, 'arm/freigeben', SetBool.Request(data=True), timeout=30.0)
    c.wait(1.0)
    c.ok(not result.success and all(w in result.message for w in words), what, result.message)
    c.ok(c.modes() == [0] * 6 and c.counted(['enable']) == enables and c.waechter['durchgelassen'] == passed,
         'kein Motor wurde freigegeben', str(c.modes()))


def power_cycle(c, off=2.0):
    c.call(SetBool, 'sim/strom', SetBool.Request(data=False))
    c.wait(off)
    c.call(SetBool, 'sim/strom', SetBool.Request(data=True))
    c.wait(0.5)


def drive_to_bereit(c, target=BEREIT):
    """Fahrt nach Bereit in 8 s. Gibt die größte Drehzahl und das größte Alter der Sollwerte zurück."""
    msg = JointTrajectory(joint_names=JOINTS)
    msg.points.append(JointTrajectoryPoint(positions=[math.radians(v) for v in target], velocities=[0.0] * 6,
                                           time_from_start=Duration(sec=8)))
    c.trajectory.publish(msg)
    fastest, late = 0.0, None
    frist = uhr.Frist(c, 11)
    while frist.laeuft():
        c.wait(0.05)
        fastest = max(fastest, max(abs(v) for v in c.truth.velocity))
        age = c.zustand.get('verzug_ms')
        if age and (late is None or age['max'] > late['max']):
            late = age
    return fastest, late


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Check()
    cfg = joints.load()
    limits = {j.name: j.limit_torque for j in cfg.joints}                    # Nm am Motor
    at_joint = [j.limit_torque * j.gear_ratio for j in cfg.joints]           # Nm am Gelenk
    print('Warte auf Attrappe und Regler ...', flush=True)
    end = time.time() + 40
    while time.time() < end and (c.truth is None or c.zustand is None):
        c.wait(0.2)
    while time.time() < end:
        try:
            if c.controller_state('joint_state_broadcaster') == 'inactive' and c.controller_state('arm_controller') == 'inactive':
                break
        except (RuntimeError, StopIteration):
            pass
        c.wait(0.5)
    c.wait(3.0)

    print('1. Start gibt nicht frei')
    c.ok(c.hardware_state() == 'inactive', 'Hardware ist nach dem Start inaktiv', c.hardware_state())
    c.ok(c.modes() == [0] * 6, 'alle Motoren in Reset', str(c.modes()))
    c.ok(sum(c.counted(RELEASING).values()) == 0, 'kein Motor bekam Freigabe, Sollwert oder Schreibbefehl', str(c.zustand['gezaehlt']))
    seen = 'keine Nachricht' if c.states is None else fmt(c.q_seen())
    print(f'         Hinweis: joint_states bei inaktiver Hardware: {seen}')

    c.ok(c.waechter is not None and c.waechter['fenster_offen'] is False and c.blocked() == 0,
         'der Wächter läuft, sein Fenster ist zu', str(c.waechter))

    programs, users, asked = shared_memory()
    c.ok(len(programs) >= 4 and (not users or asked), 'kein Programm des Arms hängt am gemeinsamen Speicher',
         f'{len(programs)} Programme' if not users else f"{', '.join(users)}{', von der Umgebung verlangt' if asked else ''}")
    found = heard_from_outside(c)
    c.ok(not found or netz.offen(), 'kein Programm des Arms ist aus dem Heimnetz erreichbar', ', '.join(found))

    print('2. Freigabe am Wächter vorbei')
    request = SetHardwareComponentState.Request(name=HARDWARE, target_state=State(id=State.PRIMARY_STATE_ACTIVE, label='active'))
    result = c.call(SetHardwareComponentState, 'controller_manager/set_hardware_component_state', request, timeout=30.0)
    c.wait(2.0)
    c.ok(not result.ok and c.hardware_state() != 'active', 'die Hardware wird nicht aktiv', c.hardware_state())
    c.ok(c.modes() == [0] * 6, 'alle Motoren bleiben in Reset', str(c.modes()))
    c.ok(sum(c.counted(['enable']).values()) == 0 and c.blocked() > 0, 'kein Freigabebefehl kam bei einem Motor an',
         f'{c.blocked()} gesperrt')

    if not netz.offen():
        closed = netz.umgebung()
        program = subprocess.Popen([sys.executable, '-c', OPEN_PROGRAM, '/roboterarm_pruefung/offen'],
                                   env={k: v for k, v in os.environ.items() if k not in closed},
                                   stderr=subprocess.DEVNULL)
        try:
            c.ok(heard_from_outside(c, 10.0) != [], 'jemand startet ein Programm des Arms ohne die Netzwerkeinstellung')
            refused(c, 'der Wächter verweigert die Freigabe und nennt es', 'Heimnetz', f'offen (Prozess {program.pid})')
        finally:
            program.terminate()
            program.wait(10.0)

    print('3. Freigabe über den Wächter, wie durch eine Person')
    c.ok(c.zustand['momentgrenze'] != limits, 'vorher stehen die Momentgrenzen der Motoren ab Werk',
         str(c.zustand['momentgrenze']))
    result = c.call(SetBool, 'arm/freigeben', SetBool.Request(data=True), timeout=30.0)
    c.wait(2.0)
    c.ok(c.zustand['momentgrenze'] == limits, 'jeder Motor hat seine Momentgrenze aus motoren.yaml',
         str(c.zustand['momentgrenze']))
    c.ok(c.waechter['momentgrenzen'] is not None and len(c.waechter['momentgrenzen']) == 6,
         'der Wächter hat sie von allen sechs Motoren bestätigt bekommen', str(c.waechter['momentgrenzen']))
    c.ok(result.success and c.hardware_state() == 'active', 'Hardware ist aktiv', f'{c.hardware_state()}, {result.message}')
    c.ok(c.modes() == [2] * 6, 'alle Motoren in Run', str(c.modes()))
    c.ok(c.waechter['fenster_offen'] is False and c.waechter['durchgelassen'] == 6, 'das Fenster ist wieder zu',
         f"{c.waechter['durchgelassen']} Freigabebefehle durchgelassen")
    nothing_destroyed(c)
    c.ok(max(abs(v) for v in c.q_true()) < 1.0, 'der Arm bleibt beim Freigeben ruhig', fmt(c.q_true()))
    c.ok(c.seen_matches_truth(), 'joint_states stimmt mit der Attrappe überein', fmt(c.q_seen()))

    print('4. Bahnregler einschalten')
    request = SwitchController.Request(activate_controllers=['arm_controller'], strictness=SwitchController.Request.STRICT,
                                       timeout=Duration(sec=5))
    result = c.call(SwitchController, 'controller_manager/switch_controller', request, timeout=20.0)
    c.wait(2.0)
    c.ok(result.ok and c.controller_state('arm_controller') == 'active', 'Bahnregler ist aktiv')
    c.ok(max(abs(v) for v in c.q_true()) < 1.0, 'der Arm hält die Ruhestellung', fmt(c.q_true()))

    print('5. Fahrt nach Bereit in 8 s')
    fastest, late = drive_to_bereit(c)
    error = max(abs(a - b) for a, b in zip(c.q_true(), BEREIT))
    c.ok(error < 1.0, 'Bereit erreicht', f'ist {fmt(c.q_true())}, größte Abweichung {error:.2f} Grad')
    c.ok(fastest < 0.5, 'kein Gelenk war schneller als 0,5 rad/s', f'{fastest:.2f} rad/s')
    if not c.bruecke:                                    # über das USB-Board kommen Rahmen ohne Zeitstempel an
        c.ok(late is not None and late['max'] < 50.0, 'die Sollwerte kommen durch den Wächter rasch an (unter 50 ms)',
             f"Alter Median {late['median']} ms, 99 % unter {late['p99']} ms, höchstens {late['max']} ms" if late
             else 'keine Messung')
    takt = (c.zustand or {}).get('takt')
    if takt:                                             # Gleichtakt: das Alter oben ist Simulationszeit
        lat = takt.get('latenz_ms') or {}
        print(f"         Hinweis: Gleichtakt mit {takt.get('echtzeit', '?')}-facher Echtzeit. Antwort des Treibers je "
              f"Takt in Wanduhr: Median {lat.get('median', '?')} ms, 99 % unter {lat.get('p99', '?')} ms. "
              f"{takt.get('unvollstaendig', 0)} von {takt.get('takte', 0)} Takten ohne alle Sollwerte.")
        c.ok(takt.get('luecke_ms', 1e9) < 250.0, 'kein Motor wartet länger als 0,25 s Wanduhr auf einen Sollwert',
             f"längste Lücke {takt.get('luecke_ms', '?')} ms, der Wächter hält nach 500 ms selbst")
    if c.bruecke:
        zeit = c.bruecke['antwort_ms'] or {'median': 1e9, 'max': 1e9}
        c.ok(c.bruecke['verworfen'] == 0 and zeit['median'] < 10.0, 'die Brücke bringt jeden Rahmen ans Board',
             f"{c.bruecke['gesendet']} gesendet, {c.bruecke['verworfen']} verworfen, {c.bruecke['ersetzt']} durch neuere "
             f"ersetzt, {c.bruecke['ohne_antwort']} ohne Antwort, Antwort nach {zeit['median']} ms, höchstens {zeit['max']} ms")
    c.ok(c.seen_matches_truth(), 'joint_states stimmt mit der Attrappe überein', fmt(c.q_seen()))
    efforts = [c.truth.effort[c.truth.name.index(n)] for n in JOINTS]
    print(f'         Haltemomente in Nm: {fmt(efforts)}')

    print('6. 0,85 kg am Greifpunkt')
    for _ in range(5):
        c.payload.publish(Float64(data=0.85))
        c.wait(0.1)
    c.wait(3.0)
    error = max(abs(a - b) for a, b in zip(c.q_true(), BEREIT))
    efforts = [c.truth.effort[c.truth.name.index(n)] for n in JOINTS]
    c.ok(error < 2.0, 'Abweichung mit Last bleibt unter 2 Grad', f'{error:.2f} Grad')
    c.ok(all(abs(e) < g - 0.3 for e, g in zip(efforts, at_joint)), 'kein Motor steht an seiner Momentgrenze',
         f'Grenzen am Gelenk {fmt(at_joint)} Nm')
    print(f'         Haltemomente in Nm: {fmt(efforts)}')
    c.payload.publish(Float64(data=0.0))
    c.wait(1.0)

    nothing_destroyed(c)

    print('7. Kurzer Aussetzer am Bus im Betrieb, 0,3 s')
    gap(c)

    print('8. Kurzer Ausfall des Motorstroms im Betrieb, 0,3 s')
    power_dip(c, 0.3)
    hanging, jumps = c.q_true(), c.waechter['ohne_moment']
    hw, ctrl = c.release()
    c.ok(hw and ctrl, 'eine Person gibt neu frei, Hardware und Bahnregler sind aktiv')
    moved = max(abs(a - b) for a, b in zip(c.q_true(), hanging))
    c.ok(moved < 2.0, 'der Arm bleibt dabei hängen und springt nicht zum alten Sollwinkel Bereit',
         f'bewegt höchstens {moved:.1f} Grad')
    c.ok(c.waechter['ohne_moment'] > jumps, 'der Wächter gab den alten Sollwinkel des Treibers ohne Moment weiter',
         f"{c.waechter['ohne_moment'] - jumps} Sollwerte ohne Moment")
    c.ok(c.waechter['ohne_moment_bis_regler'] is False, 'seit der Bahnregler läuft, gehen die Sollwerte wieder durch')
    reports_again(c)

    print('9. Bus fällt länger aus')
    drive_to_bereit(c)
    outage(c, 'sim/bus', 'Der Bus')
    if c.bruecke:
        print('9. Jemand zieht im Betrieb das USB-Kabel')
        outage(c, 'sim/usb', 'Das USB-Kabel')
        c.ok(c.bruecke['verbunden'], 'die Brücke hat das Board von selbst wiedergefunden')

    print('11. Motorstrom fällt bei gehobenem Arm 0,15 s aus')
    drive_to_bereit(c, GEHOBEN)
    c.ok(c.q_true()[1] > 80.0, 'J2 ist gehoben', fmt(c.q_true()))
    power_cycle(c, off=0.15)
    c.wait(5.0)
    q = c.q_true()
    c.ok(abs(q[1]) < 12 and abs(q[3]) < 8, 'der Arm ist in die Hängestellung gesackt', fmt(q))
    refused(c, 'der Wächter merkt, dass J2 in der falschen Motorumdrehung zählt', 'arm_j2', 'Motorumdrehungen')
    c.call(SetBool, 'sim/werkszaehlung', SetBool.Request(data=True))
    power_cycle(c)
    refused(c, 'er merkt auch, wenn die Motoren wie ab Werk zählen', 'arm_j5', 'zero_sta')
    c.call(SetBool, 'sim/werkszaehlung', SetBool.Request(data=False))
    power_cycle(c)
    hw, ctrl = c.release()
    c.ok(hw and ctrl, 'nach Aus- und Einschalten am hängenden Arm lässt er sich wieder freigeben')
    reports_again(c)
    c.call(SetBool, 'arm/freigeben', SetBool.Request(data=False), timeout=30.0)
    c.wait(1.0)

    print('12. Zu schwere Last: 3 kg am Greifpunkt in Bereit')
    hw, ctrl = c.release()
    c.ok(hw and ctrl, 'eine Person gibt neu frei, Hardware und Bahnregler sind aktiv')
    drive_to_bereit(c)
    error = max(abs(a - b) for a, b in zip(c.q_true(), BEREIT))
    c.ok(error < 1.0, 'Bereit erreicht', f'größte Abweichung {error:.2f} Grad')
    for _ in range(5):
        c.payload.publish(Float64(data=3.0))
        c.wait(0.1)
    strongest = [0.0] * 6
    frist = uhr.Frist(c, 3.0)
    while frist.laeuft():
        c.wait(0.05)
        strongest = [max(a, abs(c.truth.effort[c.truth.name.index(n)])) for a, n in zip(strongest, JOINTS)]
    q = c.q_true()
    c.ok(abs(q[3] - BEREIT[3]) > 45.0, 'J4 gibt an seiner Momentgrenze nach, statt die Last zu halten', fmt(q))
    c.ok(all(e <= g + 0.05 for e, g in zip(strongest, at_joint)), 'kein Motor gab mehr als seine Momentgrenze',
         f'höchstens {fmt(strongest)} Nm am Gelenk')
    c.ok(c.modes() == [2] * 6, 'alle Motoren bleiben in Run', str(c.modes()))
    result = c.call(SetBool, 'arm/freigeben', SetBool.Request(data=False), timeout=60.0)
    c.payload.publish(Float64(data=0.0))
    c.wait(4.0)
    c.ok(result.success and c.modes() == [0] * 6, 'eine Person schaltet ab, der Arm geht nach unten, die Motoren aus',
         result.message)
    q = c.q_true()
    c.ok(abs(q[1]) < 12 and abs(q[3]) < 8, 'ohne Last hängt der Arm', fmt(q))

    print('13. Sollwert hinter der Grenze: J1 nach +20 Grad, der Treiber lässt höchstens +13 Grad zu')
    hw, ctrl = c.release()
    c.ok(hw and ctrl, 'eine Person gibt neu frei, Hardware und Bahnregler sind aktiv')
    enables = c.counted(['enable'])
    start = c.q_true()
    goal = [math.radians(v) for v in start]
    goal[0] = math.radians(20.0)
    msg = JointTrajectory(joint_names=JOINTS)
    msg.points.append(JointTrajectoryPoint(positions=goal, velocities=[0.0] * 6, time_from_start=Duration(sec=10)))
    c.trajectory.publish(msg)
    highest = -90.0
    frist = uhr.Frist(c, 12)
    while frist.laeuft():
        c.wait(0.05)
        highest = max(highest, c.q_true()[0])
    c.ok(highest < 13.5, 'J1 kam nicht über die Grenze des Treibers', f'höchstens {highest:.1f} Grad')
    state = c.hardware_state()
    c.ok(state != 'active', 'der Treiber hat den Sollwert abgelehnt und einen Fehler gemeldet', state)
    held = c.q_true()
    c.wait(2.0)
    c.ok(stage(c) == 'haelt' and c.modes() == [2] * 6 and max(abs(a - b) for a, b in zip(c.q_true(), held)) < 0.5,
         'der Wächter hält den Arm dort', f'{fmt(c.q_true())}, {c.modes()}')
    c.ok(c.counted(['enable']) == enables, 'niemand hat von selbst neu freigegeben')

    print('14. Neue Freigabe nach dem abgelehnten Sollwert')
    result = c.call(SetBool, 'arm/freigeben', SetBool.Request(data=True), timeout=30.0)
    c.wait(2.0)
    c.ok(not result.success and c.hardware_state() != 'active',
         'sie scheitert: der Treiber behält den abgelehnten Sollwert, erst ein Neustart der Steuerung hilft',
         result.message)
    c.ok(stage(c) == 'haelt' and c.modes() == [2] * 6 and max(abs(a - b) for a, b in zip(c.q_true(), held)) < 0.5,
         'der Arm hält dabei weiter', str(c.modes()))
    result = c.call(SetBool, 'arm/freigeben', SetBool.Request(data=False), timeout=60.0)
    c.wait(1.0)
    c.ok(result.success and c.modes() == [0] * 6, 'eine Person senkt ihn ab, die Motoren sind aus', result.message)
    q = c.q_true()
    c.ok(abs(q[1]) < 12 and abs(q[3]) < 8, 'der Arm hängt', fmt(q))

    nothing_destroyed(c, erlaubt=5)
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
