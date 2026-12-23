#!/usr/bin/env python3
"""Ablaufprüfung der Bahnplanung in der Simulation.

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup planung_sim.launch.py

Dann dieses Skript ausführen. Es gibt Hardware und Bahnregler frei, wie es eine
Person tun würde, und prüft:

  1. Ruhe nach Bereit und zurück: Pilz lehnt die gerade Fahrt ab, weil sie den Tisch
     trifft. OMPL findet einen Weg, der Arm fährt genau diese Bahn.
     Dazu „Kamera vorn“ als Zwischenhalt: J5 im Hängen zu drehen lehnt MoveIt ab, auch
     zusammen mit J4. Erst J4 heben, dann J5 drehen geht gerade, und genauso zurück.
  2. Griffkarte: für eine Dose an 30 Stellen auf dem Tisch Vorgriff, Anfahrt und
     Anheben planen, jeweils aus Ruhe, nur rechnen.
  3. Ablehnungen: Ziel im Tisch, Ziel außer Reichweite, Ziel hinter einer Gelenkgrenze.
  4. Einen ganzen Griff fahren: greifen, anheben, absetzen, loslassen, zurück nach Ruhe.

Jede geplante Bahn prüft zusätzlich roboterarm_planning.pruefung mit der genauen
Oberfläche der Glieder gegen die Prüfszene. Es ist kein echter Bus beteiligt.
Bericht als JSON nach dem ersten Argument, wenn eins angegeben ist.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.node import Node
from collections import deque

from control_msgs.msg import JointTrajectoryControllerState
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from std_msgs.msg import String

from roboterarm_planning import griff, griffablauf, szene
from moveit_msgs.msg import MoveItErrorCodes

from roboterarm_planning.planer import JOINTS, OMPL, Planer, error_name
from roboterarm_planning.pruefung import ArmGeometry, check_path
from roboterarm_robstride import netz
from roboterarm_sim import uhr

HARDWARE = 'RoboterarmRobstride'
RUHE = [0.0] * 6
BEREIT = [math.radians(v) for v in (0, 35, 0, 90, 90, -20)]
UNTERARM_VOR = [math.radians(v) for v in (0, 0, 0, 50, 0, 0)]
KAMERA_VORN = [math.radians(v) for v in (0, 0, 0, 50, 90, 0)]       # SRDF, contracts/gelenke.md
J5_IM_HAENGEN = [math.radians(v) for v in (0, 0, 0, 0, 90, 0)]
BEYOND_EDGE = (0.05, 0.12, 0.19, 0.26, 0.33, 0.40)
LATERAL = (-0.25, -0.15, -0.05, 0.05, 0.15)


class Check(Node):
    def __init__(self):
        super().__init__('ablauf_planung')
        self.failed = 0
        self.truth, self.zustand = None, None
        self.recent = deque(maxlen=4)      # 0,2 s der wahren Geschwindigkeit
        self.reset_speed()
        self.create_subscription(JointState, 'sim/joint_states', self.on_truth, 10)
        self.create_subscription(JointTrajectoryControllerState, 'arm_controller/controller_state', self.on_ctrl, 50)
        self.create_subscription(String, 'sim/zustand', lambda m: setattr(self, 'zustand', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.planer = Planer(self)
        self.clients_ = {}
        self.gleichtakt = uhr.folge_simulationsuhr(self)      # im Gleichtakt in Simulationszeit warten

    def reset_speed(self):
        self.fastest_raw = self.fastest_mean = self.fastest_cmd = 0.0

    def on_truth(self, msg):
        self.truth = msg
        self.recent.append(np.abs(msg.velocity))
        self.fastest_raw = max([self.fastest_raw] + [abs(v) for v in msg.velocity])
        if len(self.recent) == self.recent.maxlen:
            self.fastest_mean = max(self.fastest_mean, float(np.mean(self.recent, axis=0).max()))

    def on_ctrl(self, msg):
        if msg.reference.velocities:
            self.fastest_cmd = max([self.fastest_cmd] + [abs(v) for v in msg.reference.velocities])

    def check_speed(self):
        """Sollwert höchstens 0,5 rad/s; wahre Geschwindigkeit über 0,2 s gemittelt höchstens 0,55 rad/s.

        Einzelne Spitzen entstehen, wenn der Regelkreis in der Testumgebung kurz hängt. Sie werden mit ausgegeben.
        """
        self.ok(self.fastest_cmd <= 0.5, 'Sollwert kein Gelenk schneller als 0,5 rad/s', f'{self.fastest_cmd:.2f} rad/s')
        self.ok(self.fastest_mean <= 0.55, 'wahre Geschwindigkeit über 0,2 s höchstens 0,55 rad/s',
                f'{self.fastest_mean:.2f} rad/s, einzelne Spitze {self.fastest_raw:.2f} rad/s')
        return {'sollwert': round(self.fastest_cmd, 3), 'gemittelt': round(self.fastest_mean, 3),
                'spitze': round(self.fastest_raw, 3)}

    def wait(self, seconds):
        uhr.warte(self, seconds)

    def call(self, srv_type, name, request, timeout=20.0):
        client = self.clients_.setdefault(name, self.create_client(srv_type, name))
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Dienst {name} fehlt')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()

    def ok(self, condition, text, detail=''):
        self.failed += 0 if condition else 1
        print(('  ok     ' if condition else '  FEHLER ') + text + (f'  [{detail}]' if detail else ''), flush=True)
        return condition

    def q_true(self):
        return np.array([self.truth.position[self.truth.name.index(n)] for n in JOINTS])

    def controller_state(self, name):
        result = self.call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        return next((c.state for c in result.controller if c.name == name), 'fehlt')

    def release(self):
        """Die zwei Freigabeschritte, die sonst eine anwesende Person auslöst."""
        ok_hw = self.call(SetBool, 'arm/freigeben', SetBool.Request(data=True)).success   # über den Wächter (A4)
        self.wait(1.0)
        request = SwitchController.Request(activate_controllers=['arm_controller'],
                                           strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        ok_ctrl = self.call(SwitchController, 'controller_manager/switch_controller', request).ok
        self.wait(2.0)
        return ok_hw and ok_ctrl


def deg(q):
    return ' '.join(f'{math.degrees(v):.1f}' for v in q)


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    c = Check()
    report = {'positionen': [], 'ablehnungen': {}, 'planzeiten': []}
    share = Path(get_package_share_directory('roboterarm_description'))
    import xacro
    geometry = ArmGeometry(xacro.process_file(str(share / 'urdf' / 'roboterarm.urdf.xacro')).toxml(),
                           share / 'meshes' / 'visual')
    scene = szene.load()
    p = c.planer
    print('Warte auf MoveIt, Attrappe und Regler ...', flush=True)
    end = time.time() + 60
    while time.time() < end:
        try:
            if p.wait(1.0) and c.truth is not None and c.controller_state('arm_controller') == 'inactive':
                break
        except RuntimeError:
            pass
        c.wait(0.5)
    c.wait(3.0)

    def independent(result, extra=(), skip=()):
        hit = check_path(geometry, scene, JOINTS, result.positions, extra=extra, skip=skip)
        return 'frei' if hit is None else f'{hit[1]} in {hit[2]}'

    print('0. Freigabe wie durch eine Person')
    c.ok(c.release(), 'Hardware und Bahnregler aktiv')
    c.ok(np.abs(c.q_true()).max() < math.radians(1), 'der Arm hängt in Ruhe', deg(c.q_true()))

    def drive(name, result, extra=(), skip=()):
        """Unabhängig prüfen, dann genau diese Bahn fahren und nachsehen, ob der Arm ankommt."""
        if not c.ok(result.ok, f'{name} geplant', f'{repr(result)}, {result.duration:.1f} s'):
            return False
        found = independent(result, extra, skip)
        if not c.ok(found == 'frei', f'{name}: genaue Oberfläche trifft nichts', found):
            return False
        code = p.execute(result)
        c.wait(1.5)
        error = np.degrees(np.abs(c.q_true() - np.array(result.end))).max()
        c.ok(code == MoveItErrorCodes.SUCCESS, f'{name} gefahren', error_name(code))
        return c.ok(error < 1.5, f'{name}: Arm steht am Ende der Bahn', f'größte Abweichung {error:.2f} Grad')

    print('1. Ruhe nach Bereit und zurück')
    c.reset_speed()
    there, pilz = p.joints(BEREIT, start=RUHE)
    c.ok(pilz is not None and not pilz.ok, 'Pilz lehnt die gerade Fahrt ab', repr(pilz))
    c.ok(there.pipeline == OMPL, 'OMPL sucht den Weg')
    drive('Ruhe nach Bereit', there)
    back, pilz = p.joints(RUHE, start=p.start(c.q_true()))
    drive('Bereit nach Ruhe', back)
    report['fahrt'] = {'hin': repr(there), 'zurueck': repr(back), 'geschwindigkeit': c.check_speed()}

    print('1b. Kamera vorn als Zwischenhalt: erst J4, dann J5')
    for text, goal in (('J5 im Hängen zu drehen', J5_IM_HAENGEN), ('J4 und J5 zugleich zu bewegen', KAMERA_VORN)):
        refused, _ = p.joints(goal, start=RUHE, fallback=False)
        c.ok(not refused.ok, f'Pilz lehnt es ab, {text}', repr(refused))
    for name, goal in (('J4 heben', UNTERARM_VOR), ('J5 drehen', KAMERA_VORN), ('J5 zurück', UNTERARM_VOR), ('J4 senken', RUHE)):
        leg, _ = p.joints(goal, start=p.start(c.q_true()), fallback=False)
        if not drive(f'Kamera vorn, {name}', leg):
            break

    print('2. Griffkarte für eine Dose, aus Ruhe, nur gerechnet')
    reachable, surprises = 0, []
    for beyond in BEYOND_EDGE:
        for lateral in LATERAL:
            x = scene.table_front_x + beyond
            can = scene.place('dose', 'dose', x, lateral)
            can = szene.Cylinder('dose', (can.center[0], can.center[1], can.center[2] + 0.001), can.radius, can.height)
            p.add([can])
            t0 = time.time()

            def check(step, result, can=can):
                found = independent(result, [can] if step != 'Anheben' else [],
                                    {('arm_link6', 'dose')} if step == 'Anfahrt' else set())
                if found != 'frei':
                    surprises.append((step, x, lateral, found))
                return found == 'frei'

            out = griffablauf.plan_grasp(p, 'dose', (x, lateral), can.center[2], RUHE, check=check)
            p.remove(['dose'])
            entry = {'x': round(x, 3), 'y': lateral, 'ok': out.ok, 'grund': out.reason,
                     'rechenzeit': round(time.time() - t0, 1)}
            if out.ok:
                entry.update(drehung=out.grasp.yaw_deg, neigung=out.grasp.pitch_deg,
                             planer=[f'{r.pipeline.split("_")[0]}/{r.planner}' for _, r in out.steps],
                             fahrzeit=round(sum(r.duration for _, r in out.steps), 1))
            report['positionen'].append(entry)
            reachable += out.ok
            detail = (f"Drehung {entry['drehung']:+d}°, Neigung {entry['neigung']}°, {entry['fahrzeit']} s, "
                      f"{' '.join(entry['planer'])}" if out.ok else out.reason)
            print(f"  {'ja  ' if out.ok else 'nein'} {beyond * 100:4.0f} cm hinter der Kante, seitlich "
                  f"{lateral * 100:+4.0f} cm: {detail}", flush=True)
    report['abweichungen'] = surprises
    c.ok(not surprises, 'MoveIt und die genaue Prüfung sind sich bei jeder Bahn einig', str(surprises))
    c.ok(reachable >= 15, 'die Dose ist an vielen Stellen greifbar', f'{reachable} von {len(report["positionen"])}')

    print('3. Ablehnungen')
    q = griff.candidates((scene.table_front_x + 0.2, 0.0), scene.table_top_z - 0.02)[0]
    r = p.pose(q.position, q.quaternion, start=BEREIT)
    report['ablehnungen']['im_tisch'] = error_name(r.code)
    c.ok(not r.ok, 'Ziel im Tisch wird abgelehnt', error_name(r.code))
    q = griff.candidates((0.9, 0.0), scene.table_top_z + 0.06)[0]
    r = p.pose(q.position, q.quaternion, start=BEREIT)
    report['ablehnungen']['zu_weit'] = error_name(r.code)
    c.ok(not r.ok, 'Ziel außer Reichweite wird abgelehnt', error_name(r.code))
    r, _ = p.joints([math.radians(30)] + BEREIT[1:], start=BEREIT, fallback=False)
    report['ablehnungen']['gelenkgrenze'] = error_name(r.code)
    c.ok(not r.ok, 'Ziel hinter der Grenze von J1 wird abgelehnt', error_name(r.code))

    print('4. Einen ganzen Griff fahren')
    candidates = [e for e in report['positionen'] if e['ok']]
    target = min(candidates, key=lambda e: abs(e['x'] - (scene.table_front_x + 0.19)) + abs(e['y'] + 0.05)) if candidates else None
    if c.ok(target is not None, 'eine greifbare Stelle gewählt', '' if target is None else f"x {target['x']}, y {target['y']}"):
        can = scene.place('dose', 'dose', target['x'], target['y'])
        can = szene.Cylinder('dose', (can.center[0], can.center[1], can.center[2] + 0.001), can.radius, can.height)
        p.add([can])
        c.reset_speed()
        skips = {'Vorgriff': ([can], set()), 'Anfahrt': ([can], {('arm_link6', 'dose')}), 'Anheben': ((), set())}
        out = griffablauf.plan_grasp(p, 'dose', (target['x'], target['y']), can.center[2], p.start(c.q_true()),
                                     drive=lambda step, r: drive(step, r, *skips[step]))
        if c.ok(out.ok, 'gegriffen und angehoben', out.reason):
            g = out.grasp
            down = p.pose(g.position, g.quaternion, start=p.start(c.q_true()), linear=True)
            drive('Absetzen', down)
            p.detach('dose')
            p.allow('dose', 'arm_link6', True)
            away = p.pose(g.pre, g.quaternion, start=p.start(c.q_true()), linear=True)
            drive('Zurückziehen', away, [can], {('arm_link6', 'dose')})
            p.allow('dose', 'arm_link6', False)
            home, _ = p.joints(RUHE, start=p.start(c.q_true()))
            drive('Zurück nach Ruhe', home, [can])
            c.ok(np.degrees(np.abs(c.q_true())).max() < 1.5, 'der Arm hängt wieder in Ruhe', deg(c.q_true()))
        report['griff'] = {'ziel': target, 'geschwindigkeit': c.check_speed()}
        p.remove(['dose'])

    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
