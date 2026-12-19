#!/usr/bin/env python3
"""Ablaufprüfung Hinsehen, nachmessen, annähern in der Simulation (C2 und C4, Stufe „gerechnet“).

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup nachmessen_sim.launch.py

Für acht Plätze auf dem Tisch: ein Gegenstand steht dort, gemeldet wird eine
Stelle 1 bis 5 cm daneben, so ungenau wie die OAK. Der Arm schaut von oben auf
die Stelle, misst, fährt näher, misst noch einmal und fährt den Vorgriff an,
noch ohne zuzugreifen, und kehrt nach Ruhe zurück. Gemessen wird an der wahren Stellung der Attrappe:

  - die Lage des Gegenstands auf 5 mm (C2)
  - der Greifpunkt steht auf 3 mm vor dem Gegenstand (C4)

Es ist kein echter Bus und keine echte Kamera beteiligt.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from roboterarm_nachmessen import kuenstlich
from roboterarm_nachmessen.ablauf import FIRST_LOOK, SECOND_LOOK, Looker, unknown_volume
from roboterarm_planning import griff, griffablauf, szene
from roboterarm_planning.planer import Planer

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
PLACES = 8
KINDS = ('dose', 'becher', 'schachtel')
RUHE = [0.0] * 6     # hängend neben dem Tisch: von hier beginnt jeder Platz


class Check(Node):
    def __init__(self):
        super().__init__('ablauf_nachmessen')
        self.failed = 0
        self.truth = None
        self.create_subscription(JointState, 'sim/joint_states', lambda m: setattr(
            self, 'truth', np.array([m.position[m.name.index(n)] for n in JOINTS])), 10)
        self.objects = self.create_publisher(String, 'sim/gegenstaende',
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.clients_ = {}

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

    def release(self):
        request = SetHardwareComponentState.Request(name='RoboterarmRobstride', target_state=State(
            id=State.PRIMARY_STATE_ACTIVE, label='active'))
        a = self.call(SetHardwareComponentState, 'controller_manager/set_hardware_component_state', request).ok
        time.sleep(1.0)
        request = SwitchController.Request(activate_controllers=['arm_controller'],
                                           strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        return a and self.call(SwitchController, 'controller_manager/switch_controller', request).ok

    def controller_state(self, name):
        result = self.call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        return next((c.state for c in result.controller if c.name == name), 'fehlt')


def body_for_moveit(m, kind):
    """The measured object as a collision body: an upright cylinder around it."""
    r = max(m.width, m.length) / 2 if kind == 'schachtel' else m.width / 2
    if kind == 'schachtel':
        r = math.hypot(m.width, m.length) / 2
    # 1 mm über dem Tisch: hängt der Gegenstand später am Greifer, berührt er sonst schon beim Anheben den Tisch
    return szene.Cylinder('ziel', (m.center[0], m.center[1], m.table_z + 0.001 + m.height / 2), r + 0.002, m.height - 0.002)


def one_place(c, looker, planer, sc, kind, x, y, hint, entry, scene, place_all, lateral_all):
    """Look, measure, look closer, measure again, drive to the pre-grasp pose. scene: bodies now in MoveIt."""
    unknown = unknown_volume(hint, sc.table_top_z)
    planer.add([unknown])
    scene[:] = [unknown]
    looker.spin(1.0)

    q, look = looker.view_pose([hint[0], hint[1], sc.table_top_z + 0.06], FIRST_LOOK, extra=[unknown])
    if not c.ok(q is not None, 'Suchblick gefunden'):
        return
    ok, text = looker.drive(q, extra=[unknown])
    if not c.ok(ok, 'Suchblick angefahren', text):
        return
    first = looker.measure(hint, kind)
    if not c.ok(first.ok, 'erste Messung', first.reason):
        return
    e1 = np.linalg.norm(first.center[:2] - [x, y])
    # jetzt ist der Gegenstand bekannt: statt des groben Zylinders der gemessene Körper
    planer.remove(['unbekannt'])
    scene.clear()
    target = body_for_moveit(first, kind)
    planer.add([target])
    scene[:] = [target]
    q, look2 = looker.view_pose([first.center[0], first.center[1], sc.table_top_z + first.height / 2],
                                SECOND_LOOK, extra=[target])
    second = first
    if q is not None and looker.drive(q, extra=[target])[0]:
        second = looker.measure(first.center[:2], kind)
    if not second.ok:
        second = first
    e2 = np.linalg.norm(second.center[:2] - [x, y])
    place_all.append(e2)
    entry.update(erste_messung_mm=round(e1 * 1000, 2), zweite_messung_mm=round(e2 * 1000, 2),
                 naeher=look2 is not None, breite_mm=round(second.width * 1000, 1))
    c.ok(e2 < 0.005, 'Lage auf 5 mm', f'erste Messung {e1 * 1000:.2f} mm, zweite {e2 * 1000:.2f} mm daneben, '
                                      f'Breite {second.width * 1000:.1f} mm')

    planer.remove(['ziel'])
    scene.clear()
    target = body_for_moveit(second, kind)
    planer.add([target])
    scene[:] = [target]
    grip_z = sc.table_top_z + float(np.clip(second.height / 2, 0.03, 0.06))
    out = griffablauf.plan_grasp(planer, 'ziel', second.center[:2], grip_z, planer.start(looker.joints), body=target)
    if not c.ok(out.ok, 'Griff geplant', out.reason + (f' {out.tries}' if not out.ok else '')):
        return
    to_pre = out.steps[0][1]
    ok, text = looker.drive(to_pre.end, extra=[target])
    if not c.ok(ok, 'Vorgriff angefahren', text):
        return
    looker.spin(1.5)
    q_cmd = np.array(to_pre.end)
    looker.drive(q_cmd + (q_cmd - looker.joints), extra=[target])    # Nachstellen gegen den Durchhang
    looker.spin(1.5)
    real = looker.world.arm.grasp_point(c.truth)
    approach = out.grasp.rotation[:, 2]
    expected = np.array([x, y, grip_z]) - griff.PRE_GRASP * approach
    err = real[:3, 3] - expected
    along = float(err @ approach)
    lateral = float(np.linalg.norm(err - along * approach))
    lateral_all.append(lateral)
    entry.update(greifpunkt_quer_mm=round(lateral * 1000, 2), greifpunkt_laengs_mm=round(along * 1000, 2))
    c.ok(lateral <= 0.003, 'Greifpunkt auf 3 mm vor dem Gegenstand',
         f'quer {lateral * 1000:.2f} mm, längs {along * 1000:+.2f} mm')


def main():
    rclpy.init()
    c = Check()
    world = kuenstlich.World()
    planer = Planer(c)
    looker = Looker(c, planer, world)
    sc = world.scene
    report = []
    print('Warte auf MoveIt, Attrappen und Regler ...', flush=True)
    end = time.time() + 60
    while time.time() < end:
        try:
            if planer.wait(1.0) and c.truth is not None and looker.depth is not None \
                    and c.controller_state('arm_controller') == 'inactive':
                break
        except RuntimeError:
            pass
        looker.spin(0.5)
    looker.spin(2.0)
    print('0. Freigabe wie durch eine Person')
    c.ok(c.release(), 'Hardware und Bahnregler aktiv')
    looker.spin(2.0)


    rng = np.random.default_rng(12)
    lateral_all, place_all = [], []
    for i in range(PLACES):
        kind = KINDS[i % 3]
        x = sc.table_front_x + rng.uniform(0.08, 0.24)
        y = rng.uniform(-0.20, 0.10)
        yaw = rng.uniform(0, math.pi) if kind == 'schachtel' else 0.0
        a = rng.uniform(0, 2 * math.pi)
        miss = rng.uniform(0.01, 0.05)
        hint = np.array([x + miss * math.cos(a), y + miss * math.sin(a)])
        print(f'{i + 1}. {kind} bei x {x:.3f}, y {y:+.3f}, gemeldet {miss * 100:.1f} cm daneben', flush=True)
        c.objects.publish(String(data=json.dumps([[kind, 'ziel', x, y, yaw]])))
        entry = {'art': kind, 'x': round(x, 3), 'y': round(y, 3), 'gemeldet_daneben_mm': round(miss * 1000)}
        scene = []
        try:
            one_place(c, looker, planer, sc, kind, x, y, hint, entry, scene, place_all, lateral_all)
        finally:
            # jeder Platz endet in Ruhe, der Gegenstand steht dabei noch im Weg
            ok, text = looker.drive(RUHE, extra=scene)
            c.ok(ok, 'zurück nach Ruhe', text)
            if scene:
                planer.remove([b.name for b in scene])
            c.objects.publish(String(data='[]'))
            report.append(entry)

    if place_all:
        print(f'\nLage: Mittel {np.mean(place_all) * 1000:.2f} mm, größter Fehler {np.max(place_all) * 1000:.2f} mm')
    if lateral_all:
        print(f'Greifpunkt quer: Mittel {np.mean(lateral_all) * 1000:.2f} mm, größter Fehler {np.max(lateral_all) * 1000:.2f} mm')
    c.ok(len(lateral_all) == PLACES, 'alle Plätze bis zum Vorgriff', f'{len(lateral_all)} von {PLACES}')
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
