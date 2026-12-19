#!/usr/bin/env python3
"""Ablaufprüfung der Kalibrierung in der Simulation (B3 bis B5 in der Stufe „gerechnet“).

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup kalibrierung_sim.launch.py

Die Simulation hat eingebaute Fehler: Nullpunktfehler an allen sechs Motoren
und einen verschobenen Kamerasitz. Dieses Skript gibt frei, wie es eine
Person tun würde, und prüft:

  1. Der Arm fährt die 24 Lagen am Wandbrett an, jede aus derselben Richtung,
     die Kamera-Attrappe liefert je 8 Bilder, die Ecken werden gemittelt.
  2. Die Ausgleichsrechnung findet die Nullpunkte von J2 bis J5 und den
     Kamerasitz wieder. J1 steckt danach in der Brettlage, J6 im Kamerasitz.
  3. Die Kalibrierdatei wird geschrieben, eine alte bleibt als Rückfall.
  4. B5: Der Arm fährt die Fingerspitze 25 mm vor vier Brettecken, einmal mit
     und einmal ohne Kalibrierung, und stellt einmal nach. Gemessen wird an der
     wahren Stellung. Getrennt ausgewiesen: der Fehler des Modells allein.

Es ist kein echter Bus und keine echte Kamera beteiligt.
Bericht als JSON nach dem ersten Argument, wenn eins angegeben ist.
"""
import json
import math
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers, SetHardwareComponentState, SwitchController
from lifecycle_msgs.msg import State
from rclpy.node import Node
from sensor_msgs.msg import JointState

from roboterarm_kalibrierung import aufbau, datei, geo
from roboterarm_kalibrierung.aufnahme import Recorder, deg
from roboterarm_kalibrierung.kamera_node import seat_with_error
from roboterarm_kalibrierung.lagen import SEEDS_DEG
from roboterarm_kalibrierung.modell import JOINTS
from roboterarm_planning.planer import Planer
from roboterarm_planning.pruefung import check_path

# eingebaute Fehler, wie in kalibrierung_sim.launch.py
NULLPUNKTE = np.radians([0.3, 0.6, -0.4, 0.5, -0.5, 0.2])
SITZ_MM = [3.0, -2.0, 4.0]
SITZ_GRAD = [0.8, -0.5, 1.2]
FINGER = 0.019          # Fingerspitze vor dem Greifpunkt
VOR_DER_ECKE = 0.025


class Check(Node):
    def __init__(self):
        super().__init__('ablauf_kalibrierung')
        self.failed = 0
        self.truth = None
        self.create_subscription(JointState, 'sim/joint_states', self.on_truth, 10)
        self.clients_ = {}

    def on_truth(self, msg):
        self.truth = np.array([msg.position[msg.name.index(n)] for n in JOINTS])

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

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
        self.wait(1.0)
        request = SwitchController.Request(activate_controllers=['arm_controller'],
                                           strictness=SwitchController.Request.STRICT, timeout=Duration(sec=5))
        b = self.call(SwitchController, 'controller_manager/switch_controller', request).ok
        self.wait(2.0)
        return a and b

    def controller_state(self, name):
        result = self.call(ListControllers, 'controller_manager/list_controllers', ListControllers.Request())
        return next((c.state for c in result.controller if c.name == name), 'fehlt')


def main():
    rclpy.init()
    c = Check()
    setup = aufbau.Setup()
    arm = setup.arm
    report = {}
    planer = Planer(c)
    skip = {('arm_base_link', b.name) for b in setup.scene.obstacles}

    def check(result):
        hit = check_path(setup.geometry, setup.scene, JOINTS, result.positions, skip=skip)
        return None if hit is None else f'{hit[1]} in {hit[2]}'

    recorder = Recorder(c, planer, setup, check=check)
    print('Warte auf MoveIt, Attrappen und Regler ...', flush=True)
    end = time.time() + 60
    while time.time() < end:
        try:
            if planer.wait(1.0) and c.truth is not None and recorder.last_image is not None \
                    and c.controller_state('arm_controller') == 'inactive':
                break
        except RuntimeError:
            pass
        c.wait(0.5)
    c.wait(3.0)

    print('0. Freigabe wie durch eine Person')
    c.ok(c.release(), 'Hardware und Bahnregler aktiv')
    c.wait(1.0)
    reported = recorder.current()
    c.ok(np.degrees(np.abs(reported - (c.truth - NULLPUNKTE))).max() < 0.05,
         'der Treiber meldet die Winkel mit den eingebauten Nullpunktfehlern', deg(reported - c.truth))

    print('1. Lagen anfahren und aufnehmen')
    _, poses = datei.read_poses(aufbau.share('roboterarm_kalibrierung') / 'config' / 'lagen_wand.yaml')
    a = setup.cfg['aufnahme']
    t0 = time.time()
    views = recorder.run(poses, a['stillstand'], a['bilder'], a['vorlauf'])
    report['aufnahme_s'] = round(time.time() - t0)
    c.ok(len(views) == len(poses), 'alle Lagen aufgenommen', f'{len(views)} von {len(poses)} in {report["aufnahme_s"]} s')

    print('2. Ausgleichsrechnung')
    t0 = time.time()
    result = recorder.solve(views)
    report['rechnung_s'] = round(time.time() - t0, 1)
    found = np.degrees(result.offsets[1:5])
    built = np.degrees(NULLPUNKTE[1:5])
    report['nullpunkte'] = {'eingebaut': built.round(3).tolist(), 'gefunden': found.round(3).tolist(),
                            'streuung': [round(v, 3) for v in result.std.get('offsets_deg', [])]}
    c.ok(result.rms_px <= 1.5, 'Restfehler höchstens 1,5 Bildpunkte', f'{result.rms_px:.3f} px')
    c.ok(np.abs(found - built).max() < 0.1, 'Nullpunkte J2 bis J5 wiedergefunden',
         f'eingebaut {built.round(2).tolist()}, gefunden {found.round(3).tolist()}')
    seat_true = seat_with_error(arm, SITZ_MM, SITZ_GRAD)
    axis6 = arm.chain[5][2]
    expected_seat = geo.transform(geo.rot(axis6, NULLPUNKTE[5])) @ seat_true
    seat_mm = 1000 * np.linalg.norm(result.seat[:3, 3] - expected_seat[:3, 3])
    seat_deg = geo.angle_between(result.seat[:3, :3], expected_seat[:3, :3])
    report['kamerasitz'] = {'abweichung_mm': round(seat_mm, 3), 'abweichung_grad': round(seat_deg, 3)}
    c.ok(seat_mm < 1.0 and seat_deg < 0.2, 'Kamerasitz wiedergefunden, J6 steckt darin', f'{seat_mm:.2f} mm, {seat_deg:.3f} Grad')
    expected_board = geo.transform(geo.rot(arm.chain[0][2], -NULLPUNKTE[0])) @ setup.board_pose
    board_mm = 1000 * np.linalg.norm(result.board[:3, 3] - expected_board[:3, 3])
    c.ok(board_mm < 1.5, 'Brettlage wiedergefunden, J1 steckt darin', f'{board_mm:.2f} mm')

    print('3. Kalibrierdatei')
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / 'kalibrierung.yaml'
        datei.write(result, len(views), path, 'Simulation')
        _, backup = datei.write(result, len(views), path, 'Simulation')
        _, offsets, seat, _ = datei.read(path)
        c.ok(backup is not None and backup.exists(), 'eine neue Datei lässt die alte als Rückfall liegen', backup.name if backup else '')
        c.ok(np.allclose(offsets, result.offsets, atol=1e-6), 'die Datei liest sich zurück')

    print('4. B5: Fingerspitze 25 mm vor vier Brettecken')
    corner_ids = [0, 6, 28, 34]
    seeds = [np.radians(s) for s in SEEDS_DEG]
    report['ecken'] = {}
    nz = setup.board_pose[:3, 2]

    def tip_error(q_true, k):
        real = arm.grasp_point(q_true)
        tip = real[:3, 3] + FINGER * real[:3, 2]
        goal = (setup.board_pose @ np.append(setup.corners[k], 1))[:3] - VOR_DER_ECKE * nz
        e = tip - goal
        return np.linalg.norm(e - (e @ nz) * nz), abs(e @ nz)

    for label, offsets, board in (('ohne Kalibrierung', np.zeros(6), setup.board_pose),
                                  ('mit Kalibrierung', result.offsets, result.board)):
        rows = []
        for k in corner_ids:
            corner = (board @ np.append(setup.corners[k], 1))[:3]
            z = board[:3, 2]
            base = np.column_stack([np.cross(board[:3, 0], z), board[:3, 0], z])
            q_model = None
            for roll in (0, 90, -90, 180):          # die Fingerhaltung um die Anfahrachse ist frei
                rot = base @ geo.rot([0, 0, 1], math.radians(roll))
                target = geo.transform(rot, corner - VOR_DER_ECKE * z - FINGER * z)
                q_model = arm.ik(target, frame='grasp', seeds=[recorder.current() + offsets] + seeds)
                if q_model is not None:
                    break
            if q_model is None:
                c.ok(False, f'{label}, Ecke {k}: keine Lösung')
                continue
            q_cmd = q_model - offsets
            ok, text = recorder.drive(q_cmd, f'Ecke {k}')
            if not ok:
                c.ok(False, f'{label}, Ecke {k}', text)
                continue
            c.wait(2.0)
            first = tip_error(c.truth, k)
            q_rep = recorder.current()
            # Nachstellen: der Regler bleibt unter der Schwerkraft hinter dem Sollwinkel zurück
            ok, text = recorder.drive(q_cmd + (q_cmd - q_rep), f'Ecke {k} nachgestellt')
            c.wait(2.0)
            second = tip_error(c.truth, k) if ok else (float('nan'), float('nan'))
            # Modellfehler gegenüber dem Brett: J1 steckt absichtlich in der Brettlage und hebt sich dort auf
            q_rep = recorder.current()
            believed = arm.grasp_point(q_rep + offsets)
            real = arm.grasp_point(c.truth)
            believed_tip = geo.inverse(board) @ np.append(believed[:3, 3] + FINGER * believed[:3, 2], 1)
            real_tip = geo.inverse(setup.board_pose) @ np.append(real[:3, 3] + FINGER * real[:3, 2], 1)
            model = np.linalg.norm(believed_tip[:3] - real_tip[:3])
            rows.append((first[0], second[0], second[1], model))
        if rows:
            r = np.array(rows) * 1000
            report['ecken'][label] = {'quer_ohne_nachstellen_mm': r[:, 0].round(2).tolist(),
                                      'quer_nachgestellt_mm': r[:, 1].round(2).tolist(),
                                      'tiefe_nachgestellt_mm': r[:, 2].round(2).tolist(),
                                      'modellfehler_mm': r[:, 3].round(2).tolist()}
            print(f'  {label}: neben der Ecke {r[:, 0].round(1).tolist()} mm, nachgestellt {r[:, 1].round(2).tolist()} mm, '
                  f'Modellfehler {r[:, 3].round(2).tolist()} mm', flush=True)
    with_cal = report['ecken'].get('mit Kalibrierung')
    if c.ok(with_cal is not None and len(with_cal['quer_nachgestellt_mm']) == len(corner_ids), 'alle vier Ecken angefahren'):
        c.ok(max(with_cal['quer_nachgestellt_mm']) <= 3.0, 'jede Ecke nach dem Nachstellen auf 3 mm getroffen',
             f"größter Fehler {max(with_cal['quer_nachgestellt_mm']):.2f} mm")
        c.ok(max(with_cal['modellfehler_mm']) <= 1.5, 'das kalibrierte Modell weiß auf 1,5 mm, wo die Fingerspitze gegenüber dem Brett ist',
             f"größter Fehler {max(with_cal['modellfehler_mm']):.2f} mm")

    home, _ = planer.joints([0.0] * 6, start=planer.start(recorder.current()))
    if home.ok and not check(home):
        planer.execute(home)
        c.wait(1.5)
    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    if len(sys.argv) > 1:
        Path(sys.argv[1]).write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding='utf-8')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
