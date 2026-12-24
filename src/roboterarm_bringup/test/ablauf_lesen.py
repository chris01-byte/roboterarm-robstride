#!/usr/bin/env python3
"""Ablaufprüfung „nur lesen“ in der Simulation.

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup lesen.launch.py start_deg:="[-20.0, 30.0, 40.0, 50.0, 60.0, -70.0]"

Das Skript prüft: Das Lesewerkzeug zeigt die Winkel der Attrappe, und die Motoren
bekommen dabei ausschließlich Lesefragen. Der Arm sackt ohne Freigabe ab.
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from roboterarm_robstride import netz

JOINTS = [f'arm_j{i}' for i in range(1, 7)]


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    node = Node('ablauf_lesen')
    got = {}
    node.create_subscription(JointState, 'sim/joint_states', lambda m: got.__setitem__('truth', m), 10)
    node.create_subscription(JointState, 'joint_states', lambda m: got.__setitem__('seen', m), 10)
    node.create_subscription(String, 'sim/zustand', lambda m: got.__setitem__('zustand', json.loads(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(String, 'arm/usb_bruecke', lambda m: got.__setitem__('bruecke', json.loads(m.data)),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    worst, samples, end = 0.0, 0, time.time() + 12
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if 'truth' in got and 'seen' in got:
            t, s = got['truth'], got['seen']
            if abs((t.header.stamp.sec + t.header.stamp.nanosec * 1e-9) - (s.header.stamp.sec + s.header.stamp.nanosec * 1e-9)) < 0.03:
                worst = max(worst, max(abs(t.position[t.name.index(n)] - s.position[s.name.index(n)]) for n in JOINTS))
                samples += 1
    failed = 0

    def ok(condition, text, detail=''):
        nonlocal failed
        failed += 0 if condition else 1
        print(('  ok     ' if condition else '  FEHLER ') + text + (f'  [{detail}]' if detail else ''), flush=True)

    ok(samples > 50, 'joint_states kommt vom Lesewerkzeug', f'{samples} Vergleiche')
    ok(math.degrees(worst) < 2.0, 'Anzeige stimmt mit der Attrappe überein', f'größte Abweichung {math.degrees(worst):.2f} Grad')
    z = got.get('zustand', {'gezaehlt': {}, 'betriebsart': {}})
    kinds = sorted({k for j in JOINTS for k in z['gezaehlt'].get(j, {})})
    ok(kinds == ['read_param'], 'die Motoren bekamen nur Lesefragen', str(kinds))
    ok([z['betriebsart'].get(j) for j in JOINTS] == [0] * 6, 'alle Motoren blieben in Reset')
    if 'usb_board' in z:                    # nur mit board:=true
        # eine verlorene Frage kostet nichts; ein voller Rechner trifft beim Nachbau nicht jeden Zeitpunkt
        b = got.get('bruecke', {'gesendet': 0})
        ok(z['usb_board']['zerstoert'] <= 0.01 * b['gesendet'], 'höchstens 1 % der Fragen gingen am Board verloren',
           f"{z['usb_board']} von {b['gesendet']}")
    end_pose = [math.degrees(got['truth'].position[got['truth'].name.index(n)]) for n in JOINTS]
    print('         Stellung am Ende: ' + ' '.join(f'{v:.1f}' for v in end_pose))
    print('\nErgebnis:', 'alles in Ordnung' if failed == 0 else f'{failed} Prüfungen fehlgeschlagen')
    node.destroy_node()
    rclpy.try_shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
