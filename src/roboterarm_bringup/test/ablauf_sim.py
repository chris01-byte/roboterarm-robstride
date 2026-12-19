#!/usr/bin/env python3
"""Ablaufprüfung in der Simulation: Attrappe, Treiber robstride_ros2 und Bahnregler zusammen.

Vorher in einem zweiten Fenster starten:

    ros2 launch roboterarm_bringup sim.launch.py

Dann dieses Skript ausführen. Es prüft der Reihe nach:

  1. Der Start gibt keinen Motor frei.
  2. Erst das ausdrückliche Aktivieren der Hardware gibt frei, der Arm bleibt dabei ruhig.
  3. Der Bahnregler hält die Stellung.
  4. Eine Fahrt in die Haltung Bereit kommt an.
  5. Mit 0,85 kg am Greifpunkt bleibt die Abweichung klein.
  6. Fällt der Bus aus, gehen die Motoren in Reset, der Arm sackt ab und der Treiber meldet einen Fehler.
  7. Kommt der Bus zurück, gibt niemand von selbst wieder frei.

Es ist kein echter Bus und kein echter Motor beteiligt.
"""
import json
import math
import sys
import time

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

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
BEREIT = [0.0, 35.0, 0.0, 90.0, 90.0, -20.0]
HARDWARE = 'RoboterarmRobstride'
RELEASING = ('enable', 'motion', 'write_param', 'stop', 'set_zero')


class Check(Node):
    def __init__(self):
        super().__init__('ablauf_sim')
        self.truth, self.states, self.zustand = None, None, None
        self.failed = 0
        self.create_subscription(JointState, 'sim/joint_states', lambda m: setattr(self, 'truth', m), 10)
        self.create_subscription(JointState, 'joint_states', lambda m: setattr(self, 'states', m), 10)
        self.create_subscription(String, 'sim/zustand', lambda m: setattr(self, 'zustand', json.loads(m.data)),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.trajectory = self.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 1)
        self.payload = self.create_publisher(Float64, 'sim/nutzlast', 1)
        self.clients_ = {}

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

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


def fmt(values):
    return ' '.join(f'{v:.1f}' for v in values)


def main():
    rclpy.init()
    c = Check()
    print('Warte auf Attrappe und Regler ...', flush=True)
    end = time.time() + 40
    while time.time() < end and (c.truth is None or c.zustand is None):
        c.wait(0.2)
    while time.time() < end:
        try:
            if c.controller_state('joint_state_broadcaster') == 'active' and c.controller_state('arm_controller') == 'inactive':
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

    print('2. Hardware ausdrücklich aktivieren')
    request = SetHardwareComponentState.Request(name=HARDWARE, target_state=State(id=State.PRIMARY_STATE_ACTIVE, label='active'))
    result = c.call(SetHardwareComponentState, 'controller_manager/set_hardware_component_state', request, timeout=20.0)
    c.wait(2.0)
    c.ok(result.ok and c.hardware_state() == 'active', 'Hardware ist aktiv', c.hardware_state())
    c.ok(c.modes() == [2] * 6, 'alle Motoren in Run', str(c.modes()))
    c.ok(max(abs(v) for v in c.q_true()) < 1.0, 'der Arm bleibt beim Freigeben ruhig', fmt(c.q_true()))
    c.ok(c.seen_matches_truth(), 'joint_states stimmt mit der Attrappe überein', fmt(c.q_seen()))

    print('3. Bahnregler einschalten')
    request = SwitchController.Request(activate_controllers=['arm_controller'], strictness=SwitchController.Request.STRICT,
                                       timeout=Duration(sec=5))
    result = c.call(SwitchController, 'controller_manager/switch_controller', request, timeout=20.0)
    c.wait(2.0)
    c.ok(result.ok and c.controller_state('arm_controller') == 'active', 'Bahnregler ist aktiv')
    c.ok(max(abs(v) for v in c.q_true()) < 1.0, 'der Arm hält die Ruhestellung', fmt(c.q_true()))

    print('4. Fahrt nach Bereit in 8 s')
    msg = JointTrajectory(joint_names=JOINTS)
    msg.points.append(JointTrajectoryPoint(positions=[math.radians(v) for v in BEREIT], velocities=[0.0] * 6,
                                           time_from_start=Duration(sec=8)))
    c.trajectory.publish(msg)
    fastest = 0.0
    end = time.time() + 11
    while time.time() < end:
        c.wait(0.05)
        fastest = max(fastest, max(abs(v) for v in c.truth.velocity))
    error = max(abs(a - b) for a, b in zip(c.q_true(), BEREIT))
    c.ok(error < 1.0, 'Bereit erreicht', f'ist {fmt(c.q_true())}, größte Abweichung {error:.2f} Grad')
    c.ok(fastest < 0.5, 'kein Gelenk war schneller als 0,5 rad/s', f'{fastest:.2f} rad/s')
    c.ok(c.seen_matches_truth(), 'joint_states stimmt mit der Attrappe überein', fmt(c.q_seen()))
    efforts = [c.truth.effort[c.truth.name.index(n)] for n in JOINTS]
    print(f'         Haltemomente in Nm: {fmt(efforts)}')

    print('5. 0,85 kg am Greifpunkt')
    for _ in range(5):
        c.payload.publish(Float64(data=0.85))
        c.wait(0.1)
    c.wait(3.0)
    error = max(abs(a - b) for a, b in zip(c.q_true(), BEREIT))
    efforts = [c.truth.effort[c.truth.name.index(n)] for n in JOINTS]
    c.ok(error < 2.0, 'Abweichung mit Last bleibt unter 2 Grad', f'{error:.2f} Grad')
    print(f'         Haltemomente in Nm: {fmt(efforts)}')
    c.payload.publish(Float64(data=0.0))
    c.wait(1.0)

    print('6. Bus fällt aus')
    enables_before = c.counted(['enable'])
    c.call(SetBool, 'sim/bus', SetBool.Request(data=False))
    c.wait(8.0)
    q = c.q_true()
    c.ok(c.modes() == [0] * 6, 'alle Motoren sind in Reset gegangen', str(c.modes()))
    c.ok(abs(q[1]) < 12 and abs(q[3]) < 8, 'der Arm ist in die Hängestellung gesackt', fmt(q))
    state = c.hardware_state()
    c.ok(state != 'active', 'der Treiber ist nicht mehr aktiv', state)

    print('7. Bus kommt zurück')
    c.call(SetBool, 'sim/bus', SetBool.Request(data=True))
    c.wait(4.0)
    c.ok(c.modes() == [0] * 6, 'die Motoren bleiben in Reset', str(c.modes()))
    c.ok(c.counted(['enable']) == enables_before, 'niemand hat von selbst neu freigegeben')

    print('\nErgebnis:', 'alles in Ordnung' if c.failed == 0 else f'{c.failed} Prüfungen fehlgeschlagen')
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if c.failed else 0


if __name__ == '__main__':
    sys.exit(main())
