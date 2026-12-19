"""Greifer-Knoten: Treiber für den 85-mm-Greifer, Knoten `greifer`.

Schnittstellen:
  greifer/freigeben      Dienst std_srvs/SetBool: Moment ein (true) oder aus (false). Nur durch eine Person.
  greifer/referenzfahrt  Dienst std_srvs/Trigger: gegen den Anschlag AUF fahren. Braucht die Freigabe.
  greifer/greifen        Aktion control_msgs/GripperCommand:
                           position   Öffnung in m. Weiter als jetzt: dorthin fahren. Enger und
                                      max_effort > 0: greifen, position ist die erwartete Breite.
                           max_effort Kraft je Finger in N, höchstens kraft_max_n.
                           Ergebnis   position = Öffnung, effort = Kraft je Finger, stalled = gegriffen.
                           Ohne Griff endet die Aktion als abgebrochen.
  greifer/zustand        Thema sensor_msgs/JointState: greifer_oeffnung in m, Kraft je Finger in N.
  greifer/status         Thema std_msgs/String, JSON: freigegeben, referenziert, gegriffen, haelt,
                           verloren, fehler.

Der Start schaltet das Moment ab. Kein Programm gibt den Greifer von selbst frei.
"""
import json
import threading
from pathlib import Path

import rclpy
import yaml
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from . import kinematik as kin
from . import treiber


def config(path=None):
    if not path:
        local = Path(__file__).resolve().parents[1] / 'config' / 'greifer.yaml'
        if local.exists():
            path = local
        else:
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('roboterarm_greifer')) / 'config' / 'greifer.yaml'
    return yaml.safe_load(Path(path).read_text(encoding='utf-8'))


class GreiferNode(Node):
    def __init__(self):
        super().__init__('greifer')
        self.declare_parameter('config_file', '')
        self.declare_parameter('geraet', '')
        self.cfg = config(self.get_parameter('config_file').value)
        self.driver = treiber.Greifer(self.cfg, self.get_parameter('geraet').value or None)
        self.bus = threading.Lock()
        self.state = dict(verbunden=False, freigegeben=False, referenziert=False, gegriffen=False, haelt=None,
                          verloren=False, oeffnung_m=None, strom_a=0.0, kraft_n=0.0, fehler='')
        group = ReentrantCallbackGroup()
        self.create_service(SetBool, 'greifer/freigeben', self.on_release, callback_group=group)
        self.create_service(Trigger, 'greifer/referenzfahrt', self.on_reference, callback_group=group)
        self.action = ActionServer(self, GripperCommand, 'greifer/greifen', self.on_command, callback_group=group,
                                   cancel_callback=lambda _: CancelResponse.REJECT)
        self.joint_pub = self.create_publisher(JointState, 'greifer/zustand', 10)
        self.status_pub = self.create_publisher(String, 'greifer/status', 10)
        self.create_timer(0.1, self.poll, callback_group=group)
        threading.Thread(target=self.connect, daemon=True).start()

    def connect(self):
        try:
            with self.bus:
                self.driver.verbinden(timeout=20.0)
            self.state['verbunden'] = True
            self.get_logger().info('Greifer verbunden, Moment aus. Freigabe nur durch eine Person.')
        except Exception as e:      # noqa: BLE001
            self.fail(f'Verbinden: {e}')

    def fail(self, text):
        self.state['fehler'] = text
        self.state['freigegeben'] = self.driver.freigegeben
        self.get_logger().error(text)

    # ---- laufend lesen: hält auch den Watchdog des Servos wach
    def poll(self):
        if not self.state['verbunden'] or not self.bus.acquire(blocking=False):
            return
        try:
            z = self.driver.lesen()
            self.state['strom_a'] = z.strom
            if self.driver.referenziert:
                opening = self.driver.oeffnung(z.position)
                self.state['oeffnung_m'] = opening
                s = kin.s_of_opening(max(opening, 0.0))
                self.state['kraft_n'] = kin.force_per_finger(abs(z.strom), s) if self.driver.griff else 0.0
                holds = self.driver.haelt()
                if holds is False and not self.state['verloren']:
                    self.state['verloren'] = True
                    self.get_logger().error('Gegenstand verloren: die Finger schließen weiter.')
                self.state['haelt'] = holds
        except treiber.Fehler as e:
            self.fail(str(e))
        finally:
            self.bus.release()
        self.publish()

    def publish(self):
        self.state['freigegeben'] = self.driver.freigegeben
        self.state['referenziert'] = self.driver.referenziert
        msg = JointState(name=['greifer_oeffnung'])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [float(self.state['oeffnung_m'] or 0.0)]
        msg.effort = [float(self.state['kraft_n'])]
        self.joint_pub.publish(msg)
        self.status_pub.publish(String(data=json.dumps(self.state)))

    # ---- Dienste
    def on_release(self, request, response):
        with self.bus:
            try:
                if request.data:
                    self.driver.freigeben()
                    self.state['fehler'] = ''
                    response.message = 'Greifer freigegeben. Vor dem Fahren die Referenzfahrt.'
                else:
                    self.driver.abschalten()
                    response.message = 'Moment aus. Die Spindel hält.'
                response.success = True
            except treiber.Fehler as e:
                self.fail(str(e))
                response.success, response.message = False, str(e)
        self.get_logger().info(response.message)
        return response

    def on_reference(self, request, response):
        with self.bus:
            try:
                opening = self.driver.referenzfahrt()
                response.success, response.message = True, f'Anschlag AUF bei {opening * 1000:.1f} mm'
                self.state.update(gegriffen=False, verloren=False, haelt=None)
            except treiber.Fehler as e:
                self.fail(str(e))
                response.success, response.message = False, str(e)
        return response

    # ---- Aktion
    def on_command(self, goal_handle):
        cmd = goal_handle.request.command
        result = GripperCommand.Result()
        with self.bus:
            try:
                now = self.driver.oeffnung()
                if cmd.position < now - 0.001 and cmd.max_effort > 0:
                    grip = self.driver.greifen(cmd.position, cmd.max_effort)
                    result.position, result.effort, result.stalled = grip.breite, grip.kraft, grip.gegriffen
                    result.reached_goal = abs(grip.breite - cmd.position) <= self.cfg['fahren']['toleranz_m']
                    self.state.update(gegriffen=grip.gegriffen, verloren=False)
                    ok = grip.gegriffen
                    if not ok:
                        self.get_logger().warning(f'Griff: {grip.grund}')
                else:
                    reached = self.driver.fahren(cmd.position)
                    result.position, result.effort, result.stalled = reached, 0.0, False
                    result.reached_goal = abs(reached - cmd.position) <= self.cfg['fahren']['toleranz_m']
                    self.state.update(gegriffen=False, verloren=False, haelt=None)
                    ok = result.reached_goal
            except treiber.Fehler as e:
                self.fail(str(e))
                ok = False
        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main():
    rclpy.init()
    node = GreiferNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            with node.bus:
                if node.driver.freigegeben:
                    node.driver.abschalten()        # die Spindel hält, was der Greifer hat
                node.driver.trennen()
        except Exception:       # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
