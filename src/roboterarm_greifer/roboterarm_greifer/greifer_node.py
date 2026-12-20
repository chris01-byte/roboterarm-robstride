"""Greifer-Knoten `greifer`: `homemy_gripper` mit den Schnittstellen des Arms.

Treiber, Griffprüfung und Kraftschätzung kommen aus `homemy_gripper` (übernommen aus dem
HomeMy-Repo, dort der Vertrag contracts/hardware/gripper-force-feedback.md). Dieser Knoten gibt
ihnen die Schnittstellen aus contracts/zustaende.md, Abschnitt Greifer:

  greifer/freigeben      Dienst std_srvs/SetBool: Moment ein (true) oder aus (false). Nur durch eine Person.
  greifer/referenzfahrt  Dienst std_srvs/Trigger: gegen den Anschlag AUF, danach 85 mm offen. Braucht die
                         Freigabe. Eine Person prüft, dass der Greifer danach weit offen steht.
  greifer/greifen        Aktion control_msgs/GripperCommand:
                           max_effort > 0 und position enger als jetzt: greifen mit max_effort N je Finger,
                                      höchstens kraft_max_n; position ist die erwartete Breite.
                           sonst      auf position öffnen.
                           Ergebnis   position = Öffnung, effort = geschätzte Kraft je Finger,
                                      stalled = gegriffen, reached_goal = Ziel erreicht oder leer geschlossen.
                           Ohne Griff endet die Aktion als abgebrochen.
  greifer/zustand        Thema sensor_msgs/JointState: greifer_oeffnung in m, Kraft je Finger in N.
  greifer/status         Thema std_msgs/String, JSON: verbunden, freigegeben, referenziert, zustand,
                         gegriffen, haelt, verloren, fehler, kraft_n, kraft_geeicht, strom_ma, temperatur_c.

Der Start schaltet das Moment ab. Kein Programm gibt den Greifer von selbst frei.
"""
import json
import threading
import time
from pathlib import Path

import rclpy
from control_msgs.action import GripperCommand
from homemy_gripper.backend import DynamixelError
from homemy_gripper.cli import DEFAULT_CALIBRATION
from homemy_gripper.force_model import Calibration, ForceEstimator
from homemy_gripper.gripper import Gripper, GripperError, GripState
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from .anbindung import ArmServo, config, gripper_config

FAULTS = (DynamixelError, GripperError, OSError, ValueError)


def estimator(path, log):
    """Kraftschätzung: die Waagen-Eichung aus G4, wenn es sie auf diesem Roboter gibt, sonst das Modell."""
    path = Path(path).expanduser() if path else None
    if path and path.exists():
        log.info(f'Kraft aus der Eichung {path}')
        return ForceEstimator(calibration=Calibration.load(path))
    log.warning('Keine Eichung des Greifers: die Kraft ist nur ein Richtwert (G4 fehlt).')
    return ForceEstimator()


class GreiferNode(Node):
    def __init__(self):
        super().__init__('greifer')
        self.declare_parameter('config_file', '')
        self.declare_parameter('geraet', '')
        self.declare_parameter('kalibrierung', str(DEFAULT_CALIBRATION))
        self.cfg = config(self.get_parameter('config_file').value)
        self.port = self.get_parameter('geraet').value or self.cfg['servo']['geraet']
        self.settings = gripper_config(self.cfg)
        self.estimator = estimator(self.get_parameter('kalibrierung').value, self.get_logger())
        self.servo = None
        self.gripper = None
        self.enabled = False
        self.last = None
        self.error = ''
        self.bus = threading.Lock()
        group = ReentrantCallbackGroup()
        self.create_service(SetBool, 'greifer/freigeben', self.on_release, callback_group=group)
        self.create_service(Trigger, 'greifer/referenzfahrt', self.on_reference, callback_group=group)
        self.action = ActionServer(self, GripperCommand, 'greifer/greifen', self.on_command, callback_group=group,
                                   cancel_callback=lambda _: CancelResponse.REJECT)
        self.joint_pub = self.create_publisher(JointState, 'greifer/zustand', 10)
        self.status_pub = self.create_publisher(String, 'greifer/status', 10)
        self.create_timer(0.2, self.poll, callback_group=group)      # 5 Hz: Verlust erkennen, Watchdog wach halten
        threading.Thread(target=self.connect, daemon=True).start()

    def connect(self, timeout=20.0):
        s = self.cfg['servo']
        end = time.monotonic() + timeout
        while True:
            try:
                servo = ArmServo(self.port, s['id'], s['baud'], s['watchdog_s'])
                break
            except FAULTS as e:
                if time.monotonic() > end:
                    self.fail(f'Verbinden mit {self.port}: {e}')
                    return
                time.sleep(0.5)
        with self.bus:
            try:
                servo.set_torque(False)                          # der Start schaltet das Moment ab, die Spindel hält
                self.servo, self.gripper = servo, Gripper(servo, self.settings, self.estimator)
                self.last = self.gripper.status()
            except FAULTS as e:
                self.fail(f'Verbinden: {e}')
                return
        self.get_logger().info('Greifer verbunden, Moment aus. Freigabe nur durch eine Person.')

    def fail(self, text):
        self.error = text
        self.get_logger().error(text)

    # ---- laufend: Verlust, Fehler und Übertemperatur erkennen; das Lesen hält auch den Bus-Watchdog wach
    def poll(self):
        if self.gripper is None or not self.bus.acquire(blocking=False):
            return
        try:
            if self.enabled and self.servo.watchdog_tripped():
                self.enabled = False
                self.fail('Bus-Watchdog ausgelöst: der Servo steht. Eine Person gibt neu frei.')
            before = self.gripper.state
            self.last = self.gripper.monitor() if self.enabled else self.gripper.status()
            if self.last.state != before and self.last.state == GripState.LOST:
                self.get_logger().error(self.last.detail)        # ein Zustand, kein Fehler des Greifers
            if self.last.state != before and self.last.state == GripState.ERROR:
                self.fail(self.last.detail)
                if not self.servo.torque_enabled():
                    self.enabled = False                         # Übertemperatur oder Hardwarefehler: Moment ist aus
        except FAULTS as e:
            self.fail(str(e))
        finally:
            self.bus.release()
        self.publish()

    def publish(self):
        st = self.last
        state = st.state if st else GripState.UNREFERENCED
        msg = JointState(name=['greifer_oeffnung'])
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [float(st.opening_mm or 0.0) / 1000 if st else 0.0]
        msg.effort = [float(st.force_n or 0.0) if st else 0.0]
        self.joint_pub.publish(msg)
        status = dict(verbunden=self.gripper is not None, freigegeben=self.enabled,
                      referenziert=bool(self.gripper and self.gripper.encoder is not None),
                      zustand=state.value, gegriffen=state == GripState.GRASPED,
                      haelt=True if state == GripState.GRASPED else (False if state == GripState.LOST else None),
                      verloren=state == GripState.LOST, fehler=self.error,
                      oeffnung_m=round(st.opening_mm / 1000, 5) if st and st.opening_mm is not None else None,
                      kraft_n=round(st.force_n, 2) if st and st.force_n is not None else 0.0,
                      kraft_geeicht=bool(st and st.force_calibrated),
                      strom_ma=round(st.current_ma, 1) if st else 0.0,
                      temperatur_c=st.temperature_c if st else None, detail=st.detail if st else '')
        self.status_pub.publish(String(data=json.dumps(status)))

    # ---- Dienste
    def on_release(self, request, response):
        if self.gripper is None:
            response.success, response.message = False, 'Greifer nicht verbunden'
            return response
        with self.bus:
            try:
                if request.data:
                    # Nach dem Einschalten steht der Watchdog im RAM des Servos wieder auf 0, und die Zahl der
                    # Umdrehungen ist vergessen: dann gilt die alte Referenz nicht mehr.
                    if self.servo.watchdog_value() == 0:
                        self.gripper = Gripper(self.servo, self.settings, self.estimator)
                    self.gripper.start()
                    self.enabled, self.error = True, ''
                    response.message = ('Greifer freigegeben. Vor dem Fahren die Referenzfahrt.'
                                        if self.gripper.encoder is None else 'Greifer freigegeben, Referenz gilt.')
                else:
                    self.gripper.stop()
                    self.enabled = False
                    response.message = 'Moment aus. Die Spindel hält.'
                response.success = True
                self.last = self.gripper.status()
            except FAULTS as e:
                self.fail(str(e))
                response.success, response.message = False, str(e)
        self.get_logger().info(response.message)
        return response

    def on_reference(self, request, response):
        with self.bus:
            try:
                if not self.enabled:
                    raise GripperError('nicht freigegeben')
                st = self.gripper.reference()
                self.last = st
                response.success = st.state == GripState.IDLE
                response.message = (f'Anschlag AUF gefunden, jetzt {st.opening_mm:.1f} mm offen. Eine Person prüft, '
                                    'dass der Greifer weit offen steht.' if response.success else st.detail)
                if response.success:
                    self.error = ''
                else:
                    self.fail(st.detail)
            except FAULTS as e:
                self.fail(str(e))
                response.success, response.message = False, str(e)
        return response

    # ---- Aktion
    def on_command(self, goal_handle):
        cmd = goal_handle.request.command
        result = GripperCommand.Result()
        ok = False
        with self.bus:
            try:
                if not self.enabled or self.gripper.encoder is None:
                    raise GripperError('erst freigeben und Referenzfahrt')
                if self.gripper.state == GripState.ERROR:
                    raise GripperError(f'Fehler: {self.gripper.status().detail}. Erst öffnen oder neu referenzieren.')
                now = self.gripper.status().opening_mm
                target = cmd.position * 1000
                if cmd.max_effort > 0 and target < now - 1.0:
                    st = self.gripper.grasp(force_n=min(cmd.max_effort, self.cfg['greifen']['kraft_max_n']))
                    ok = st.state == GripState.GRASPED
                    if ok and abs(st.opening_mm - target) > 15.0:
                        self.get_logger().warning(f'gegriffen bei {st.opening_mm:.1f} mm, erwartet {target:.1f} mm')
                    if not ok:
                        self.get_logger().warning(f'Griff: {st.detail}')
                else:
                    st = self.gripper.open(target)
                    ok = st.state == GripState.IDLE and abs(st.opening_mm - target) <= 1.0
                self.last = st
                if ok or st.state != GripState.ERROR:
                    self.error = ''                              # ein Befehl ging durch: kein offener Fehler mehr
                result.position = float(st.opening_mm or 0.0) / 1000
                result.effort = float(st.force_n or 0.0)
                result.stalled, result.reached_goal = st.stalled, st.reached_goal
            except FAULTS as e:
                self.fail(str(e))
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
                if node.servo is not None:
                    node.servo.set_torque(False)                 # die Spindel hält, was der Greifer hat
                    node.servo.close()
        except Exception:       # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
