"""Knoten arm_waechter: Freigabebefehle an die Motoren nur, während eine Person freigibt (A4).

Schnittstellen:
  arm_can/treiber   Thema can_msgs/Frame vom Treiber: was er senden will (sein can_tx_topic)
  to_can_bus        Thema can_msgs/Frame zum Bus oder zur Attrappe: was davon durchgeht
  arm/freigeben     Dienst std_srvs/SetBool, nur durch eine Person. true: aktiviert die Hardware über den
                    controller_manager und lässt dabei die Freigabebefehle durch. false: deaktiviert sie.
  arm/waechter      Thema std_msgs/String, JSON, gehalten: fenster_offen, durchgelassen, gesperrt,
                    letzte_sperre_motor

Läuft der Wächter nicht, erreicht kein Rahmen des Treibers den Bus, und der Treiber lässt sich nicht
aktivieren. Eine Aktivierung am Wächter vorbei scheitert, weil ihre Freigabebefehle gesperrt werden.

Durch den Wächter gehen alle Sollwerte, 600 Rahmen in der Sekunde. Er reicht sie deshalb in einem eigenen
Thread mit eigenem Executor weiter und prüft nur die Kennung. Kommen sie zu spät, fallen die Motoren über
ihre Überwachung (0,2 s) aus Run, und der Wächter löste selbst den Fehler aus, vor dem er schützen soll.
"""
import json
import os
import threading
import time

import rclpy
from can_msgs.msg import Frame as CanFrame
from controller_manager_msgs.srv import SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool

from . import joints, protocol as p
from .can_topics import to_msg
from .waechter import Waechter

ENABLE = p.TYPE_ENABLE


class Weiterleitung(Node):
    """Der schnelle Weg: jeder Rahmen des Treibers auf den Bus, Freigabebefehle nur über den Wächter."""

    def __init__(self, w, lock):
        super().__init__('arm_waechter_weiterleitung')
        self.declare_parameter('von_treiber', 'arm_can/treiber')
        self.declare_parameter('zum_bus', 'to_can_bus')
        self.w, self.lock = w, lock
        self.changed = threading.Event()
        self.alter_ms = 0.0                                  # größtes Alter eines Rahmens bei Ankunft, laufende Sekunde
        self.alter_bis = 0.0
        self.alter_zuletzt = 0.0                             # dasselbe für die vorige volle Sekunde
        self.bus = self.create_publisher(CanFrame, self.get_parameter('zum_bus').value, 200)
        self.create_subscription(CanFrame, self.get_parameter('von_treiber').value, self.on_frame, 200)

    def on_frame(self, msg):
        now = time.time()
        stamp = msg.header.stamp
        if stamp.sec:
            age = (now - stamp.sec - stamp.nanosec * 1e-9) * 1000.0
            if now >= self.alter_bis:
                self.alter_zuletzt, self.alter_ms, self.alter_bis = self.alter_ms, 0.0, now + 1.0
            self.alter_ms = max(self.alter_ms, age)
        if (msg.id >> 24) & 0x1F != ENABLE:
            self.bus.publish(msg)
            return
        frame = p.Frame(int(msg.id) & 0x1FFFFFFF)            # jeder Rahmen mit Typ 3, gleich welcher Länge
        with self.lock:
            out = self.w.weiter(frame)
        if out == [frame]:
            self.bus.publish(msg)
        elif out:
            stamp = self.get_clock().now().to_msg()
            for f in out:
                self.bus.publish(to_msg(f, stamp))
            self.get_logger().error(f'Freigabebefehl für Motor {frame.destination} gesperrt: keine Freigabe durch '
                                    'eine Person. Alle Motoren halt.')
        self.changed.set()


class WaechterNode(Node):
    """Der langsame Weg: Freigabe durch eine Person und Zustand."""

    def __init__(self, w, lock, weg):
        super().__init__('arm_waechter')
        self.declare_parameter('hardware', 'RoboterarmRobstride')
        self.declare_parameter('vorrang', 50)              # SCHED_FIFO für die Weiterleitung, wie ros2_control_node
        self.w, self.lock, self.weg, self.changed = w, lock, weg, weg.changed
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, 'arm/waechter', latched)
        self.cm = self.create_client(SetHardwareComponentState, 'controller_manager/set_hardware_component_state',
                                     callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(SetBool, 'arm/freigeben', self.on_release, callback_group=ReentrantCallbackGroup())
        self.create_timer(0.1, self.on_timer, callback_group=MutuallyExclusiveCallbackGroup())
        self.last_publish = 0.0
        self.publish()
        self.get_logger().info('Wächter bereit: Freigabebefehle an die Motoren nur während arm/freigeben.')

    def on_timer(self):
        if self.changed.is_set() or time.monotonic() - self.last_publish > 1.0:
            self.changed.clear()
            self.publish()

    def publish(self):
        with self.lock:
            z = self.w.zustand()
        z['alter_ms'] = round(max(self.weg.alter_ms, self.weg.alter_zuletzt), 2)   # Alter der Rahmen beim Wächter
        self.status.publish(String(data=json.dumps(z)))
        self.last_publish = time.monotonic()

    def on_release(self, request, response):
        if not self.cm.wait_for_service(timeout_sec=2.0):
            response.success, response.message = False, 'controller_manager antwortet nicht'
            return response
        active = State(id=State.PRIMARY_STATE_ACTIVE, label='active')
        inactive = State(id=State.PRIMARY_STATE_INACTIVE, label='inactive')
        req = SetHardwareComponentState.Request(name=self.get_parameter('hardware').value,
                                                target_state=active if request.data else inactive)
        if request.data:
            with self.lock:
                self.w.oeffnen()
            self.publish()
        result = None
        try:
            future = self.cm.call_async(req)
            end = time.monotonic() + self.w.fenster_max_s
            while not future.done() and time.monotonic() < end:
                time.sleep(0.01)
            result = future.result() if future.done() else None
        finally:
            with self.lock:
                self.w.schliessen()
            self.publish()
        ok = result is not None and result.ok
        if request.data:
            response.message = 'Hardware freigegeben' if ok else 'Freigabe gescheitert, die Motoren bleiben in Reset'
        else:
            response.message = 'Hardware deaktiviert, die Motoren sind in Reset' if ok else 'Deaktivieren gescheitert'
        response.success = ok
        # Je Stufe eine eigene Zeile: rclpy bricht ab, wenn dieselbe Zeile mal als Info und mal als Fehler loggt
        # („Logger severity cannot be changed between calls“), und mit ihm der ganze Wächter.
        if ok:
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(response.message)
        return response


def main():
    rclpy.init()
    cfg = joints.load()
    w = Waechter([j.can_id for j in cfg.joints])
    lock = threading.Lock()
    weg = Weiterleitung(w, lock)
    dienst = WaechterNode(w, lock, weg)
    fast = SingleThreadedExecutor()
    fast.add_node(weg)
    slow = MultiThreadedExecutor(num_threads=2)
    slow.add_node(dienst)
    priority = dienst.get_parameter('vorrang').value

    def forward():
        # Unter Last darf die Weiterleitung nicht warten: kommen die Sollwerte 0,2 s nicht an, fallen die Motoren
        # aus Run. Echtzeit-Vorrang braucht das Recht dazu (CAP_SYS_NICE oder rtprio in limits.conf).
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
            weg.get_logger().info(f'Weiterleitung mit Echtzeit-Vorrang {priority}')
        except (OSError, AttributeError) as e:
            weg.get_logger().warning(f'kein Echtzeit-Vorrang für die Weiterleitung: {e}')
        fast.spin()

    threading.Thread(target=forward, daemon=True, name='weiterleitung').start()
    try:
        slow.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        fast.shutdown()
        weg.destroy_node()
        dienst.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
