"""Greifer-Attrappe für die Simulation, Knoten `greifer_attrappe`.

Ein XL330 am Pseudo-Terminal, dahinter Spindel, Finger und die Gegenstände auf dem
Tisch. Der echte Treiber öffnet den Pfad `geraet` wie einen USB-Adapter.

  sim/joint_states            liest: wahre Gelenkwinkel der Motor-Attrappe, für die Lage des Greifers
  sim/gegenstaende_setzen     liest: neue Gegenstände, JSON-Liste aus [Art, Name, x, y, Drehung], auf Wunsch dahinter
                              die Unterkante (null: auf dem Tisch) und die Masse in kg
  sim/umgebung                liest: so viel weiter weg und höher als am Anfang steht die Fläche jetzt, JSON-Liste aus zwei Zahlen in m
  sim/gegenstaende            schreibt: wo die Gegenstände wirklich sind, [Art, Name, x, y, Drehung, Unterkante]
  sim/nutzlast                schreibt: Masse des gehaltenen Gegenstands für die Motor-Attrappe
  sim/greifer                 schreibt: Wahrheit für Prüfungen, JSON
  sim/greifer/verlieren       Dienst: der gehaltene Gegenstand rutscht heraus
  sim/greifer/usb             Dienst SetBool: das USB-Kabel des Adapters ziehen (false) oder stecken (true)
  sim/greifer/strom           Dienst SetBool: dem Servo die 5 V nehmen (false) oder geben (true)

Nur für die Simulation.
"""
import json

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool, Trigger

from . import attrappe
from .anbindung import config

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class GreiferAttrappeNode(Node):
    NUTZLAST_MELDEN = True          # roboterarm_mujoco: False, dort hängt der Gegenstand wirklich am Arm

    def __init__(self):
        super().__init__('greifer_attrappe')
        self.declare_parameter('config_file', '')
        self.declare_parameter('geraet', '/tmp/roboterarm_greifer_attrappe')
        self.declare_parameter('gegenstaende_file', '')
        self.q = None
        self.mechanik(config(self.get_parameter('config_file').value), self.get_parameter('geraet').value)
        self.create_subscription(JointState, 'sim/joint_states', self.on_truth, 10)
        self.create_subscription(String, 'sim/gegenstaende_setzen', self.on_place, LATCHED)
        self.create_subscription(String, 'sim/umgebung', self.on_umgebung, LATCHED)
        self.objects = self.create_publisher(String, 'sim/gegenstaende', LATCHED)
        if self.NUTZLAST_MELDEN:
            self.payload = self.create_publisher(Float64, 'sim/nutzlast', 10)
        self.truth = self.create_publisher(String, 'sim/greifer', 10)
        self.create_service(Trigger, 'sim/greifer/verlieren', self.on_lose)
        self.create_service(SetBool, 'sim/greifer/usb', self.on_usb)
        self.create_service(SetBool, 'sim/greifer/strom', self.on_strom)
        self.mass = None
        self.create_timer(0.05, self.publish)
        self.get_logger().info(f'Greifer-Attrappe an {self.fake.device} ({self.fake.path})')

    def mechanik(self, cfg, geraet):
        """Baut greifer, welt und fake (den Servo am Pseudo-Terminal). roboterarm_mujoco setzt hier seine Welt ein."""
        from roboterarm_kalibrierung import aufbau
        from roboterarm_kalibrierung.modell import Arm
        from roboterarm_nachmessen import kuenstlich
        from roboterarm_planning import szene
        specs = kuenstlich.config(self.get_parameter('gegenstaende_file').value or None)['gegenstaende']
        self.arm = Arm(aufbau.urdf())
        self.greifer = attrappe.Greifer(cfg, close_dir=cfg['servo']['richtung'])
        self.welt = attrappe.Welt(specs, cfg, szene.load().table_top_z)
        self.fake = attrappe.Attrappe(self.greifer, self.welt, link=geraet, pose=self.grasp_pose)

    def on_truth(self, msg):
        if all(n in msg.name for n in JOINTS):
            self.q = np.array([msg.position[msg.name.index(n)] for n in JOINTS])

    def grasp_pose(self):
        return None if self.q is None else self.arm.grasp_point(self.q)

    def on_place(self, msg):
        with self.fake.lock:
            self.welt.place([tuple(p) for p in json.loads(msg.data)])

    def on_umgebung(self, msg):
        with self.fake.lock:
            self.welt.umgebung_setzen(*(float(v) for v in json.loads(msg.data)))

    def on_lose(self, request, response):
        with self.fake.lock:
            response.success = self.welt.lose()
        response.message = 'Gegenstand verloren' if response.success else 'nichts gehalten'
        return response

    def on_usb(self, request, response):
        self.fake.kabel = request.data
        response.success, response.message = True, 'USB-Kabel steckt' if request.data else 'USB-Kabel gezogen'
        self.get_logger().warning(f'Greifer: {response.message}')
        return response

    def on_strom(self, request, response):
        with self.fake.lock:
            self.greifer.servo.power_on() if request.data else self.greifer.servo.power_off()
        response.success, response.message = True, 'Servo hat Strom' if request.data else 'Servo ohne Strom'
        self.get_logger().warning(f'Greifer: {response.message}')
        return response

    def publish(self):
        with self.fake.lock:
            changed, self.welt.changed = self.welt.changed, False
            listing = self.welt.listing()
            mass = self.welt.held_mass()
            truth = dict(oeffnung_m=self.greifer.opening(), kraft_n=self.greifer.finger_force(),
                         strom_a=self.greifer.servo.current, moment=self.greifer.servo.torque,
                         watchdog=self.greifer.servo.watchdog_tripped, gehalten=self.welt.held,
                         zustaende={o.name: o.state for o in self.welt.objects.values()})
        if changed:
            self.objects.publish(String(data=json.dumps(listing)))
        if self.NUTZLAST_MELDEN and mass != self.mass:
            self.mass = mass
            self.payload.publish(Float64(data=float(mass)))
        self.truth.publish(String(data=json.dumps(truth)))

    def close(self):
        self.fake.close()


def main():
    rclpy.init()
    node = GreiferAttrappeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
