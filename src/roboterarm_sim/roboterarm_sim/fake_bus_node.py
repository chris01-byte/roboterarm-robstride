"""Motor-Attrappe am Bus: verhält sich wie die sechs RobStride-Motoren des Arms.

Nimmt CAN-Nachrichten vom Thema to_can_bus und antwortet auf from_can_bus,
genau dort, wo sonst die Brücke zum echten Bus sitzt. Dahinter rechnet ein
einfaches Armmodell mit Schwerkraft, Reibung und Anschlägen.

Prüfstand, alles unter sim/:
  sim/joint_states   wahre Gelenkwinkel der Attrappe
  sim/zustand        Betriebsart je Motor und gezählte Nachrichten, als JSON
  sim/strom          Dienst: Motorstrom ein oder aus (std_srvs/SetBool)
  sim/bus            Dienst: Busleitung verbunden oder getrennt (std_srvs/SetBool)
  sim/nutzlast       Thema: Masse am Greifpunkt in kg (std_msgs/Float64)

Mit dem Parameter zero_error_deg melden die Motoren den wahren Winkel minus
einen eingebauten Nullpunktfehler. sim/joint_states zeigt immer die wahren Winkel.
"""
import json
import math
from pathlib import Path

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
import yaml
from ament_index_python.packages import get_package_share_directory
from can_msgs.msg import Frame as CanFrame
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool

from roboterarm_robstride import joints
from roboterarm_robstride.can_topics import from_msg, to_msg

from .arm import FakeArm


class FakeBusNode(Node):
    def __init__(self):
        super().__init__('roboterarm_attrappe')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('motors_file', '')
        self.declare_parameter('sim_file', '')
        self.declare_parameter('start_deg', [0.0] * 6)
        self.declare_parameter('zero_error_deg', [0.0] * 6)
        self.declare_parameter('can_tx_topic', 'to_can_bus')
        self.declare_parameter('can_rx_topic', 'from_can_bus')
        config = joints.load(self.get_parameter('motors_file').value or None)
        sim_file = self.get_parameter('sim_file').value or \
            str(Path(get_package_share_directory('roboterarm_sim')) / 'config' / 'sim.yaml')
        sim = yaml.safe_load(Path(sim_file).read_text(encoding='utf-8'))
        urdf = self.get_parameter('robot_description').value
        if not urdf:
            raise RuntimeError('Parameter robot_description fehlt')
        start = [math.radians(v) for v in self.get_parameter('start_deg').value]
        errors = list(self.get_parameter('zero_error_deg').value)
        if any(errors):
            sim['nullpunktfehler_deg'] = errors       # Prüfstand: eingebaute Nullpunktfehler
        self.arm = FakeArm(config, urdf, sim, start)
        self.dt = 1.0 / float(sim['physics_rate'])
        self.sim_time = 0.0
        self.to_host = self.create_publisher(CanFrame, self.get_parameter('can_rx_topic').value, 200)
        self.create_subscription(CanFrame, self.get_parameter('can_tx_topic').value, self.on_can, 200)
        self.truth = self.create_publisher(JointState, 'sim/joint_states', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, 'sim/zustand', latched)
        self.create_service(SetBool, 'sim/strom', self.on_power)
        self.create_service(SetBool, 'sim/bus', self.on_bus)
        self.create_subscription(Float64, 'sim/nutzlast', self.on_payload, 10)
        self.started = self.get_clock().now().nanoseconds * 1e-9
        self.create_timer(0.005, self.on_physics)
        self.create_timer(0.05, self.on_truth)
        self.create_timer(0.5, self.on_state)
        self.get_logger().info('Motor-Attrappe läuft. Es ist kein echter Bus und kein echter Motor beteiligt.')

    def send(self, frames):
        stamp = self.get_clock().now().to_msg()
        for frame in frames:
            self.to_host.publish(to_msg(frame, stamp))

    def on_can(self, msg):
        frame = from_msg(msg)
        if frame is not None:
            self.send(self.arm.handle(frame))

    def on_physics(self):
        """Holt die verstrichene Zeit in festen Schritten nach, höchstens 20 ms auf einmal.

        Dazwischen kommen die Sollwerte vom Bus an. Ist der Rechner überlastet, läuft die
        Simulation lieber etwas langsamer, als lange ohne neue Sollwerte zu rechnen.
        """
        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.started
        if elapsed - self.sim_time > 0.02:
            self.sim_time = elapsed - 0.02
        while self.sim_time + self.dt <= elapsed:
            self.send(self.arm.step(self.dt))
            self.sim_time += self.dt

    def on_truth(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [j.name for j in self.arm.joints]
        msg.position = [float(v) for v in self.arm.q]
        msg.velocity = [float(v) for v in self.arm.qd]
        msg.effort = [float(j.joint_effort(m.torque)) for j, m in zip(self.arm.joints, self.arm.motors)]
        self.truth.publish(msg)

    def on_state(self):
        self.state.publish(String(data=json.dumps({
            'strom': all(m.powered for m in self.arm.motors),
            'bus': self.arm.bus_connected,
            'betriebsart': dict(zip([j.name for j in self.arm.joints], self.arm.modes())),
            'gezaehlt': self.arm.counts(),
        })))

    def on_power(self, request, response):
        self.arm.set_power(request.data)
        response.success, response.message = True, 'Motorstrom ' + ('ein' if request.data else 'aus')
        self.get_logger().warning(response.message)
        return response

    def on_bus(self, request, response):
        self.arm.bus_connected = request.data
        response.success, response.message = True, 'Bus ' + ('verbunden' if request.data else 'getrennt')
        self.get_logger().warning(response.message)
        return response

    def on_payload(self, msg):
        self.arm.payload = max(0.0, float(msg.data))


def main():
    rclpy.init()
    node = FakeBusNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass                    # beendet durch Strg+C oder durch die Startdatei
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
