"""Lesewerkzeug: zeigt die Gelenkwinkel, ohne einen Motor freizugeben.

Fragt die Motoren über den CAN-Bus nach Winkel und Drehzahl und veröffentlicht
sie als joint_states. Sendet nur Lesefragen. Läuft nicht zusammen mit dem
Treiber, weil sonst zwei Quellen joint_states schreiben.
"""
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from can_msgs.msg import Frame as CanFrame
from rclpy.node import Node
from sensor_msgs.msg import JointState

from . import joints, netz
from .can_topics import from_msg, to_msg
from .reader import Reader


class ReaderNode(Node):
    def __init__(self):
        super().__init__('roboterarm_lesen')
        self.declare_parameter('motors_file', '')
        self.declare_parameter('rate', 30.0)
        self.declare_parameter('max_age', 0.5)
        self.declare_parameter('can_tx_topic', 'to_can_bus')
        self.declare_parameter('can_rx_topic', 'from_can_bus')
        self.config = joints.load(self.get_parameter('motors_file').value or None)
        self.max_age = float(self.get_parameter('max_age').value)
        self.tx = self.create_publisher(CanFrame, self.get_parameter('can_tx_topic').value, 100)
        self.reader = Reader(self.config, lambda frame: self.tx.publish(to_msg(frame, self.get_clock().now().to_msg())))
        self.create_subscription(CanFrame, self.get_parameter('can_rx_topic').value, self.on_can, 100)
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info('Lesewerkzeug gestartet. Es sendet nur Lesefragen und gibt keinen Motor frei.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_can(self, msg):
        frame = from_msg(msg)
        if frame is not None:
            self.reader.on_frame(frame, self.now())

    def on_timer(self):
        now = self.now()
        stale = self.reader.stale(now, self.max_age)
        if stale:
            self.get_logger().warning('Keine frische Antwort von: ' + ', '.join(stale), throttle_duration_sec=2.0)
        else:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            for joint in self.config.joints:
                reading = self.reader.readings[joint.name]
                msg.name.append(joint.name)
                msg.position.append(reading.position)
                msg.velocity.append(reading.velocity if now - reading.velocity_time <= self.max_age else 0.0)
            self.pub.publish(msg)
        self.reader.poll()


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    node = ReaderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass                    # beendet durch Strg+C oder durch die Startdatei
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
