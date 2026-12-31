"""Tiefenkamera-Attrappe: Tiefenbilder der Gemini aus der wahren Armstellung der Simulation.

Liest die wahren Gelenkwinkel der Motor-Attrappe (sim/joint_states) und die
Gegenstände (sim/gegenstaende, JSON-Liste aus [Art, Name, x, y, Drehung] und
wahlweise der Unterkante, wenn ein Gegenstand gehoben ist). Zeichnet Tisch, Rumpf, Gegenstände und die eigenen Finger.
Fährt die Fläche (sim/umgebung), fährt sie auch im Bild.

Themen: gemini/depth/image_raw (16UC1, Millimeter) und gemini/depth/camera_info.
Nur für die Simulation.
"""
import json

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from . import kuenstlich, tiefe, umgebung

JOINTS = [f'arm_j{i}' for i in range(1, 7)]


class DepthFake(Node):
    def __init__(self):
        super().__init__('gemini_tiefe_attrappe')
        self.declare_parameter('config_file', '')
        self.declare_parameter('rate', 2.0)
        self.declare_parameter('seed', 2)
        self.world = kuenstlich.World(kuenstlich.config(self.get_parameter('config_file').value or None))
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))
        self.q = None
        self.still = None, None                                 # von wo aus, und der Teil des Rauschens, der dort in jedem Bild derselbe ist
        self.bodies = []
        self.create_subscription(JointState, 'sim/joint_states', self.on_truth, 10)
        gehalten = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'sim/gegenstaende', self.on_objects, gehalten)
        self.create_subscription(String, umgebung.THEMA, lambda m: self.world.umgebung_setzen(*json.loads(m.data)), gehalten)
        self.pub = self.create_publisher(Image, 'gemini/depth/image_raw', 2)
        self.info = self.create_publisher(CameraInfo, 'gemini/depth/camera_info', 2)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info('Tiefenkamera-Attrappe läuft.')

    def on_truth(self, msg):
        self.q = np.array([msg.position[msg.name.index(n)] for n in JOINTS])

    def on_objects(self, msg):
        self.bodies = self.world.objects([tuple(o) for o in json.loads(msg.data)])
        self.get_logger().info(f'{len(self.bodies)} Gegenstände auf dem Tisch')

    def on_timer(self):
        if self.q is None:
            return
        stamp = self.get_clock().now().to_msg()                 # Aufnahmezeit. Das Zeichnen dauert 0,5 bis 1,5 s
        cam = self.world.arm.camera(self.q)
        if self.still[0] is None or np.abs(self.still[0] - cam).max() > 1e-3:
            self.still = cam, tiefe.flicker(self.world.camera, self.rng)
        depth, _, _ = self.world.view(cam, self.bodies, self.rng, steady=self.still[1])
        mm = np.clip(np.round(depth * 1000), 0, 65535).astype(np.uint16)
        c = self.world.camera
        img = Image(height=c.height, width=c.width, encoding='16UC1', is_bigendian=0, step=2 * c.width)
        img.header.stamp = stamp
        img.header.frame_id = 'gemini_depth_optical'
        img.data = mm.tobytes()
        info = CameraInfo(height=c.height, width=c.width, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[c.fx, 0.0, c.cx, 0.0, c.fy, c.cy, 0.0, 0.0, 1.0],
                          p=[c.fx, 0.0, c.cx, 0.0, 0.0, c.fy, c.cy, 0.0, 0.0, 0.0, 1.0, 0.0],
                          r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])
        info.header = img.header
        self.pub.publish(img)
        self.info.publish(info)


def main():
    rclpy.init()
    node = DepthFake()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
