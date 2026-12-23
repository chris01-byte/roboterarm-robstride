"""Kamera-Attrappe: liefert Bilder des Wandbretts, wie die Gemini sie aus der wahren Armstellung sähe.

Nur für die Simulation. Liest die wahren Gelenkwinkel der Motor-Attrappe
(sim/joint_states) und zeichnet das Brett mit OpenCV. Der Kamerasitz kann
einen eingebauten Fehler haben, den die Kalibrierung wiederfinden soll.

Themen: gemini/color/image_raw (mono8) und gemini/color/camera_info.
"""
import math

import numpy as np
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState

from . import aufbau, bild, geo
from .modell import JOINTS


def seat_with_error(arm, error_mm, error_deg):
    """Camera seat in arm_link6: nominal, turned by error_deg (rotation vector) and moved by error_mm."""
    nominal = arm.camera_nominal
    turn = geo.rv2r(np.radians(error_deg))
    return geo.transform(nominal[:3, :3] @ turn, nominal[:3, 3] + np.asarray(error_mm, float) / 1000.0)


class CameraFake(Node):
    def __init__(self):
        super().__init__('gemini_attrappe')
        self.declare_parameter('config_file', '')
        self.declare_parameter('seat_error_mm', [0.0, 0.0, 0.0])
        self.declare_parameter('seat_error_deg', [0.0, 0.0, 0.0])
        self.declare_parameter('rate', 5.0)
        self.declare_parameter('seed', 1)
        cfg = aufbau.config(self.get_parameter('config_file').value or None)
        self.setup = aufbau.Setup(cfg)
        self.seat = seat_with_error(self.setup.arm, self.get_parameter('seat_error_mm').value,
                                    self.get_parameter('seat_error_deg').value)
        self.images = bild.BoardImages(self.setup.board)
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))
        self.q = None
        self.create_subscription(JointState, 'sim/joint_states', self.on_truth, 10)
        self.pub_image = self.create_publisher(Image, 'gemini/color/image_raw', 2)
        self.pub_info = self.create_publisher(CameraInfo, 'gemini/color/camera_info', 2)
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self.on_timer)
        self.get_logger().info('Kamera-Attrappe läuft. Brett %.2f m vor der Schulter.' % self.setup.board_pose[0, 3])

    def on_truth(self, msg):
        self.q = np.array([msg.position[msg.name.index(n)] for n in JOINTS])

    def on_timer(self):
        if self.q is None:
            return
        stamp = self.get_clock().now().to_msg()                 # Aufnahmezeit, vor dem Zeichnen
        cam = self.setup.arm.camera(self.q, self.seat)
        gray = self.images.render(self.setup.camera, cam, self.setup.board_pose, self.rng)
        img = Image(height=gray.shape[0], width=gray.shape[1], encoding='mono8', is_bigendian=0, step=gray.shape[1])
        img.header.stamp = stamp
        img.header.frame_id = 'gemini_color_optical'
        img.data = gray.tobytes()
        k = self.setup.camera
        info = CameraInfo(height=k.height, width=k.width, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0],
                          p=[k.fx, 0.0, k.cx, 0.0, 0.0, k.fy, k.cy, 0.0, 0.0, 0.0, 1.0, 0.0],
                          r=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])
        info.header = img.header
        self.pub_image.publish(img)
        self.pub_info.publish(info)


def main():
    rclpy.init()
    node = CameraFake()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
