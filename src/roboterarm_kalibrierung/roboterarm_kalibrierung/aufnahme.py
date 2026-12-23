"""Aufnahme am Wandbrett und Ausgleichsrechnung (B4 und B5). Needs ROS.

The arm drives to every pose of the pose list, each from the same side,
stands still, the camera takes several images, the corners are averaged.
Every path is planned, checked against the scene and then driven exactly.
Nothing moves unless the hardware and the trajectory controller were
released by a person before.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState

from . import ausgleich, bild, lagen
from .modell import JOINTS


def gray_of(msg):
    """Grey image from a sensor_msgs/Image without cv_bridge."""
    data = np.frombuffer(msg.data, np.uint8)
    if msg.encoding == 'mono8':
        return data.reshape(msg.height, msg.step)[:, :msg.width].copy()
    if msg.encoding in ('rgb8', 'bgr8'):
        rgb = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3).astype(np.float32)
        w = (0.299, 0.587, 0.114) if msg.encoding == 'rgb8' else (0.114, 0.587, 0.299)
        return np.clip(rgb @ np.array(w), 0, 255).astype(np.uint8)
    raise ValueError(f'Bildformat {msg.encoding} wird nicht unterstützt')


class Recorder:
    def __init__(self, node, planer, setup, image_topic='gemini/color/image_raw', check=None):
        self.node = node
        self.planer = planer
        self.setup = setup
        self.check = check
        self.images = bild.BoardImages(setup.board)
        self.joint_state = None
        self.last_image = None
        node.create_subscription(JointState, 'joint_states', self._on_joints, 20)
        node.create_subscription(Image, image_topic, self._on_image, 2)

    def _on_joints(self, msg):
        if all(n in msg.name for n in JOINTS):
            self.joint_state = (time.time(), np.array([msg.position[msg.name.index(n)] for n in JOINTS]))

    def _on_image(self, msg):
        self.last_image = msg

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def current(self):
        return None if self.joint_state is None else self.joint_state[1].copy()

    def drive(self, q, label):
        """Plan to q, check, drive. Returns (ok, text)."""
        start = self.planer.start(self.current())
        result, _ = self.planer.joints(list(q), start=start)
        if not result.ok:
            return False, f'{label}: kein Weg ({result})'
        if self.check is not None:
            problem = self.check(result)
            if problem:
                return False, f'{label}: Prüfung der Bahn: {problem}'
        from moveit_msgs.msg import MoveItErrorCodes
        code = self.planer.execute(result)
        if code != MoveItErrorCodes.SUCCESS:
            return False, f'{label}: Fahrt abgebrochen ({code})'
        return True, f'{label}: {result.pipeline.split("_")[0]}, {result.duration:.1f} s'

    def capture(self, settle, count, min_share=1.0):
        """Stand still, take count images, average corners and joint angles.

        Only images taken after settling count, by their time stamp: one that arrives late shows the arm on its way.
        """
        self.spin(settle)
        frames, angles, seen = [], [], self.node.get_clock().now().nanoseconds
        end = time.time() + 10.0 + count
        while len(frames) < count and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            taken = Time.from_msg(self.last_image.header.stamp).nanoseconds if self.last_image else 0
            if taken > seen:
                seen = taken
                ids, uv = self.images.detect(gray_of(self.last_image))
                frames.append(dict(zip(ids.tolist(), uv)))
                angles.append(self.current())
        if not frames:
            return None, 'keine Bilder'
        common = sorted(k for k in frames[0] if sum(k in f for f in frames) >= min_share * len(frames))
        if len(common) < 6:
            return None, f'nur {len(common)} Ecken in allen Bildern'
        stack = np.array([[f[k] for k in common] for f in frames])
        spread = float(np.sqrt(np.mean(np.var(stack, axis=0).sum(axis=1))))
        view = ausgleich.View(np.mean(angles, axis=0), np.array(common), stack.mean(axis=0))
        return view, f'{len(common)} Ecken, {len(frames)} Bilder, Streuung {spread:.2f} px'

    def run(self, poses, settle=2.0, count=8, lead_deg=3.0, log=print):
        """Drive all poses, nearest first, each approached from the same side. Returns the views."""
        start = self.current()
        order = lagen.order([lagen.Pose(np.asarray(q), None, 0, 0, 0, 0, 0) for q in poses], start)
        views, lead = [], np.radians([0.0] + [lead_deg] * 5)
        lower, upper = self.setup.arm.lower, self.setup.arm.upper
        for i, pose in enumerate(order, 1):
            q = pose.q
            before = np.clip(q - lead, lower + 1e-3, upper - 1e-3)
            ok, text = self.drive(before, f'Lage {i} Vorlauf')
            if ok:
                ok, text = self.drive(q, f'Lage {i}')
            if not ok:
                log(f'  Lage {i:2d} übersprungen: {text}')
                continue
            view, info = self.capture(settle, count)
            if view is None:
                log(f'  Lage {i:2d} ohne Aufnahme: {info}')
                continue
            views.append(view)
            log(f'  Lage {i:2d}: {info}')
        return views

    def solve(self, views, sigma_px=0.2):
        return ausgleich.solve(self.setup.arm, self.setup.camera, self.setup.corners, views, self.setup.board_pose,
                               sigma_px=sigma_px)


def deg(v):
    return ' '.join(f'{math.degrees(x):+.3f}' for x in v)
