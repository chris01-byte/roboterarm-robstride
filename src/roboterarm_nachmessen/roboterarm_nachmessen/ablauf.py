"""Hinsehen, nachmessen, annähern (Meilenstein C4). Needs ROS.

From a reported spot (by hand or from the OAK, to about 5 cm): look at it from
above, measure, come closer, measure again, and drive the gripper to the
pre-grasp in front of the object. Every path is planned, checked and then
driven exactly. Nothing moves unless hardware and trajectory controller were
released by a person before.
"""
import time

import numpy as np
import rclpy
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState

from roboterarm_planning.pruefung import check_path

from . import blick, messen

JOINTS = blick.JOINTS
FIRST_LOOK, SECOND_LOOK, unknown_volume = blick.FIRST_LOOK, blick.SECOND_LOOK, blick.unknown_volume
body_of = blick.body_of


def depth_of(msg):
    if msg.encoding != '16UC1':
        raise ValueError(f'Tiefenbild im Format {msg.encoding} wird nicht unterstützt')
    raw = np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
    return raw.astype(float) / 1000.0


class Looker:
    def __init__(self, node, planer, world, depth_topic='gemini/depth/image_raw'):
        self.node = node
        self.planer = planer
        self.world = world
        self.depth = None
        self.joints = None
        node.create_subscription(Image, depth_topic, lambda m: setattr(self, 'depth', m), 2)
        node.create_subscription(JointState, 'joint_states', self._on_joints, 20)
        self.skip = {('arm_base_link', b.name) for b in world.scene.obstacles}

    def _on_joints(self, msg):
        if all(n in msg.name for n in JOINTS):
            self.joints = np.array([msg.position[msg.name.index(n)] for n in JOINTS])

    def spin(self, seconds):
        """Wait seconds in the node's clock (simulation time in lockstep), at most 10 x seconds + 10 s wall clock."""
        clock = self.node.get_clock()
        end = clock.now().nanoseconds + int(seconds * 1e9)
        wall_end = time.monotonic() + 10.0 * seconds + 10.0
        while clock.now().nanoseconds < end and time.monotonic() < wall_end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def view_pose(self, target, looks, extra=()):
        """Joint angles of the first reachable, free camera pose looking at target."""
        return blick.find_view(self.world, target, looks, extra, start=self.joints)

    def drive(self, q, extra=(), skip=(), attached=()):
        """Plan to joint angles q from the controller's set point, check, drive."""
        result, _ = self.planer.joints(list(q), start=self.planer.start(self.joints))
        return self.run(result, extra, skip, attached)

    def run(self, result, extra=(), skip=(), attached=()):
        """Check a planned path on its own and drive exactly it. attached: what the arm carries, see check_path."""
        if not result.ok:
            return False, f'kein Weg ({result})'
        hit = check_path(self.world.geometry, self.world.scene, JOINTS, result.positions, extra=extra,
                         skip=self.skip | set(skip), attached=attached)
        if hit is not None:
            return False, f'Bahn träfe {hit[2]} mit {hit[1]}'
        from moveit_msgs.msg import MoveItErrorCodes
        code = self.planer.execute(result)
        return code == MoveItErrorCodes.SUCCESS, f'{result.pipeline.split("_")[0]}, {result.duration:.1f} s'

    def measure(self, hint, kind, frames=3):
        """Measure at hint from where the arm stands now, median over a few depth images.

        Only images taken after the arm came to rest count, by their time stamp. An image can arrive a second
        late, and seen from the new joint angles an old one puts the table centimetres off.
        """
        self.spin(1.0)
        results, seen = [], self.node.get_clock().now().nanoseconds
        end = time.time() + 20.0
        while len(results) < frames and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            taken = Time.from_msg(self.depth.header.stamp).nanoseconds if self.depth else 0
            if taken > seen:
                seen = taken
                cam = self.world.arm.camera(self.joints)
                pts = self.world.camera.points(depth_of(self.depth))
                world_pts = pts @ cam[:3, :3].T + cam[:3, 3]
                link6 = self.world.arm.link6(self.joints)
                results.append(messen.measure(world_pts, hint, kind, self.world.cfg,
                                              self.world.gripper_filter(link6), self.world.scene.table_top_z))
        good = [r for r in results if r.ok]
        if not good:
            return results[-1] if results else messen.Measurement(False, 'kein Tiefenbild nach dem Halt')
        return messen.median_of(good)
