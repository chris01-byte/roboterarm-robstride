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

from roboterarm_planning import gewicht, szene
from roboterarm_planning.pruefung import check_path, clearances, too_near

from . import blick, messen

JOINTS = blick.JOINTS
FIRST_LOOK, SECOND_LOOK, unknown_volume = blick.FIRST_LOOK, blick.SECOND_LOOK, blick.unknown_volume
body_of = blick.body_of
# So viel Luft lassen freie Fahrten zu Tisch, Körper und Gegenständen. Der Arm hängt am Greifpunkt bis 5,5 mm durch. Ohne
# Abstand streifte er in MuJoCo auf 2 von 34 freien Fahrten die Tischplatte, mit 15 und 35 N (24.12.2026).
ABSTAND = 0.010
MIT_LUFT, OHNE_LUFT = 3, 12  # so oft wird geplant: erst mit um ABSTAND dickerem Tisch und Gegenstand, dann ohne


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
        self.momente = None                             # [(Winkel, Momente)] je Meldung, solange stand() misst
        node.create_subscription(Image, depth_topic, lambda m: setattr(self, 'depth', m), 2)
        node.create_subscription(JointState, 'joint_states', self._on_joints, 20)
        self._scene_changed()

    def _scene_changed(self):
        self.skip = {('arm_base_link', b.name) for b in self.world.scene.obstacles}
        self.tables = [b for b in self.world.scene.obstacles if b.name == 'tisch']

    def use(self, scene):
        """Plan and check with this scene from now on, for example with the measured surface (Flaeche.in_szene)."""
        self.world.scene = scene
        self._scene_changed()
        self.planer.add(self.tables)                    # MoveIt replaces the body of that name

    def _on_joints(self, msg):
        if all(n in msg.name for n in JOINTS):
            stellen = [msg.name.index(n) for n in JOINTS]
            self.joints = np.array([msg.position[i] for i in stellen])
            if self.momente is not None and len(msg.effort) == len(msg.name):
                self.momente.append((self.joints, [msg.effort[i] for i in stellen]))

    def spin(self, seconds):
        """Wait seconds in the node's clock (simulation time in lockstep), at most 10 x seconds + 10 s wall clock."""
        clock = self.node.get_clock()
        end = clock.now().nanoseconds + int(seconds * 1e9)
        wall_end = time.monotonic() + 10.0 * seconds + 10.0
        while clock.now().nanoseconds < end and time.monotonic() < wall_end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def stand(self, seconds=0.5):
        """Angles and joint torques of the resting arm, averaged, for weighing (gewicht.Waage)."""
        self.momente = []
        self.spin(seconds)
        gemessen, self.momente = self.momente, None
        if len(gemessen) < 5:
            raise gewicht.NichtGewogen('der Arm meldet keine Momente')
        return gewicht.Stand(*(tuple(np.mean([g[k] for g in gemessen], axis=0)) for k in (0, 1)))

    def view_pose(self, target, looks, extra=()):
        """Joint angles of the first reachable, free camera pose looking at target."""
        return blick.find_view(self.world, target, looks, extra, start=self.joints)

    def drive(self, q, extra=(), skip=(), attached=(), margin=ABSTAND):
        """Plan to joint angles q from the controller's set point, check, drive.

        The path keeps margin from table, robot body and objects, see plan(). margin=0: contact is all that counts, as
        it was before. Without power the arm reports no angles (NaN). MoveIt 2.12 can crash on these, so it is not asked.
        """
        start = self.planer.start(self.joints)
        if not np.all(np.isfinite(start)):
            return False, 'der Arm meldet keine Winkel'
        result, near = self.plan(q, start, extra, skip, attached, margin)
        if near is not None:
            return False, f'keine Bahn mit {margin * 1000:.0f} mm Abstand, {near[0]} käme bis auf ' \
                          f'{near[2] * 1000:.0f} mm an {near[1]}'
        return self.run(result, extra, skip, attached)

    def plan(self, q, start, extra=(), skip=(), attached=(), margin=ABSTAND):
        """(path, None) if it keeps margin, else (path, where it is too near). No path at all: (failed result, None).

        OMPL shortens its paths until they graze what is in the way: half of them came too near. So MoveIt first plans
        with table and objects grown by margin. That fails where the start or the goal is nearer by itself. Then it
        plans without, and the first path counts that comes no nearer than its start and goal.
        """
        if margin <= 0:
            return self.planer.joints(list(q), start=start)[0], None
        grown = [szene.grown(b, margin) for b in (*self.tables, *extra)]
        best = None
        for n in range(MIT_LUFT + OHNE_LUFT):
            result, _ = self.planer.joints(list(q), start=start, extra=grown if n < MIT_LUFT else (),
                                           pilz=n in (0, MIT_LUFT))         # ein zweites Mal käme dieselbe Bahn heraus
            near = self.near(result, extra, skip, attached, margin) if result.ok else None
            if result.ok and near is None:
                return result, None
            if best is None or result.ok:
                best = result, near
        return best

    def near(self, result, extra=(), skip=(), attached=(), margin=ABSTAND):
        """(link, body, distance in m) where the path comes nearer than margin, else None."""
        return too_near(self.world.geometry, self.world.scene, JOINTS, result.positions, margin, extra=extra,
                        skip=self.skip | set(skip), attached=attached)

    def enough_room(self, step, result, margin=ABSTAND):
        """check for plan_grasp: Does the arm keep margin from table and robot body, start and end included?

        Of the way to the pre-grasp only its end counts, because drive() plans that way itself.
        """
        poses = [result.end] if step == 'Vorgriff' else result.positions
        return not any(clearances(self.world.geometry, self.world.scene, JOINTS, q, margin, skip=self.skip) for q in poses)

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
