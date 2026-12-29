"""Small client for move_group: plan with Pilz or OMPL, change the planning scene. Needs ROS.

Every call only plans unless execute=True is given. Executing still needs the
hardware and the trajectory controller released by a person beforehand.
Before anything moves, the guard of the motors hears whether the arm keeps
clearance on the way (announce, contracts/frei.md).
"""
import copy
import json
import math
import time
import xml.etree.ElementTree as ET

import numpy as np
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, BoundingVolume, CollisionObject,
                             Constraints, JointConstraint, MoveItErrorCodes, OrientationConstraint,
                             PlanningScene, PlanningSceneComponents, PositionConstraint, RobotState, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import aufrecht, szene

GROUP = 'arm'
FRAME = 'arm_base_link'
TIP = 'arm_grasp_point'
JOINTS = [f'arm_j{i}' for i in range(1, 7)]
PILZ, LINE = 'pilz_industrial_motion_planner', 'LIN'
LINEAR_SCALING = 0.25       # 0,025 m/s auf der Geraden
OMPL_ATTEMPTS = 3
JOINT_SCALING = 0.8         # 0,4 rad/s, der Regler schießt bis etwa 20 % darüber
# The rest pose lies exactly on the lower limit of J2. A zero error or encoder noise makes the arm
# report a little below it, and MoveIt would then refuse to plan at all. Start states up to this far
# outside a limit are put back onto it; anything further is left for MoveIt to reject.
START_TOLERANCE = math.radians(2.0)
SAME_POINT = 0.01           # so nah muss der Sollwert am Ende einer Bahn stehen, damit drive_back sie zurückfährt, rad
SAG = 0.06                  # rad, weiter hängt kein Gelenk neben seinem Sollwert (allowed_start_tolerance in moveit_controllers.yaml)
TRIM_SPEED = 0.1            # rad/s, höchstens so schnell verschiebt trim den Sollwert
PEAK = 1.875                # so viel schneller als im Mittel ist eine ruckfreie Bewegung aus der Ruhe in ihrer Mitte
FREIER_WEG, ARM_FREI = 'arm/freier_weg', 'arm/frei'     # an den Wächter und von ihm, contracts/frei.md
OMPL, UPRIGHT = 'ompl', 'aufrecht'
# Bricht jemand ab, bremst der Arm auf seinem Weg in dieser Zeit bis zum Stand. Bis der Regler davon hört, fährt er noch so lange weiter.
BRAKE, LATENCY = 0.5, 0.02
ERRORS = {v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)}


class Abgebrochen(RuntimeError):
    """Jemand hat den Auftrag zurückgenommen (Planer.abbruch). Der Arm steht auf seinem geprüften Weg und hält, was er hat."""


def error_name(code):
    return ERRORS.get(code, str(code))


def pose_msg(position, quaternion=(0.0, 0.0, 0.0, 1.0)):
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in position)
    p.orientation = Quaternion(x=float(quaternion[0]), y=float(quaternion[1]), z=float(quaternion[2]),
                               w=float(quaternion[3]))
    return p


def collision_object(body, operation=CollisionObject.ADD):
    obj = CollisionObject()
    obj.header.frame_id = FRAME
    obj.id = body.name
    obj.operation = operation
    if operation != CollisionObject.ADD:
        return obj
    for part in body.quader() if hasattr(body, 'quader') else [body]:       # a map (karte.Karte) is one object of many boxes
        shape = SolidPrimitive()
        if isinstance(part, szene.Box):
            shape.type, shape.dimensions = SolidPrimitive.BOX, [float(v) for v in part.size]
        else:
            shape.type, shape.dimensions = SolidPrimitive.CYLINDER, [float(part.height), float(part.radius)]
        obj.primitives.append(shape)
        yaw = getattr(part, 'yaw', 0.0)
        obj.primitive_poses.append(pose_msg(part.center, (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))))
    return obj


def reversed_trajectory(path):
    """The same path point by point, driven from its end back to its start in the same time.

    It is at rest at both ends. MoveIt sometimes starts a path with 0.001 rad/s, and the controller refuses a path that ends so.
    """
    seconds = [_seconds(p) for p in path.points]
    out = JointTrajectory(joint_names=path.joint_names)
    for p, t in zip(reversed(path.points), reversed(seconds)):
        out.points.append(JointTrajectoryPoint(
            positions=p.positions, velocities=[-v for v in p.velocities], accelerations=p.accelerations,
            time_from_start=Duration(seconds=seconds[-1] - t).to_msg()))
    for p in (out.points[0], out.points[-1]):
        p.velocities = [0.0] * len(p.velocities)
    return out


def _seconds(point):
    return point.time_from_start.sec + point.time_from_start.nanosec * 1e-9


def straight(start, end):
    """A short path from one set point to another, at rest at both ends."""
    seconds = max(0.5, PEAK * np.abs(np.subtract(end, start)).max() / TRIM_SPEED)
    return JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
        positions=[float(v) for v in p], velocities=[0.0] * len(JOINTS), accelerations=[0.0] * len(JOINTS),
        time_from_start=Duration(seconds=t).to_msg()) for p, t in ((start, 0.0), (end, seconds))])


def lead_in(path, ahead, limits, fade=True):
    """The same path, but it starts by ahead (rad per joint) beside its first point and runs into it without a jerk.

    At its end both are the same. A path too short for that at TRIM_SPEED gets more time. fade=False: beside it all the way.
    """
    ahead, total = np.asarray(ahead, float), _seconds(path.points[-1])
    if not fade:
        out = copy.deepcopy(path)
        for p in out.points:
            p.positions = [float(v) for v in np.clip(np.array(p.positions) + ahead, *limits)]
        return out
    if total <= 0.0:
        return straight(np.add(path.points[0].positions, ahead), path.points[-1].positions)
    out, slower = copy.deepcopy(path), max(1.0, PEAK * np.abs(ahead).max() / TRIM_SPEED / total)
    for p in out.points:
        x = _seconds(p) / total
        rest = [1 - x ** 3 * (10 - 15 * x + 6 * x ** 2), -30 * x ** 2 * (1 - x) ** 2, -60 * x * (1 - 3 * x + 2 * x ** 2)]
        p.positions = [float(v) for v in np.clip(np.array(p.positions) + ahead * rest[0], *limits)]
        for name, k in (('velocities', 1), ('accelerations', 2)):
            if len(getattr(p, name)):
                setattr(p, name, [float(v) for v in (np.array(getattr(p, name)) + ahead * rest[k] / total ** k) / slower ** k])
        p.time_from_start = Duration(seconds=x * total * slower).to_msg()
    return out


def _along(path, t):
    """Set points of a path at these times, s: (positions, velocities), each (n, 6)."""
    times = np.array([_seconds(p) for p in path.points])
    q = np.array([p.positions for p in path.points], float)
    v = np.array([p.velocities if len(p.velocities) else np.zeros(q.shape[1]) for p in path.points], float)
    t = np.clip(np.atleast_1d(t), times[0], times[-1])
    if len(times) < 2:
        return np.repeat(q, len(t), axis=0), np.zeros((len(t), q.shape[1]))
    i = np.clip(np.searchsorted(times, t, side='right') - 1, 0, len(times) - 2)
    long = np.maximum(times[i + 1] - times[i], 1e-9)[:, None]
    x, a, b, va, vb = ((t - times[i])[:, None]) / long, q[i], q[i + 1], v[i] * long, v[i + 1] * long
    where = a + x * va + x ** 2 * (3 * (b - a) - 2 * va - vb) + x ** 3 * (2 * (a - b) + va + vb)       # as the controller fills it in
    return where, (va + 2 * x * (3 * (b - a) - 2 * va - vb) + 3 * x ** 2 * (2 * (a - b) + va + vb)) / long


def where_on(path, q, about, near=SAME_POINT):
    """At which time does the path pass q, s? about: when it should, in case it comes by twice. None: nowhere near."""
    times = np.arange(0.0, _seconds(path.points[-1]) + 0.01, 0.01)
    beside = np.abs(_along(path, times)[0] - q).max(axis=1)
    best = int(np.argmin(beside + 0.02 * np.abs(times - about)))
    return float(times[best]) if beside[best] <= near else None


def braked(path, start, seconds=BRAKE):
    """What comes after start (s) on this path, ever slower, until the arm stands on it after seconds."""
    t = np.linspace(0.0, seconds, 11)
    q, v = _along(path, start + t - t ** 2 / (2 * seconds))
    v = v * (1.0 - t / seconds)[:, None]
    return JointTrajectory(joint_names=path.joint_names, points=[JointTrajectoryPoint(
        positions=[float(w) for w in a], velocities=[float(w) for w in b], time_from_start=Duration(seconds=float(s)).to_msg())
        for a, b, s in zip(q, v, t)])


def planned(q):
    """Result for a path that did not come from MoveIt (aufrecht.Wegsuche), (n, 6). Every joint as fast as MoveIt would let it."""
    times, speed, acceleration = aufrecht.fahrplan(q)
    path = JointTrajectory(joint_names=JOINTS, points=[JointTrajectoryPoint(
        positions=[float(w) for w in a], velocities=[float(w) for w in b], accelerations=[float(w) for w in c],
        time_from_start=Duration(seconds=float(s)).to_msg()) for a, b, c, s in zip(q, speed, acceleration, times)])
    return Result(MoveItErrorCodes.SUCCESS, RobotTrajectory(joint_trajectory=path), pipeline=UPRIGHT)


class Result:
    def __init__(self, code, trajectory=None, seconds=0.0, pipeline='', planner=''):
        self.code = code
        self.trajectory = trajectory
        self.seconds = seconds
        self.pipeline = pipeline
        self.planner = planner
        self.clear = None               # for every waypoint: clearance all around up to the next one? None: nobody has looked

    def free_from(self, back=False):
        """Number of the waypoint from which on the arm has clearance to the end, None: not even there. back: driven backwards."""
        if not self.clear or len(self.clear) != len(self.positions):
            return None
        clear = self.clear[::-1] if back else self.clear
        blocked = [i for i, ok in enumerate(clear) if not ok]
        first = blocked[-1] + 1 if blocked else 0
        return first if first < len(clear) else None

    @property
    def ok(self):
        return self.code == MoveItErrorCodes.SUCCESS

    @property
    def positions(self):
        return [list(p.positions) for p in self.trajectory.joint_trajectory.points] if self.trajectory else []

    @property
    def end(self):
        return self.positions[-1] if self.positions else None

    @property
    def duration(self):
        if not self.trajectory or not self.trajectory.joint_trajectory.points:
            return 0.0
        return _seconds(self.trajectory.joint_trajectory.points[-1])

    def __repr__(self):
        return f'{self.pipeline}/{self.planner}: {error_name(self.code)}'


def urdf_limits():
    """Lower and upper position limits of the six joints from the arm model."""
    import xacro
    from ament_index_python.packages import get_package_share_directory
    path = f"{get_package_share_directory('roboterarm_description')}/urdf/roboterarm.urdf.xacro"
    joints = {j.get('name'): j for j in ET.fromstring(xacro.process_file(path).toxml()).findall('joint')}
    lower = np.array([float(joints[n].find('limit').get('lower')) for n in JOINTS])
    upper = np.array([float(joints[n].find('limit').get('upper')) for n in JOINTS])
    return lower, upper


class Planer:
    # Somebody may set this: a function that says whether the order is called off. Then the arm brakes on its path, and
    # whatever was waiting ends with Abgebrochen. While the arm does not move, that is all that happens.
    abbruch = None
    _driving = None                                     # (path, when it began) while the controller follows it

    def __init__(self, node, limits=None):
        self.node = node
        self.limits = limits if limits is not None else urdf_limits()
        self.action = ActionClient(node, MoveGroup, 'move_action')
        self.executor = ActionClient(node, ExecuteTrajectory, 'execute_trajectory')
        self.controller = ActionClient(node, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        self.ik = node.create_client(GetPositionIK, 'compute_ik')
        self.fk_client = node.create_client(GetPositionFK, 'compute_fk')
        self.get_scene = node.create_client(GetPlanningScene, 'get_planning_scene')
        self.apply = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.validity = node.create_client(GetStateValidity, 'check_state_validity')
        self._reference = None
        self._trimmed = None                            # (set point, where the arm stands with it) after trim() and lines
        node.create_subscription(JointTrajectoryControllerState, 'arm_controller/controller_state',
                                 self._on_controller, 10)
        self._reported = None                           # the guard's last word on arm/frei, None: no guard is running
        self.free = False                               # had the arm clearance where the path announced last ended?
        self._way = node.create_publisher(String, FREIER_WEG, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Bool, ARM_FREI, lambda m: setattr(self, '_reported', m.data), 10)

    def announce(self, points=(), free_from=0):
        """Tell the guard of the motors through which set points the arm is about to go, and from which on it has clearance.

        On such a path, and only there, it reports the arm as free: If the computer fails, the power board then lets the motors
        hold (contracts/frei.md). Without points the arm is about to work, and nothing may move before the guard says so
        too: True once it does, or if there is no guard.
        """
        self.free = len(points) > 0
        self._way.publish(String(data=json.dumps({'weg': [[round(float(v), 5) for v in p] for p in points],
                                                  'frei_ab': int(free_from)})))
        end = time.time() + 1.0
        while not self.free and self._reported and time.time() < end:
            import rclpy
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return self.free or not self._reported

    def _announce_path(self, path, free_from):
        return self.announce() if free_from is None else self.announce([p.positions for p in path.points], free_from)

    def _now(self):
        """Time of the node in s: simulation time in lockstep, else wall clock."""
        return self.node.get_clock().now().nanoseconds * 1e-9

    def _on_controller(self, msg):
        if all(n in msg.joint_names for n in JOINTS) and len(msg.reference.positions) == len(msg.joint_names):
            self._reference = (self._now(), [msg.reference.positions[msg.joint_names.index(n)] for n in JOINTS])

    def reference(self, max_age=0.5):
        """Where the trajectory controller is pointing right now, or None if it is not running.

        Under gravity the arm hangs a little below this. A new path must start here,
        not at the measured angles: otherwise the set point jumps down to where the arm
        hangs, the motors let go for a moment and the arm sags with a jerk.
        """
        if self._reference is None:
            return None
        end = time.time() + 1.0
        while self._now() - self._reference[0] > max_age:           # after a long calculation: take in what has come since
            if time.time() > end:
                return None
            import rclpy
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return list(self._reference[1])

    def start(self, measured):
        """Start state for the next path: the controller's set point, else the measured angles.

        After trim() the set point is ahead of where the arm stands. MoveIt takes the start for the arm itself, so it gets
        the place the arm really is at. execute() then leads from the set point into the path.
        """
        ref = self.reference()
        if ref is None:
            return list(measured)
        if self._trimmed and np.abs(np.subtract(ref, self._trimmed[0])).max() < 1e-3:
            return list(self._trimmed[1])
        return ref

    def wait(self, timeout=30.0):
        return (self.action.wait_for_server(timeout_sec=timeout) and self.ik.wait_for_service(timeout_sec=timeout)
                and self.apply.wait_for_service(timeout_sec=timeout))

    def _spin(self, future, timeout):
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            self.check_abbruch()
            import rclpy
            rclpy.spin_once(self.node, timeout_sec=0.02)
        return future.result() if future.done() else None

    def check_abbruch(self):
        """Raises Abgebrochen once the arm stands still, if somebody has called the order off."""
        if self.abbruch is None or not self.abbruch():
            return
        driving, asked = self._driving, self.abbruch
        self.abbruch = self._driving = None             # braking itself is not called off
        try:
            if driving is not None:
                self.brake(*driving)
        finally:
            self.abbruch = asked
        raise Abgebrochen('der Auftrag wurde zurückgenommen')

    def brake(self, path, since):
        """Come to rest on the path being driven, and stay there. True once the arm stands.

        If its goal is just taken back, the controller stops at once, and at the angles it measures: The set point would jump down to
        where the arm hangs. So it gets the next bit of the same path instead, slower and slower. The guard still knows this
        path, so the arm stays as free or not free as it was.
        """
        if self._reference is None:
            return False
        seen, here = self._reference
        at = where_on(path, here, seen - since)
        if at is None:                                  # not on its way yet, or already past the end
            at = 0.0 if seen - since < 0.5 else _seconds(path.points[-1])
        goal = FollowJointTrajectory.Goal(trajectory=braked(path, at + max(self._now() - seen, 0.0) + LATENCY))
        handle = self._spin(self.controller.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            return False
        done = self._spin(handle.get_result_async(), 5.0)
        return done is not None and done.status == GoalStatus.STATUS_SUCCEEDED

    def _drive(self, handle, path, timeout):
        """Wait until this path is driven: its result, or None if that takes too long.

        Then the arm stops, and also if this program fails meanwhile: Nobody waits for it any more.
        """
        self._driving, done = (path, self._now()), None
        try:
            done = self._spin(handle.get_result_async(), timeout)
            return done
        finally:
            driving, self._driving = self._driving, None        # None already, if check_abbruch() has stopped it
            if done is None and driving is not None and self.node.context.ok():
                self.brake(*driving)

    # ---- scene -------------------------------------------------------------------------

    def apply_scene(self, scene_msg):
        scene_msg.is_diff = True
        scene_msg.robot_state.is_diff = True
        request = ApplyPlanningScene.Request(scene=scene_msg)
        # Once in 285 runs no answer came (27.12.2026). To put the same bodies in twice changes nothing.
        response = self._spin(self.apply.call_async(request), 10.0) or self._spin(self.apply.call_async(request), 10.0)
        if response is None or not response.success:
            raise RuntimeError('Planungsszene nicht übernommen')

    def add(self, bodies):
        scene = PlanningScene()
        scene.world.collision_objects = [collision_object(b) for b in bodies]
        self.apply_scene(scene)

    def detach(self, name, link='arm_link6'):
        """Take an object off the gripper. MoveIt puts it back into the world where it is now."""
        scene = PlanningScene()
        att = AttachedCollisionObject(link_name=link)
        att.object = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        scene.robot_state.attached_collision_objects.append(att)
        self.apply_scene(scene)

    def objects(self):
        """Names of the objects in the world and of those hanging on the robot."""
        request = GetPlanningScene.Request()
        request.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                          | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
        response = self._spin(self.get_scene.call_async(request), 10.0)
        if response is None:
            raise RuntimeError('Planungsszene nicht lesbar')
        world = {o.id for o in response.scene.world.collision_objects}
        attached = {a.object.id for a in response.scene.robot_state.attached_collision_objects}
        return world, attached

    def remove(self, names):
        """Remove objects, whether they hang on the gripper or stand in the world. Unknown names are skipped."""
        world, attached = self.objects()
        for name in names:
            if name in attached:
                self.detach(name)
                world.add(name)             # MoveIt puts it back into the world
        scene = PlanningScene()
        for name in names:
            if name not in world:
                continue
            obj = CollisionObject(id=name, operation=CollisionObject.REMOVE)
            obj.header.frame_id = FRAME
            scene.world.collision_objects.append(obj)
        if scene.world.collision_objects:
            self.apply_scene(scene)

    def allow(self, name, link, allowed=True):
        """Allow or forbid contact between a world object and a link."""
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        response = self._spin(self.get_scene.call_async(request), 10.0)
        acm = response.scene.allowed_collision_matrix
        names = list(acm.entry_names)
        for n in (name, link):
            if n not in names:
                names.append(n)
                for entry in acm.entry_values:
                    entry.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(names)))
        acm.entry_names = names
        for entry in acm.entry_values:
            entry.enabled = list(entry.enabled) + [False] * (len(names) - len(entry.enabled))
        i, j = names.index(name), names.index(link)
        acm.entry_values[i].enabled[j] = allowed
        acm.entry_values[j].enabled[i] = allowed
        scene = PlanningScene()
        scene.allowed_collision_matrix = acm
        self.apply_scene(scene)

    def attach(self, name, link='arm_link6', body=None, at=None):
        """Hang an object onto the gripper.

        Without body and at: the object already in the world, where it is now. MoveIt takes
        its place on the gripper from the arm's current state, so this is only right when the
        arm really stands at the object.
        With body and at (joint angles): the object as it would hang when the arm stands at
        `at`. This is the right way while only planning.
        """
        scene = PlanningScene()
        att = AttachedCollisionObject(link_name=link, touch_links=[link])
        if body is None or at is None:
            att.object = CollisionObject(id=name, operation=CollisionObject.ADD)
            att.object.header.frame_id = FRAME
        else:
            link_pose = self.fk(at, link)
            obj = collision_object(body)
            obj.id = name
            inv = np.linalg.inv(link_pose)
            for pose in obj.primitive_poses:
                p = inv @ np.array([pose.position.x, pose.position.y, pose.position.z, 1.0])
                pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p[:3])
                r = inv[:3, :3]                         # upright bodies: their axes in the link frame
                pose.orientation = pose_msg((0, 0, 0), _quaternion(r)).orientation
            obj.header.frame_id = link
            att.object = obj
            self.remove([name])                         # first out of the world, then onto the gripper
        scene.robot_state.attached_collision_objects.append(att)
        self.apply_scene(scene)

    def fk(self, joints, link='arm_link6'):
        """Pose (4x4) of a link in arm_base_link for the given joint angles, from MoveIt."""
        request = GetPositionFK.Request(fk_link_names=[link], robot_state=self.state(joints))
        request.header.frame_id = FRAME
        response = self._spin(self.fk_client.call_async(request), 5.0)
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError('Vorwärtsrechnung von MoveIt fehlgeschlagen')
        p = response.pose_stamped[0].pose
        q = p.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        m = np.eye(4)
        m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
        m[:3, 3] = [p.position.x, p.position.y, p.position.z]
        return m

    # ---- kinematics --------------------------------------------------------------------

    def ik_solution(self, position, quaternion, seed=None, avoid_collisions=True):
        request = GetPositionIK.Request()
        r = request.ik_request
        r.group_name = GROUP
        r.ik_link_name = TIP
        r.avoid_collisions = avoid_collisions
        r.pose_stamped.header.frame_id = FRAME
        r.pose_stamped.pose = pose_msg(position, quaternion)
        r.timeout.nanosec = 100_000_000
        if seed is not None:
            r.robot_state = self.state(seed)
        response = self._spin(self.ik.call_async(request), 5.0)
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        js = response.solution.joint_state
        return [js.position[js.name.index(n)] for n in JOINTS]

    def in_the_way(self, positions):
        """What does MoveIt say to a path it has not planned itself? '' if every pose is free for it, else what touches what."""
        for q in positions:
            request = GetStateValidity.Request(robot_state=self.state(q), group_name=GROUP)
            answer = self._spin(self.validity.call_async(request), 5.0)
            if answer is None:
                return 'MoveIt antwortet nicht'
            if not answer.valid:
                pairs = {tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in answer.contacts}
                return ', '.join(f'{a} an {b}' for a, b in sorted(pairs)) or 'eine Stellung ist für MoveIt nicht erlaubt'
        return ''

    # ---- planning ----------------------------------------------------------------------

    def state(self, joints):
        state = RobotState(is_diff=True)
        if joints is not None:
            state.joint_state = JointState(name=JOINTS, position=[float(v) for v in self.inside(joints)])
        return state

    def inside(self, joints):
        """Put angles that lie at most START_TOLERANCE outside a limit back onto the limit."""
        q = np.array(joints, float)
        lower, upper = self.limits
        near = ((q < lower) & (q >= lower - START_TOLERANCE)) | ((q > upper) & (q <= upper + START_TOLERANCE))
        if near.any():
            names = ', '.join(f'{n} {math.degrees(v):+.2f} Grad' for n, v, k in zip(JOINTS, q, near) if k)
            self.node.get_logger().info(f'Startstellung knapp außerhalb der Grenze, auf die Grenze gesetzt: {names}',
                                        throttle_duration_sec=5.0)
        return np.where(near, np.clip(q, lower, upper), q)

    @staticmethod
    def joint_goal(joints):
        c = Constraints()
        for name, value in zip(JOINTS, joints):
            c.joint_constraints.append(JointConstraint(joint_name=name, position=float(value), tolerance_above=1e-3,
                                                       tolerance_below=1e-3, weight=1.0))
        return c

    @staticmethod
    def pose_goal(position, quaternion, tolerance=1e-3):
        c = Constraints()
        pc = PositionConstraint(link_name=TIP, weight=1.0)
        pc.header.frame_id = FRAME
        region = BoundingVolume()
        region.primitives.append(SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance]))
        region.primitive_poses.append(pose_msg(position))
        pc.constraint_region = region
        c.position_constraints.append(pc)
        oc = OrientationConstraint(link_name=TIP, weight=1.0, absolute_x_axis_tolerance=tolerance,
                                   absolute_y_axis_tolerance=tolerance, absolute_z_axis_tolerance=tolerance)
        oc.header.frame_id = FRAME
        oc.orientation = pose_msg((0, 0, 0), quaternion).orientation
        c.orientation_constraints.append(oc)
        return c

    def plan(self, goal, start=None, pipeline=PILZ, planner='PTP', execute=False, seconds=5.0, scaling=JOINT_SCALING,
             extra=()):
        """extra: bodies that are in the way for this one plan only. They never enter the scene itself."""
        if execute and not self.announce():
            return Result(-1, pipeline=pipeline, planner=planner)
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = GROUP
        r.pipeline_id = pipeline
        r.planner_id = planner
        r.num_planning_attempts = 1
        r.allowed_planning_time = seconds
        r.max_velocity_scaling_factor = scaling
        r.max_acceleration_scaling_factor = scaling
        r.start_state = self.state(start)
        r.goal_constraints = [goal]
        g.planning_options.plan_only = not execute
        g.planning_options.planning_scene_diff.is_diff = True
        g.planning_options.planning_scene_diff.robot_state.is_diff = True
        g.planning_options.planning_scene_diff.world.collision_objects = [collision_object(b) for b in extra]
        handle = self._spin(self.action.send_goal_async(g), 10.0)
        if handle is None or not handle.accepted:
            return Result(-1, pipeline=pipeline, planner=planner)
        result = self._spin(handle.get_result_async(), seconds + (120.0 if execute else 10.0))
        if result is None:
            return Result(MoveItErrorCodes.TIMED_OUT, pipeline=pipeline, planner=planner)
        res = result.result
        return Result(res.error_code.val, res.planned_trajectory, res.planning_time, pipeline, planner)

    def execute(self, result, timeout=120.0, free_from=None):
        """Drive exactly this planned trajectory. Returns the MoveIt error code.

        free_from: Result.free_from(), if clearance was checked. None: On this path the arm works.
        Planned is where the arm goes. If the set point is ahead of it after trim(), it runs into the path on the way. Only
        along a straight line it stays ahead: Those are short and close to things, and the arm sags the same all along them.
        """
        if not self.executor.wait_for_server(timeout_sec=10.0):
            return MoveItErrorCodes.FAILURE
        path = self._from_set_point(result.trajectory.joint_trajectory, result.planner == LINE)
        if not self._announce_path(path, free_from):
            return MoveItErrorCodes.FAILURE
        goal = ExecuteTrajectory.Goal(trajectory=result.trajectory if path is result.trajectory.joint_trajectory else
                                      RobotTrajectory(joint_trajectory=path))
        handle = self._spin(self.executor.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return MoveItErrorCodes.FAILURE
        done = self._drive(handle, path, timeout)
        return MoveItErrorCodes.TIMED_OUT if done is None else done.result.error_code.val

    def _from_set_point(self, path, line):
        """path itself, or, after trim(), led into from where the controller points. line: it stays ahead to the end."""
        here = self.reference()
        if here is None or not path.points:
            return path
        ahead = np.subtract(here, path.points[0].positions)
        if not 1e-4 < np.abs(ahead).max() <= SAG:
            return path
        led = lead_in(path, ahead, self.limits, fade=not line)
        if line:
            self._trimmed = list(led.points[-1].positions), list(path.points[-1].positions)
        return led

    def drive_back(self, result, timeout=120.0, free_from=None):
        """Drive the path just driven back to its start, straight through the trajectory controller. True once it is there.

        For a load the arm cannot lift: It then stands up to 7 degrees beside its set point, and MoveIt refuses every
        path from there. The way back is the way up, point by point, so it needs no new plan and no new check. If the
        controller does not point to the end of that path, nothing moves. After trim() the arm itself has to stand there.
        """
        here = self.reference()
        if here is None or not result.ok or np.abs(np.subtract(self.start(here), result.end)).max() > SAME_POINT:
            return False
        back = reversed_trajectory(result.trajectory.joint_trajectory)
        return self._follow(self._from_set_point(back, result.planner == LINE), timeout, free_from)

    def trim(self, q, measured, timeout=30.0):
        """Under its load the arm hangs below its set point. Move that up by as much, so that the arm itself stands in q.

        q: the end of the path it just drove, measured: the angles it hangs at. Nothing is planned or checked for this: The
        path to q was, and the arm only comes closer to it. MoveIt could not do it, it takes the set point for the arm and
        refuses where that lies in a blocked cell of the map. Returns '' or why the set point stays where it is.
        """
        here = self.reference()
        if here is None:
            return 'der Bahnregler meldet keinen Sollwert'
        here, q, measured = (np.asarray(v, float) for v in (here, q, measured))
        beside = max(np.abs(q - measured).max(), np.abs(here - q).max())
        if not beside <= SAG:                                       # also if the arm reports no angles (NaN)
            return f'der Arm steht {math.degrees(beside):.1f}° neben seinem Sollwert, das ist kein Durchhang mehr'
        goal = np.clip(here + q - measured, *self.limits)
        if not self._follow(straight(here, goal), timeout, 0 if self.free else None):       # the arm only comes nearer to q
            return 'der Bahnregler hat es nicht gefahren'
        self._trimmed = list(goal), list(q)
        return ''

    def _follow(self, path, timeout, free_from=None):
        """Send a path straight to the trajectory controller. True once it is there."""
        if not self.controller.wait_for_server(timeout_sec=10.0) or not self._announce_path(path, free_from):
            return False
        goal = FollowJointTrajectory.Goal(trajectory=path)
        handle = self._spin(self.controller.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return False
        done = self._drive(handle, path, timeout)
        return done is not None and done.status == GoalStatus.STATUS_SUCCEEDED

    def joints(self, joints, start=None, execute=False, fallback=True, extra=(), pilz=True):
        """PTP to a joint vector; if Pilz hits something, OMPL searches a way round. extra: see plan.

        pilz=False: OMPL right away. For the same start and goal Pilz always finds the same path, OMPL a new one.
        """
        first = self.plan(self.joint_goal(joints), start, execute=execute, extra=extra) if pilz else None
        if pilz and (first.ok or not fallback):
            return first, None
        for _ in range(OMPL_ATTEMPTS):
            # OMPL sucht zufällig: eine verworfene Bahn heißt nicht, dass es keine gibt
            second = self.plan(self.joint_goal(joints), start, pipeline=OMPL, planner='RRTConnectkConfigDefault',
                               execute=execute, seconds=5.0, extra=extra)
            if second.ok:
                break
        return second, first

    def pose(self, position, quaternion, start=None, linear=False, execute=False, scaling=None):
        """PTP or LIN to a pose of the grasp point.

        Straight lines run at LINEAR_SCALING of the Cartesian limit by default: near the
        table the elbow and shoulder would otherwise have to turn faster than allowed.
        A joint can still just reach its limit there. Small errors of the inverse kinematics then carry
        it over by about 1 %, and Pilz refuses. So a line that was refused is planned once more at half
        the speed, unless it was to be driven right away.
        """
        if scaling is None:
            scaling = LINEAR_SCALING if linear else 1.0
        goal, planner = self.pose_goal(position, quaternion), LINE if linear else 'PTP'
        result = self.plan(goal, start, planner=planner, execute=execute, scaling=scaling)
        if linear and not result.ok and not execute:
            result = self.plan(goal, start, planner=planner, scaling=scaling / 2)
        return result


def _quaternion(r):
    """x, y, z, w of a rotation matrix."""
    w = np.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    q = np.array([x, y, z, w])
    return tuple(q / np.linalg.norm(q))


def end_of(result):
    return np.array(result.end) if result and result.end is not None else None
