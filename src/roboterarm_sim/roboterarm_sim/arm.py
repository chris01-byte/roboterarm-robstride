"""The simulated arm: six motors, gravity, friction and end stops. No ROS dependency.

This is not a physics simulation. Every joint is integrated on its own:

    inertia * acceleration = motor torque + gravity torque - friction

Gravity and inertia come from point masses on the kinematics of the URDF.
Coupling between the joints (reaction and Coriolis forces) is left out.
It is good enough to test sequences, limits, release and failure cases,
and it shows the arm dropping when the motors are off.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

from roboterarm_robstride import protocol as p

from .motor import FakeMotor


def _rot(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def _rpy(r, pitch, y):
    return _rot([0, 0, 1], y) @ _rot([0, 1, 0], pitch) @ _rot([1, 0, 0], r)


class Chain:
    """The serial chain of revolute joints of a URDF, in the order given."""

    def __init__(self, urdf_xml, joint_names):
        root = ET.fromstring(urdf_xml)
        found = {j.get('name'): j for j in root.findall('joint')}
        self.joints = []
        for name in joint_names:
            j = found[name]
            origin = j.find('origin')
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
            rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
            axis = [float(v) for v in j.find('axis').get('xyz').split()]
            self.joints.append((np.array(xyz), _rpy(*rpy), np.array(axis), j.find('child').get('link')))
        for (_, _, _, child), nxt in zip(self.joints, joint_names[1:]):
            if found[nxt].find('parent').get('link') != child:
                raise ValueError('joints do not form a chain')

    def frames(self, q):
        """Per joint: axis and a point on it in the base frame, rotation and origin of the child link."""
        out = []
        rot, pos = np.eye(3), np.zeros(3)
        for (xyz, r0, axis, child), angle in zip(self.joints, q):
            pos = pos + rot @ xyz
            rot = rot @ r0
            world_axis = rot @ axis
            rot = rot @ _rot(axis, angle)
            out.append((world_axis, pos.copy(), rot.copy(), child))
        return out


class FakeArm:
    def __init__(self, config, urdf_xml, sim, start=None):
        self.config = config
        self.joints = list(config.joints)
        self.sim = sim
        self.chain = Chain(urdf_xml, [j.name for j in self.joints])
        self.q = np.array(start if start is not None else [0.0] * len(self.joints), float)
        self.qd = np.zeros(len(self.joints))
        self.motors = [FakeMotor(j.can_id, j.profile, sim['temperature'], sim['supply_voltage'],
                                 zero_sta=sim.get('zero_sta', 1)) for j in self.joints]
        margin = math.radians(sim['hard_stop_margin_deg'])
        self.stops = [(j.lower - margin, j.upper + margin) for j in self.joints]
        self.payload = 0.0          # extra mass at the grasp point, kg
        # zero error of every joint: the motor reports the real angle minus this, rad
        self.zero_error = np.radians(sim.get('nullpunktfehler_deg', [0.0] * len(self.joints)))
        self.bus_connected = True
        self.cut_off = set()        # motors behind a loose bus cable inside the arm. They still have power
        self.time = 0.0
        self._steps = 0
        self._load = None
        self._sync_motors()

    @classmethod
    def from_files(cls, config, urdf_xml, sim_file, start=None):
        return cls(config, urdf_xml, yaml.safe_load(Path(sim_file).read_text(encoding='utf-8')), start)

    # ---- test bench --------------------------------------------------------------------

    def set_power(self, on):
        for motor in self.motors:
            motor.set_power(on)

    def count_like_factory(self, on):
        """From the next power-on the motors count 0 to 360 degrees as delivered, or -180 to 180 as set up."""
        for motor in self.motors:
            motor.stored[p.PARAM_ZERO_STA] = 0 if on else 1

    def loosen_bus_cable(self, joint_name):
        """The bus cable comes loose in front of this joint: from here on nothing reaches the motors. '': plugged in."""
        names = [j.name for j in self.joints]
        self.cut_off = {j.can_id for j in self.joints[names.index(joint_name):]} if joint_name else set()

    def set_fault(self, joint_name, bits):
        self.motors[[j.name for j in self.joints].index(joint_name)].set_fault(bits)

    def counts(self):
        """How often every motor got each frame type, by name."""
        return {j.name: {p.TYPE_NAMES.get(k, str(k)): v for k, v in sorted(m.counts.items())}
                for j, m in zip(self.joints, self.motors)}

    def modes(self):
        return [m.mode for m in self.motors]

    # ---- bus ---------------------------------------------------------------------------

    def handle(self, frame):
        """Replies of all motors to one frame from the host."""
        if not self.bus_connected:
            return []
        out = []
        for joint, motor in zip(self.joints, self.motors):
            if joint.can_id not in self.cut_off:
                out += motor.handle(frame, self.time)
        return out

    # ---- motion ------------------------------------------------------------------------

    def _sync_motors(self):
        for joint, motor, q, qd, e in zip(self.joints, self.motors, self.q, self.qd, self.zero_error):
            motor.position = joint.motor_position(q - e)
            motor.velocity = joint.motor_velocity(qd)

    def gravity_and_inertia(self):
        """Per joint: torque of gravity about the axis (Nm) and inertia of everything behind it (kg m^2)."""
        frames = self.chain.frames(self.q)
        g = self.sim['gravity']
        points = []
        for (axis, point, rot, child) in frames:
            link = self.sim['links'].get(child)
            if link:
                points.append((link['mass'], point + rot @ np.array(link['com'], float)))
            else:
                points.append((0.0, point))
        if self.payload:
            rot, origin = frames[-1][2], frames[-1][1]
            points.append((self.payload, origin + rot @ np.array(self.sim.get('grasp_point', [0.0, 0.0, -0.187]), float)))
        torque, inertia = [], []
        for i, (axis, point, _rot_i, _child) in enumerate(frames):
            t, inert = 0.0, 0.0
            for k, (mass, com) in enumerate(points):
                if k < i or not mass:
                    continue
                arm = com - point
                t += float(axis @ np.cross(arm, [0.0, 0.0, -mass * g]))
                inert += mass * float(np.sum(np.cross(axis, arm) ** 2))
            torque.append(t)
            inertia.append(inert)
        return torque, inertia

    def step(self, dt):
        """Advance the arm by dt seconds. Returns frames the motors send on their own (watchdog)."""
        self.time += dt
        out = []
        for motor in self.motors:
            out += motor.tick(self.time)
        if self._load is None or self._steps % 5 == 0:
            self._load = self.gravity_and_inertia()     # changes slowly, so not in every step
        self._steps += 1
        gravity, inertia = self._load
        for i, (joint, motor) in enumerate(zip(self.joints, self.motors)):
            spec = self.sim['motors'][joint.model]
            ratio = joint.gear_ratio
            motor.torque = motor.drive_torque()
            drive = joint.joint_effort(motor.torque)
            coulomb = spec['coulomb'] * ratio + (self.sim['gearbox_coulomb'] if ratio != 1.0 else 0.0)
            viscous = spec['viscous'] * ratio * ratio
            total_inertia = inertia[i] + spec['rotor_inertia'] * ratio * ratio
            push = drive + gravity[i] - viscous * self.qd[i]
            if abs(self.qd[i]) < 1e-4 and abs(push) <= coulomb:
                self.qd[i] = 0.0
            else:
                direction = math.copysign(1.0, self.qd[i]) if abs(self.qd[i]) >= 1e-4 else math.copysign(1.0, push)
                qd_new = self.qd[i] + (push - coulomb * direction) / total_inertia * dt
                if abs(self.qd[i]) >= 1e-4 and qd_new * self.qd[i] < 0 and abs(push) <= coulomb:
                    qd_new = 0.0            # friction stops the joint, it does not reverse it
                self.qd[i] = qd_new
            self.q[i] += self.qd[i] * dt
            low, high = self.stops[i]
            if self.q[i] < low:
                self.q[i], self.qd[i] = low, max(self.qd[i], 0.0)
            elif self.q[i] > high:
                self.q[i], self.qd[i] = high, min(self.qd[i], 0.0)
        self._sync_motors()
        return out if self.bus_connected else []
