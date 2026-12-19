"""Grasp poses for objects standing on a table. No ROS dependency.

Side grasp: the gripper comes in horizontally or slightly from above, the
jaws close horizontally and the camera sits on top. The pose is that of the
frame arm_grasp_point: z = approach direction, y = jaw axis, x = camera side.
"""
import math
from dataclasses import dataclass

import numpy as np

YAW_STEPS_DEG = (0, 15, -15, 30, -30, 45, -45)
PITCH_STEPS_DEG = (0, 20, 40)
PRE_GRASP = 0.10        # Abstand vor dem Griff, entlang der Anfahrrichtung
LIFT = 0.05             # Anheben nach dem Greifen


@dataclass(frozen=True)
class Grasp:
    yaw_deg: float
    pitch_deg: float
    position: tuple         # grasp point
    rotation: np.ndarray    # columns x, y, z of arm_grasp_point
    pre: tuple              # pre-grasp position
    lift: tuple             # position after lifting

    @property
    def quaternion(self):
        """x, y, z, w"""
        return quat_from_matrix(self.rotation)


def grasp_rotation(yaw, pitch):
    z = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
    y = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    x = np.cross(y, z)
    return np.column_stack([x, y, z])


def candidates(center, grip_height, lift=LIFT):
    """Grasp poses for an object whose axis stands at center (x, y), grip point height grip_height.

    The base direction points from the shoulder to the object. Around it the
    gripper may turn sideways and tilt down; the order is the preference.
    """
    base = math.atan2(center[1], center[0])
    out = []
    for pitch in PITCH_STEPS_DEG:
        for dyaw in YAW_STEPS_DEG:
            yaw, tilt = base + math.radians(dyaw), math.radians(pitch)
            rot = grasp_rotation(yaw, tilt)
            pos = np.array([center[0], center[1], grip_height])
            approach = rot[:, 2]
            out.append(Grasp(dyaw, pitch, tuple(pos), rot, tuple(pos - PRE_GRASP * approach),
                             tuple(pos + np.array([0.0, 0.0, lift]))))
    return out


def quat_from_matrix(r):
    """Quaternion x, y, z, w of a rotation matrix."""
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        w, x, y, z = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w, x, y, z = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w, x, y, z = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w, x, y, z = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)
