"""Kinematics of the arm with calibration parameters. No ROS dependency.

The angle a motor reports is q_measured. The real joint angle is
q_measured + zero offset. The offsets of J2 to J5 are found by the
calibration; J1 and J6 cannot be told apart from the board pose and the
camera seat and stay at their mechanical zero (milestone B1).

Frames: arm_base_link, the links of the URDF, arm_grasp_point, and the
optical frame of the camera (z along the view, x right, y down in the image).
"""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

from . import geo

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
# axes of the optical frame (columns: x right, y down, z along the view) in the body frame of camera_nominal (x along the view)
BODY_TO_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


class Arm:
    def __init__(self, urdf_xml, prefix='arm_'):
        root = ET.fromstring(urdf_xml)
        joints = {j.get('name'): j for j in root.findall('joint')}
        self.chain = []
        for name in JOINTS:
            j = joints[name]
            o = j.find('origin')
            self.chain.append((np.array([float(v) for v in o.get('xyz').split()]),
                               geo.rpy(*[float(v) for v in o.get('rpy', '0 0 0').split()]),
                               np.array([float(v) for v in j.find('axis').get('xyz').split()])))
        self.lower = np.array([float(joints[n].find('limit').get('lower')) for n in JOINTS])
        self.upper = np.array([float(joints[n].find('limit').get('upper')) for n in JOINTS])

        def fixed(name):
            o = joints[prefix + name + '_fixed'].find('origin')
            return geo.transform(geo.rpy(*[float(v) for v in o.get('rpy').split()]),
                                 [float(v) for v in o.get('xyz').split()])
        self.grasp = fixed('grasp_point')
        cam = fixed('camera_nominal')
        self.camera_nominal = geo.transform(cam[:3, :3] @ BODY_TO_OPTICAL, cam[:3, 3])

    def link6(self, q):
        """Pose of arm_link6 in arm_base_link for real joint angles q."""
        m = np.eye(4)
        for (xyz, r0, axis), angle in zip(self.chain, q):
            step = geo.transform(r0 @ geo.rot(axis, angle), xyz)
            m = m @ step
        return m

    def grasp_point(self, q):
        return self.link6(q) @ self.grasp

    def camera(self, q, seat=None):
        """Optical frame of the camera. seat: camera pose in arm_link6, nominal if None."""
        return self.link6(q) @ (self.camera_nominal if seat is None else seat)

    def ik_view(self, position, direction, seeds=(), seat=None, tol=1e-4):
        """Joint angles that put the camera at position looking along direction; the turn about the view is free."""
        tip = self.camera_nominal if seat is None else seat
        direction = np.asarray(direction, float) / np.linalg.norm(direction)
        middle, span = (self.lower + self.upper) / 2, (self.upper - self.lower)

        def task(q):
            m = self.link6(q) @ tip
            return np.concatenate([m[:3, 3] - position, 0.1 * np.cross(m[:3, 2], direction), [0.1 * (1 - m[:3, 2] @ direction)]])

        def residual(q):
            # the free turn is spent on staying away from the joint limits
            return np.concatenate([task(q), 2e-4 * (q - middle) / span])

        best = None
        for seed in seeds:
            seed = np.clip(np.asarray(seed, float), self.lower + 1e-6, self.upper - 1e-6)
            r = least_squares(residual, seed, bounds=(self.lower, self.upper), xtol=1e-12, ftol=1e-12, max_nfev=300)
            if np.linalg.norm(task(r.x)) < tol:
                margin = np.min(np.minimum(r.x - self.lower, self.upper - r.x))
                if best is None or margin > best[0]:
                    best = (margin, r.x)
                if margin > np.radians(5):
                    break
        return None if best is None else best[1]

    def ik(self, target, frame='link6', seeds=(), seat=None, tol=1e-4):
        """Joint angles that put frame (link6, grasp or camera) at target, within the limits, or None."""
        tip = {'link6': np.eye(4), 'grasp': self.grasp,
               'camera': self.camera_nominal if seat is None else seat}[frame]

        def residual(q):
            m = self.link6(q) @ tip
            return np.concatenate([m[:3, 3] - target[:3, 3], 0.1 * geo.r2rv(target[:3, :3].T @ m[:3, :3])])

        best = None
        for seed in seeds:
            seed = np.clip(np.asarray(seed, float), self.lower + 1e-6, self.upper - 1e-6)
            r = least_squares(residual, seed, bounds=(self.lower, self.upper), xtol=1e-12, ftol=1e-12, max_nfev=200)
            err = np.linalg.norm(r.fun)
            if err < tol and (best is None or err < best[0]):
                best = (err, r.x)
                break
        return None if best is None else best[1]
