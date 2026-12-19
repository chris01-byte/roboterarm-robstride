"""Small rotation helpers. No ROS dependency."""
import math

import numpy as np


def rot(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def rpy(r, p, y):
    return rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)


def rv2r(v):
    v = np.asarray(v, float)
    angle = np.linalg.norm(v)
    return np.eye(3) if angle < 1e-15 else rot(v / angle, angle)


def r2rv(r):
    angle = math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2)))
    if angle < 1e-12:
        return np.zeros(3)
    if math.pi - angle < 1e-6:
        w, v = np.linalg.eigh(r + np.eye(3))
        axis = v[:, np.argmax(w)]
        return axis * angle
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]) / (2 * math.sin(angle))
    return axis * angle


def transform(r=None, t=None):
    m = np.eye(4)
    if r is not None:
        m[:3, :3] = r
    if t is not None:
        m[:3, 3] = t
    return m


def inverse(m):
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def angle_between(ra, rb):
    return math.degrees(np.linalg.norm(r2rv(ra.T @ rb)))
