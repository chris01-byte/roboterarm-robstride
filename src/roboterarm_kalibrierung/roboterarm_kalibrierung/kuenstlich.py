"""Synthetic calibration data and the accuracy that follows from it. No ROS dependency.

A "truth" is drawn: zero offsets of all six joints, the real camera seat and
the real board pose. From it the corners each pose would show are computed,
with noise on the corners and the joint angles. The calibration then has to
find the built-in errors again.
"""
from dataclasses import dataclass

import numpy as np

from . import ausgleich, geo


@dataclass
class Truth:
    offsets: np.ndarray     # rad, real = measured + offset
    seat: np.ndarray
    board: np.ndarray


def draw_truth(arm, board_nominal, cfg, rng, b1_deg=0.2):
    """Built-in errors. J1 and J6 only within what B1 leaves (b1_deg), J2..J5 as in the config."""
    k = cfg['kuenstlich']
    offsets = np.radians(rng.normal(0, [b1_deg] + [k['nullpunkt']] * 4 + [b1_deg]))
    turn = geo.rv2r(np.radians(rng.normal(0, k['kamera_winkel'], 3)))
    seat = geo.transform(arm.camera_nominal[:3, :3] @ turn, arm.camera_nominal[:3, 3] + rng.normal(0, k['kamera_lage'], 3))
    board = geo.transform(board_nominal[:3, :3] @ geo.rv2r(np.radians(rng.normal(0, 2.0, 3))),
                          board_nominal[:3, 3] + rng.normal(0, 0.01, 3))
    return Truth(offsets, seat, board)


def observe(arm, camera, corners, truth, poses, cfg, rng, sigma_px=None):
    """What the camera and the encoders report at every pose."""
    k = cfg['kuenstlich']
    sigma_px = k['ecken'] if sigma_px is None else sigma_px
    views = []
    for q_cmd in poses:
        q_real = np.asarray(q_cmd, float)
        q_meas = q_real - truth.offsets + np.radians(rng.normal(0, k['gelenk'], 6))
        q_meas[1] += np.radians(rng.uniform(-k['spiel_j2'], k['spiel_j2']))
        cam = arm.camera(q_real, truth.seat)
        pts = (geo.inverse(cam) @ truth.board @ np.column_stack([corners, np.ones(len(corners))]).T).T[:, :3]
        seen = np.where(camera.visible(pts))[0]
        uv = camera.project(pts[seen]) + rng.normal(0, sigma_px, (len(seen), 2))
        views.append(ausgleich.View(q_meas, seen, uv))
    return views


def grasp_error(arm, truth, result, pairs, offsets_used):
    """Where the fingers really end up when the camera has seen an object.

    pairs: (q_view, q_grasp, object point) with real angles. The camera at
    q_view sees the point; the arm, using the calibrated model, moves its grasp
    point there. Returns errors in m: across the approach and along it.
    """
    across, along = [], []
    for q_view, q_grasp, point in pairs:
        q_view_meas = q_view - truth.offsets
        p_cam = geo.inverse(arm.camera(q_view, truth.seat)) @ np.append(point, 1)
        seen = (arm.camera(q_view_meas + offsets_used, result.seat) @ p_cam)[:3]
        # the arm moves so that, in its own model, the grasp point lands on what it saw
        target = arm.grasp_point(q_grasp).copy()
        target[:3, 3] = seen
        q_cmd = arm.ik(target, frame='grasp', seeds=[q_grasp - truth.offsets])
        if q_cmd is None:
            continue
        q_cmd_meas = q_cmd - offsets_used           # angle the arm reports when its model says q_cmd
        real = arm.grasp_point(q_cmd_meas + truth.offsets)
        error = real[:3, 3] - point
        approach = real[:3, 2]
        along.append(abs(error @ approach))
        across.append(np.linalg.norm(error - (error @ approach) * approach))
    return np.array(across), np.array(along)
