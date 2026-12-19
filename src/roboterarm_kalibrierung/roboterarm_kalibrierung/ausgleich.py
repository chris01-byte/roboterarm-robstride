"""Bundle adjustment for the arm calibration. No ROS dependency.

Unknowns, 16 in all:
  seat    pose of the camera's optical frame in arm_link6 (3 rotation, 3 position)
  board   pose of the board in arm_base_link (3 rotation, 3 position)
  offsets zero offsets of J2, J3, J4 and J5

Observations: for every pose the measured joint angles and the detected
board corners in the image. Residual: detected minus predicted corner, in px.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares

from . import geo

SOLVED = (1, 2, 3, 4)       # indices of J2..J5


@dataclass
class View:
    q: np.ndarray           # measured joint angles, rad
    ids: np.ndarray         # corner numbers seen
    uv: np.ndarray          # detected corners, px


@dataclass
class Result:
    seat: np.ndarray
    board: np.ndarray
    offsets: np.ndarray     # all six, rad; J1 and J6 stay at the value given
    rms_px: float
    per_view_px: list
    std: dict = field(default_factory=dict)
    ok: bool = True
    message: str = ''


def _unpack(theta, offsets_fixed):
    seat = geo.transform(geo.rv2r(theta[0:3]), theta[3:6])
    board = geo.transform(geo.rv2r(theta[6:9]), theta[9:12])
    offsets = np.array(offsets_fixed, float).copy()
    offsets[list(SOLVED)] = theta[12:16]
    return seat, board, offsets


def predict(arm, camera, corners, seat, board, offsets, view):
    cam = arm.camera(view.q + offsets, seat)
    pts = (geo.inverse(cam) @ board @ np.column_stack([corners[view.ids], np.ones(len(view.ids))]).T).T[:, :3]
    return camera.project(pts)


def solve(arm, camera, corners, views, board_guess, seat_guess=None, offsets_fixed=np.zeros(6), sigma_px=1.0,
          solve_offsets=True):
    seat_guess = arm.camera_nominal if seat_guess is None else seat_guess
    x0 = np.concatenate([geo.r2rv(seat_guess[:3, :3]), seat_guess[:3, 3],
                         geo.r2rv(board_guess[:3, :3]), board_guess[:3, 3], np.zeros(4)])

    def residual(theta, free):
        full = x0.copy()
        full[free] = theta
        seat, board, offsets = _unpack(full, offsets_fixed)
        return np.concatenate([(predict(arm, camera, corners, seat, board, offsets, v) - v.uv).ravel()
                               for v in views]) / sigma_px

    # first the board alone, then everything together
    stages = [np.arange(6, 12), np.arange(16 if solve_offsets else 12)]
    x = x0.copy()
    for free in stages:
        r = least_squares(residual, x[free], args=(free,), method='lm', x_scale='jac', max_nfev=2000)
        x[free] = r.x
        x0 = x.copy()
    free = stages[-1]
    seat, board, offsets = _unpack(x, offsets_fixed)
    res = r.fun * sigma_px
    per_view, k = [], 0
    for v in views:
        n = 2 * len(v.ids)
        per_view.append(float(np.sqrt(np.mean(res[k:k + n] ** 2))))
        k += n
    out = Result(seat, board, offsets, float(np.sqrt(np.mean(res ** 2))), per_view, ok=r.success, message=r.message)
    jac = r.jac
    try:
        dof = max(1, len(res) - len(free))
        scale = (np.sum(res ** 2) / dof) / sigma_px ** 2
        cov = np.linalg.inv(jac.T @ jac) * max(scale, 1e-12) * sigma_px ** 0  # residuals already in units of sigma
        sd = np.sqrt(np.diag(cov))
        out.std = {'seat_rot_deg': np.degrees(sd[0:3]).tolist(), 'seat_mm': (1000 * sd[3:6]).tolist(),
                   'board_mm': (1000 * sd[9:12]).tolist()}
        if solve_offsets:
            out.std['offsets_deg'] = np.degrees(sd[12:16]).tolist()
    except np.linalg.LinAlgError:
        out.std = {}
    return out
