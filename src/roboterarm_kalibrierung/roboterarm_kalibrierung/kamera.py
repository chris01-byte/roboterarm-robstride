"""Pinhole camera. No ROS dependency. Distortion is left out: the corner
positions are corrected with the camera's own factory values before they
reach the calibration."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Camera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    margin: float

    @property
    def matrix(self):
        return np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.0]])

    def project(self, points_cam):
        """Pixel coordinates of points given in the optical frame."""
        p = np.atleast_2d(points_cam)
        return np.column_stack([self.fx * p[:, 0] / p[:, 2] + self.cx, self.fy * p[:, 1] / p[:, 2] + self.cy])

    def visible(self, points_cam, min_depth=0.08):
        p = np.atleast_2d(points_cam)
        uv = self.project(p)
        return ((p[:, 2] > min_depth) & (uv[:, 0] > self.margin) & (uv[:, 0] < self.width - self.margin)
                & (uv[:, 1] > self.margin) & (uv[:, 1] < self.height - self.margin))


def from_config(cfg):
    k = cfg['kamera']
    return Camera(k['breite'], k['hoehe'], k['fx'], k['fy'], k['cx'], k['cy'], k['rand'])
