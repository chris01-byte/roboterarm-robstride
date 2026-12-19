"""The ChArUco board and its pose. No ROS dependency.

Board frame as in OpenCV: origin in the middle of the board, x to the
right and y downwards as printed, z into the board, away from the viewer.
A camera facing the printed side therefore looks along +z.
"""
from dataclasses import dataclass

import numpy as np

from . import geo


@dataclass(frozen=True)
class Board:
    squares_x: int
    squares_y: int
    square: float
    marker: float
    dictionary: str

    @property
    def size(self):
        return self.squares_x * self.square, self.squares_y * self.square

    def corners(self):
        """Inner chessboard corners in the board frame, in the order OpenCV numbers them."""
        w, h = self.size
        pts = [((i + 1) * self.square - w / 2, (j + 1) * self.square - h / 2, 0.0)
               for j in range(self.squares_y - 1) for i in range(self.squares_x - 1)]
        return np.array(pts)

    def outline(self):
        w, h = self.size
        return np.array([[-w / 2, -h / 2, 0], [w / 2, -h / 2, 0], [w / 2, h / 2, 0], [-w / 2, h / 2, 0]], float)


def from_config(cfg):
    b = cfg['brett']
    return Board(b['felder_breit'], b['felder_hoch'], b['feld'], b['marke'], b['woerterbuch'])


def wall_pose(cfg, base_height):
    """Board on a wall in front of the arm, printed face towards the robot, long side horizontal.

    base_height: height of arm_base_link above the floor.
    """
    w = cfg['wandbrett']
    centre = np.array([w['vor_der_schulter'], w['seitlich'], w['ueber_boden'] - base_height])
    z = np.array([1.0, 0.0, 0.0])                   # into the wall
    x = np.array([0.0, -1.0, 0.0])                  # to the right for someone facing the wall
    y = np.cross(z, x)                              # downwards
    return geo.transform(np.column_stack([x, y, z]), centre)
