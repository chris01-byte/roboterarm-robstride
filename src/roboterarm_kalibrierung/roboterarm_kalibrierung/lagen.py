"""Calibration poses: where the camera looks at the wall board from. No ROS dependency.

A pose is usable when every board corner lies inside the image, the joint
angles are at least LIMIT_MARGIN inside their limits, and the arm keeps
CLEARANCE from the robot body, the wall and itself.
"""
import math
from dataclasses import dataclass

import numpy as np

from . import geo

LIMIT_MARGIN = math.radians(5.0)
CLEARANCE = 0.03
# J6 axis distance from the J2 axis: elbow at most 118 degrees bent (0.256 m, about 1 cm spare),
# at most stretched (0.451 m)
WRIST_MIN, WRIST_MAX = 0.246, 0.452
DISTANCES = (0.22, 0.27, 0.32)
TILTS_DEG = (0, 15, 30, 40)
AZIMUTHS_DEG = tuple(range(0, 360, 45))
ROLLS_DEG = (0, 45, 90, 135, 180, -135, -90, -45)
SEEDS_DEG = [
    (0, 35, 0, 90, 90, -20), (0, 60, 0, 30, 90, 0), (0, 80, 0, 0, 90, 0), (0, 90, 0, -30, 90, 30),
    (-20, 60, 30, 40, 0, 0), (-20, 60, 60, 40, 180, 0), (0, 50, 90, 60, 90, 0), (-40, 70, 0, 20, 150, -30),
]
# collision pairs MoveIt keeps checking, see roboterarm_moveit_config
SELF_PAIRS = [('arm_link2', 'arm_base_link'), ('arm_link6', 'arm_base_link'), ('arm_link6', 'arm_link1'),
              ('arm_link6', 'arm_link2'), ('arm_link6', 'arm_link3')]


@dataclass(eq=False)
class Pose:
    q: np.ndarray           # joint angles, rad
    camera: np.ndarray      # camera pose it was made for
    distance: float
    tilt: float
    azimuth: float
    roll: float
    margin: float           # smallest distance to a joint limit, rad


def camera_targets(board_pose, board, camera):
    """Camera poses looking at the board centre from every distance, tilt, side and roll."""
    bx, by, bz = board_pose[:3, 0], board_pose[:3, 1], board_pose[:3, 2]
    centre = board_pose[:3, 3]
    corners = (board_pose @ np.column_stack([board.corners(), np.ones(len(board.corners()))]).T).T[:, :3]
    out = []
    for d in DISTANCES:
        for tilt in TILTS_DEG:
            for az in (AZIMUTHS_DEG if tilt else (0,)):
                t, a = math.radians(tilt), math.radians(az)
                direction = -math.cos(t) * bz + math.sin(t) * (math.cos(a) * bx + math.sin(a) * by)   # in front of the printed face
                z = -direction
                x0 = bx - (bx @ z) * z
                x0 /= np.linalg.norm(x0)
                for roll in ROLLS_DEG:
                    x = geo.rot(z, math.radians(roll)) @ x0
                    pose = geo.transform(np.column_stack([x, np.cross(z, x), z]), centre + d * direction)
                    local = (geo.inverse(pose) @ np.column_stack([corners, np.ones(len(corners))]).T).T[:, :3]
                    if camera.visible(local).all():
                        out.append((pose, d, tilt, az, roll))
    return out


def feasible(arm, targets, geometry, scene):
    """Joint angles for every target that is reachable and free."""
    from roboterarm_planning.pruefung import check_path
    seeds = [np.radians(s) for s in SEEDS_DEG]
    names = [f'arm_j{i}' for i in range(1, 7)]
    # the foot is fixed to the robot and always close to the column
    skip = {('arm_base_link', b.name) for b in scene.obstacles}
    j2 = arm.chain[0][0] + arm.chain[1][0]
    out = []
    for pose, d, tilt, az, roll in targets:
        wrist = (pose @ geo.inverse(arm.camera_nominal))[:3, 3]
        if not WRIST_MIN <= np.linalg.norm(wrist - j2) <= WRIST_MAX:
            continue                    # the wrist cannot get there, no need to try
        q = arm.ik(pose, frame='camera', seeds=seeds)
        if q is None:
            continue
        margin = float(np.min(np.minimum(q - arm.lower, arm.upper - q)))
        if margin < LIMIT_MARGIN:
            continue
        if check_path(geometry, scene, names, [q], skip=skip, margin=CLEARANCE) is not None:
            continue
        if geometry.self_contact(dict(zip(names, q)), SELF_PAIRS) is not None:
            continue
        out.append(Pose(q, pose, d, tilt, az, roll, margin))
    return out


def select(poses, n):
    """n poses that differ as much as possible in view direction, roll and position."""
    if not poses:
        return []
    chosen = [max(poses, key=lambda p: p.margin - 0.01 * p.tilt)]
    while len(chosen) < min(n, len(poses)):
        def spread(p):
            return min(geo.angle_between(p.camera[:3, :3], c.camera[:3, :3])
                       + 200.0 * np.linalg.norm(p.camera[:3, 3] - c.camera[:3, 3]) for c in chosen)
        chosen.append(max((p for p in poses if not any(p is c for c in chosen)),
                          key=lambda p: spread(p) + 20.0 * min(p.margin, 0.3)))
    return chosen


def order(poses, start):
    """Visit the poses one after another, always to the nearest in joint space."""
    left, path, q = list(poses), [], np.asarray(start, float)
    while left:
        k = min(range(len(left)), key=lambda i: np.abs(left[i].q - q).max())
        nxt = left.pop(k)
        path.append(nxt)
        q = nxt.q
    return path
