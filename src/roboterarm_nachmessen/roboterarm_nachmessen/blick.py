"""Where to look from: camera poses towards a reported spot that the arm can reach. No ROS dependency."""
import math

import numpy as np

from roboterarm_planning import szene
from roboterarm_planning.pruefung import check_path

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
# (distance m, degrees below horizontal, side: direction from the spot to the camera, 180 = from the robot)
# Close to the shoulder the camera cannot look from the robot's side: the elbow would have to bend past
# 120 degrees. Steeper views from above and views from the outer side (side above 180) help there.
# Above a kitchen counter the shoulder is hardly higher than the object, and only flat views are left. They come last,
# because the top of the object, which is what gets measured, looks narrower from there.
FIRST_LOOK = [(0.30, 55, 180), (0.28, 70, 180), (0.28, 80, 180), (0.30, 55, 210), (0.28, 70, 210),
              (0.28, 75, 240), (0.30, 55, 150), (0.32, 45, 180), (0.26, 80, 210), (0.30, 60, 260),
              (0.30, 40, 180), (0.30, 40, 210), (0.36, 40, 210), (0.30, 40, 150),
              (0.30, 30, 180), (0.30, 30, 210), (0.36, 30, 180), (0.36, 30, 210)]
SECOND_LOOK = [(0.20, 55, 180), (0.20, 70, 180), (0.20, 80, 180), (0.20, 60, 210), (0.20, 70, 240),
               (0.22, 45, 180), (0.18, 80, 210), (0.22, 60, 260),
               (0.22, 40, 210), (0.22, 40, 150), (0.22, 30, 180), (0.22, 30, 210)]
ROLLS_DEG = (0, 90, -90, 45, -45, 135, -135, 180)
SEEDS_DEG = [(0, 35, 0, 90, 90, -20), (0, 60, 0, 30, 90, 0), (0, 80, 0, 0, 90, 0), (0, 90, 0, -30, 90, 30),
             (-20, 60, 30, 40, 0, 0), (-20, 60, 60, 40, 180, 0), (0, 50, 90, 60, 90, 0), (-40, 70, 0, 20, 150, -30)]
CLEARANCE = 0.02
# distance of the J6 axis from the J2 axis: elbow at most 118 degrees bent (0.256 m, about 1 cm spare),
# at most stretched (0.451 m)
WRIST_MIN, WRIST_MAX = 0.246, 0.452
LIMIT_MARGIN = math.radians(3)


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def unknown_volume(hint, table_z, radius=0.09, height=0.16):
    """Before the first measurement the object is only roughly known: keep clear of a cylinder around the spot."""
    return szene.Cylinder('unbekannt', (hint[0], hint[1], table_z + height / 2), radius, height)


def body_of(m, kind, name='ziel'):
    """The measured object as a collision body for the planning: an upright cylinder around it.

    1 mm above the table and 2 mm lower than measured: hanging on the gripper later, it
    would otherwise touch the table already when lifting starts.
    """
    r = math.hypot(m.width, m.length) / 2 if kind == 'schachtel' else m.width / 2
    return szene.Cylinder(name, (m.center[0], m.center[1], m.table_z + 0.001 + m.height / 2), r + 0.002,
                          m.height - 0.002)


def find_view(world, target, looks, extra=(), start=None, why=None):
    """Joint angles of the first reachable, free camera pose looking at target, and which look it was.

    The turn of the image about the view axis does not matter for measuring, so the inverse
    kinematics leaves it free: five conditions for six joints.
    why: optional dict that counts the reasons for rejected poses.
    """
    seeds = ([start] if start is not None else []) + [np.radians(s) for s in SEEDS_DEG]
    skip = {('arm_base_link', b.name) for b in world.scene.obstacles}
    for distance, down, side in looks:
        cam = world.look_at(target, distance, down, side)
        if not erreichbar(world, cam):
            _count(why, 'nicht erreichbar')
            continue
        q = world.arm.ik_view(cam[:3, 3], cam[:3, 2], seeds=seeds)
        if q is None:
            _count(why, 'nicht erreichbar')
            continue
        if np.min(np.minimum(q - world.arm.lower, world.arm.upper - q)) < LIMIT_MARGIN:
            _count(why, 'an einer Gelenkgrenze')
            continue
        hit = check_path(world.geometry, world.scene, JOINTS, [q], extra=extra, skip=skip, margin=CLEARANCE)
        if hit is not None:
            _count(why, f'{hit[1]} an {hit[2]}')
            continue
        return q, (distance, down, side)
    return None, None


def erreichbar(world, cam):
    """Rough reach check: some turn about the view axis must bring the wrist into range."""
    j2 = world.arm.chain[0][0] + world.arm.chain[1][0]
    seat_inv = np.linalg.inv(world.arm.camera_nominal)
    wrists = [(cam @ _turn(r) @ seat_inv)[:3, 3] for r in ROLLS_DEG]
    return any(WRIST_MIN <= np.linalg.norm(w - j2) <= WRIST_MAX for w in wrists)


def _turn(roll_deg):
    m = np.eye(4)
    m[:3, :3] = rot_z(math.radians(roll_deg))
    return m


def _count(why, reason):
    if why is not None:
        why[reason] = why.get(reason, 0) + 1
