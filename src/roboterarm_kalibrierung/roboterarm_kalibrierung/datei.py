"""Calibration file and pose list. No ROS dependency.

The calibration file belongs to one robot and stays on it. Writing a new
one keeps the previous file next to it as a fallback.
"""
import datetime
import math
from pathlib import Path

import numpy as np
import yaml

from . import geo
from .modell import JOINTS

DEFAULT = Path.home() / '.ros' / 'roboterarm' / 'kalibrierung.yaml'


def quaternion(r):
    """x, y, z, w"""
    w = math.sqrt(max(0.0, 1 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + r[0, 0] - r[1, 1] - r[2, 2])) / 2, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] + r[1, 1] - r[2, 2])) / 2, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - r[0, 0] - r[1, 1] + r[2, 2])) / 2, r[1, 0] - r[0, 1])
    q = np.array([x, y, z, w])
    return (q / np.linalg.norm(q)).tolist()


def matrix(quat_xyzw):
    x, y, z, w = quat_xyzw
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_entry(m):
    return {'xyz': [round(float(v), 6) for v in m[:3, 3]], 'quaternion_xyzw': [round(v, 8) for v in quaternion(m[:3, :3])]}


def pose_from_entry(e):
    return geo.transform(matrix(e['quaternion_xyzw']), e['xyz'])


def write(result, n_views, path=None, note=''):
    """Write the calibration; an existing file is kept as <name>.<time>.alt.yaml. Returns (path, backup)."""
    path = Path(path or DEFAULT)
    path.parent.mkdir(parents=True, exist_ok=True)
    backup = None
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    if path.exists():
        backup = path.with_name(f'{path.stem}.{stamp}.alt{path.suffix}')
        path.rename(backup)
    data = {
        'erzeugt': datetime.datetime.now().isoformat(timespec='seconds'),
        'hinweis': note,
        'lagen': n_views,
        'restfehler_px': round(result.rms_px, 3),
        'nullpunkte_deg': {n: round(math.degrees(v), 4) for n, v in zip(JOINTS, result.offsets)},
        'nullpunkte_bedeutung': 'wahrer Winkel = gemeldeter Winkel + Wert. J1 und J6 kommen aus B1, nicht aus dieser Rechnung.',
        'kamera_in_arm_link6': dict(pose_entry(result.seat), rahmen='optisch: z Blickrichtung, x rechts, y unten'),
        'brett_in_arm_base_link': pose_entry(result.board),
        'streuung': {k: [round(float(v), 4) for v in vals] for k, vals in result.std.items()},
    }
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding='utf-8')
    return path, backup


def read(path=None):
    data = yaml.safe_load(Path(path or DEFAULT).read_text(encoding='utf-8'))
    offsets = np.radians([data['nullpunkte_deg'][n] for n in JOINTS])
    return data, offsets, pose_from_entry(data['kamera_in_arm_link6']), pose_from_entry(data['brett_in_arm_base_link'])


def write_poses(poses, path, info):
    data = dict(info, lagen=[{'gelenke_deg': [round(math.degrees(v), 3) for v in p.q], 'abstand_m': p.distance,
                              'neigung_deg': p.tilt, 'seite_deg': p.azimuth, 'drehung_deg': p.roll} for p in poses])
    Path(path).write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding='utf-8')


def read_poses(path):
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    return data, [np.radians(p['gelenke_deg']) for p in data['lagen']]
