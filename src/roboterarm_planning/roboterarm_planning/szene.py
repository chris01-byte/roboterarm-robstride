"""Test scene for planning, in the frame arm_base_link. No ROS dependency.

The arm frame: x forward, y left, z up, origin on the J1 axis. For the right
arm the robot centre lies at +y. Heights in the scene file are above the floor.
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Box:
    name: str
    center: tuple
    size: tuple

    def contains(self, points, margin=0.0):
        p = np.atleast_2d(points) - np.array(self.center)
        return np.all(np.abs(p) <= np.array(self.size) / 2 + margin, axis=1)


@dataclass(frozen=True)
class Cylinder:
    """Upright cylinder."""
    name: str
    center: tuple
    radius: float
    height: float

    def contains(self, points, margin=0.0):
        p = np.atleast_2d(points) - np.array(self.center)
        return (np.hypot(p[:, 0], p[:, 1]) <= self.radius + margin) & (np.abs(p[:, 2]) <= self.height / 2 + margin)


@dataclass(frozen=True)
class Scene:
    floor_z: float          # floor height in the arm frame
    table_top_z: float
    table_front_x: float
    obstacles: tuple
    objects: dict           # name -> shape description from the file

    def contains(self, points, margin=0.0):
        hit = np.zeros(len(np.atleast_2d(points)), bool)
        for body in self.obstacles:
            hit |= body.contains(points, margin)
        return hit

    def place(self, kind, name, x, y):
        """A test object standing on the table at x, y."""
        spec = self.objects[kind]
        z = self.table_top_z + spec['hoehe'] / 2
        if spec['form'] == 'zylinder':
            return Cylinder(name, (x, y, z), spec['durchmesser'] / 2, spec['hoehe'])
        return Box(name, (x, y, z), (spec['tiefe'], spec['breite'], spec['hoehe']))


def default_path():
    local = Path(__file__).resolve().parents[1] / 'config' / 'pruefszene.yaml'
    if local.exists():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('roboterarm_planning')) / 'config' / 'pruefszene.yaml'


def load(path=None, hub=None):
    raw = yaml.safe_load(Path(path or default_path()).read_text(encoding='utf-8'))
    base = raw['fuss_ueber_boden'] - (raw['hub'] if hub is None else hub)
    centre = raw['schulter_zur_mitte']
    obstacles = []
    for part in raw['rumpf']:
        height = part['bis'] - part['von']
        obstacles.append(Box('rumpf_' + part['name'],
                             (0.0, centre, (part['von'] + part['bis']) / 2 - base),
                             (2 * part['halbe_tiefe'], 2 * part['halbe_breite'], height)))
    for part in raw.get('anbauten', []):
        # vorn: vor der Robotermitte; seitlich: nach links positiv, die Robotermitte liegt bei y = centre
        size = (part['vorn_bis'] - part['vorn_von'], part['seitlich_bis'] - part['seitlich_von'], part['bis'] - part['von'])
        obstacles.append(Box('anbau_' + part['name'],
                             ((part['vorn_von'] + part['vorn_bis']) / 2,
                              centre + (part['seitlich_von'] + part['seitlich_bis']) / 2,
                              (part['von'] + part['bis']) / 2 - base), size))
    t = raw['tisch']
    top = t['hoehe'] - base
    width = t['bis_innen'] + t['bis_aussen']
    obstacles.append(Box('tisch', (t['vorderkante'] + t['tiefe'] / 2, (t['bis_innen'] - t['bis_aussen']) / 2,
                                   top - t['dicke'] / 2), (t['tiefe'], width, t['dicke'])))
    obstacles.append(Box('boden', (0.0, 0.0, -base - 0.005), (3.0, 3.0, 0.01)))
    return Scene(-base, top, t['vorderkante'], tuple(obstacles), raw['gegenstaende'])
