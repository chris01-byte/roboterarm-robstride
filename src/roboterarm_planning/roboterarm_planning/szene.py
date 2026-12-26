"""Test scene for planning, in the frame arm_base_link. No ROS dependency.

The arm frame: x forward, y left, z up, origin on the J1 axis. For the right
arm the robot centre lies at +y. Heights in the scene file are above the floor.

The robot body comes from a body model in format 1 (contracts/koerpermodell.md):
the file given to load(), else the one in ROBOTERARM_KOERPER, else the example
named in the scene file. Table, floor and test objects belong to the scene.
Another table than the one in the file: load(tisch=...) or ROBOTERARM_TISCH.
"""
import math
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

from . import koerper as koerpermodell

KOERPER_ENV = 'ROBOTERARM_KOERPER'
TISCH_ENV = 'ROBOTERARM_TISCH'      # „0.28 0.72“: Kante so weit vor der J1-Achse und Oberkante so hoch über dem Boden, m


@dataclass(frozen=True)
class Box:
    """size in its own frame, yaw turns it about the vertical axis, rad."""
    name: str
    center: tuple
    size: tuple
    yaw: float = 0.0

    def local(self, points):
        """Points seen from the centre, along the axes of the box."""
        p = np.atleast_2d(points) - np.array(self.center)
        if self.yaw:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            p = p @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return p

    def contains(self, points, margin=0.0):
        return np.all(np.abs(self.local(points)) <= np.array(self.size) / 2 + margin, axis=1)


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


def grown(body, by):
    """The same body, larger by this much on every side, under its own name luft_<name>."""
    name = f'luft_{body.name}'
    if hasattr(body, 'dicker'):                         # a map (karte.Karte)
        out = body.dicker(by)
        out.name = name
        return out
    if isinstance(body, Box):
        return Box(name, body.center, tuple(s + 2 * by for s in body.size), body.yaw)
    return Cylinder(name, body.center, body.radius + by, body.height + 2 * by)


@dataclass(frozen=True)
class Scene:
    floor_z: float          # floor height in the arm frame
    table_top_z: float
    table_front_x: float
    obstacles: tuple
    objects: dict           # name -> shape description from the file
    foot: tuple = (0.0, 0.0, 0.0)       # the J1 foot in the robot frame, lift included
    mirrored: bool = False              # the arm is the mirror image: its y points the other way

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


def model_path(scene_path, raw, koerper=None):
    """The body model to use: given, else ROBOTERARM_KOERPER, else the one the scene file names."""
    return Path(koerper or os.environ.get(KOERPER_ENV) or Path(scene_path).parent / raw['koerpermodell'])


def load(path=None, hub=None, koerper=None, arm=None, tisch=None):
    """The scene in the frame of the planning arm. hub: how far the lift is lowered, m.
    koerper: path of a body model. arm: which arm of the body model plans.
    tisch: (distance of its edge from the J1 axis, height of its top above the floor), m, else ROBOTERARM_TISCH."""
    scene_path = Path(path or default_path())
    raw = yaml.safe_load(scene_path.read_text(encoding='utf-8'))
    model = koerpermodell.load(model_path(scene_path, raw, koerper))
    arm = arm or raw.get('arm', 'rechts')
    hub = raw.get('hub', 0.0) if hub is None else hub
    obstacles = [Box(name, center, size) for name, center, size in model.hindernisse(arm, hub)]
    base = float(model.fuss(arm, hub)[2])           # J1 foot above the floor
    t, anders = dict(raw['tisch']), tisch or os.environ.get(TISCH_ENV, '').split()
    if anders:
        t['vorderkante'], t['hoehe'] = map(float, anders)
    top = t['hoehe'] - base
    width = t['bis_innen'] + t['bis_aussen']
    obstacles.append(Box('tisch', (t['vorderkante'] + t['tiefe'] / 2, (t['bis_innen'] - t['bis_aussen']) / 2,
                                   top - t['dicke'] / 2), (t['tiefe'], width, t['dicke'])))
    obstacles.append(Box('boden', (0.0, 0.0, -base - 0.005), (3.0, 3.0, 0.01)))
    return Scene(-base, top, t['vorderkante'], tuple(obstacles), raw['gegenstaende'],
                 tuple(float(v) for v in model.fuss(arm, hub)), model.arm(arm).gespiegelt)
