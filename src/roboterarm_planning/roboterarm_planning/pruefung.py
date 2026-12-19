"""Independent collision check of planned paths against the scene. No ROS dependency.

MoveIt checks paths with the simple collision bodies of the URDF. This check
uses the detailed surface of every link (the visual meshes from the CAD) and
the scene boxes, so a mistake in the collision bodies or in MoveIt shows up.
"""
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def _rot(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def _rpy(r, p, y):
    return _rot([0, 0, 1], y) @ _rot([0, 1, 0], p) @ _rot([1, 0, 0], r)


def stl_triangles(path):
    raw = Path(path).read_bytes()
    count = struct.unpack('<I', raw[80:84])[0]
    rec = np.frombuffer(raw, offset=84, count=count, dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return rec['v'].astype(float)


def surface_points(triangles, spacing=0.004, seed=0):
    """Distinct corners plus random points on the triangles, about one per spacing squared."""
    rng = np.random.default_rng(seed)
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    n = int(area.sum() / spacing ** 2) + 1
    k = rng.choice(len(triangles), n, p=area / area.sum())
    u, v = rng.random(n), rng.random(n)
    f = u + v > 1
    u[f], v[f] = 1 - u[f], 1 - v[f]
    inside = a[k] + u[:, None] * (b[k] - a[k]) + v[:, None] * (c[k] - a[k])
    corners = np.unique(np.round(triangles.reshape(-1, 3), 5), axis=0)
    return np.vstack([corners, inside])


class ArmGeometry:
    """Kinematic chain and surface points of every link, read from the expanded URDF."""

    def __init__(self, urdf_xml, mesh_root, prefix='arm_'):
        root = ET.fromstring(urdf_xml)
        self.prefix = prefix
        self.joints = []
        for j in root.findall('joint'):
            o = j.find('origin')
            xyz = np.array([float(v) for v in o.get('xyz', '0 0 0').split()]) if o is not None else np.zeros(3)
            rpy = [float(v) for v in o.get('rpy', '0 0 0').split()] if o is not None else [0, 0, 0]
            axis = j.find('axis')
            self.joints.append(dict(name=j.get('name'), type=j.get('type'), parent=j.find('parent').get('link'),
                                    child=j.find('child').get('link'), xyz=xyz, rot=_rpy(*rpy),
                                    axis=np.array([float(v) for v in axis.get('xyz').split()]) if axis is not None else None))
        self.points = {}
        self.bodies = {}
        for link in root.findall('link'):
            mesh = link.find('visual/geometry/mesh')
            if mesh is not None:
                name = mesh.get('filename').split('/')[-1]
                self.points[link.get('name')] = surface_points(stl_triangles(Path(mesh_root) / name))
            for col in link.findall('collision'):
                o = col.find('origin')
                r = _rpy(*[float(v) for v in o.get('rpy', '0 0 0').split()])
                t = np.array([float(v) for v in o.get('xyz', '0 0 0').split()])
                g = col.find('geometry')
                if g.find('box') is not None:
                    shape = ('box', np.array([float(v) for v in g.find('box').get('size').split()]))
                else:
                    c = g.find('cylinder')
                    shape = ('cylinder', np.array([float(c.get('radius')), float(c.get('length'))]))
                self.bodies.setdefault(link.get('name'), []).append((r, t, shape))

    def poses(self, q):
        """Rotation and origin of every link, q by joint name."""
        out = {self.prefix + 'base_link': (np.eye(3), np.zeros(3))}
        todo = list(self.joints)
        while todo:
            for j in list(todo):
                if j['parent'] not in out:
                    continue
                r, t = out[j['parent']]
                t = t + r @ j['xyz']
                r = r @ j['rot']
                if j['type'] == 'revolute':
                    r = r @ _rot(j['axis'], q[j['name']])
                out[j['child']] = (r, t)
                todo.remove(j)
        return out

    def world_points(self, q):
        poses = self.poses(q)
        return {link: pts @ poses[link][0].T + poses[link][1] for link, pts in self.points.items()}

    def self_contact(self, q, pairs):
        """First (link a, link b) of pairs where the surface of a enters a collision body of b, else None."""
        poses = self.poses(q)
        for a, b in pairs:
            ra, ta = poses[a]
            rb, tb = poses[b]
            pts = (self.points[a] @ ra.T + ta - tb) @ rb          # surface of a in the frame of b
            for r, t, (kind, dim) in self.bodies.get(b, []):
                local = (pts - t) @ r
                if kind == 'box':
                    inside = np.all(np.abs(local) <= dim / 2, axis=1)
                else:
                    inside = (np.hypot(local[:, 0], local[:, 1]) <= dim[0]) & (np.abs(local[:, 2]) <= dim[1] / 2)
                if inside.any():
                    return a, b
        return None


def check_path(geometry, scene, joint_names, positions, extra=(), skip=(), step_deg=1.0, margin=0.0):
    """First pose of a path at which a link surface enters the scene, or None.

    positions: list of joint vectors along the path. Between two of them the
    path is filled in so that no joint moves more than step_deg.
    extra: further bodies (test objects). skip: (link, body name) pairs that may touch.
    margin: required distance to every body, m.
    Returns (index, link, body name, joint vector) for the first hit.
    """
    bodies = list(scene.obstacles) + list(extra)
    positions = np.asarray(positions, float)
    dense = [positions[0]]
    for a, b in zip(positions[:-1], positions[1:]):
        n = max(1, int(math.ceil(np.degrees(np.abs(b - a)).max() / step_deg)))
        dense += [a + (b - a) * (i / n) for i in range(1, n + 1)]
    boxes = [(body, *(_bounds(body)[0] - margin, _bounds(body)[1] + margin)) for body in bodies]
    for index, q in enumerate(dense):
        world = geometry.world_points(dict(zip(joint_names, q)))
        for link, pts in world.items():
            lo, hi = pts.min(0), pts.max(0)
            for body, blo, bhi in boxes:
                if (link, body.name) in skip or np.any(hi < blo) or np.any(lo > bhi):
                    continue
                near = pts[np.all((pts >= blo) & (pts <= bhi), axis=1)]
                if len(near) and body.contains(near, margin).any():
                    return index, link, body.name, q
    return None


def _bounds(body):
    """Axis-aligned bounds of a scene body."""
    c = np.array(body.center, float)
    if hasattr(body, 'size'):
        half = np.array(body.size, float) / 2
    else:
        half = np.array([body.radius, body.radius, body.height / 2])
    return c - half, c + half
