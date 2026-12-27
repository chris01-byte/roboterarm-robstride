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

from . import greifer_offen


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


def duenner(points, spacing):
    """Only one of the points in every cube of this size, m."""
    _, first = np.unique(np.floor(points / spacing).astype(int), axis=0, return_index=True)
    return points[first]


def held_surface(body, below, spacing=0.005, pitch=0.0):
    """Surface points of an object that stood upright when it was grasped, in the frame arm_grasp_point.

    body: szene.Cylinder or szene.Box of the object, only its size counts. below: height of the
    grasp point above the bottom of the object. The object stands along x of the grasp point, the
    camera side, which points up when the gripper is level. A box shows its width (size[1]) to the
    jaws and its depth (size[0]) along the approach, as when it is grasped from the front.
    pitch: how far the gripper pointed down when it grasped, rad (Grasp.pitch_deg).
    """
    c, s = math.cos(pitch), math.sin(pitch)
    return _upright_surface(body, below, spacing) @ np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def _upright_surface(body, below, spacing):
    if hasattr(body, 'radius'):
        r, h = body.radius, body.height
        ring = np.arange(0.0, 2 * math.pi, spacing / r)
        heights = np.linspace(-below, h - below, int(math.ceil(h / spacing)) + 1)
        side = [[s, r * math.cos(t), r * math.sin(t)] for t in ring for s in heights]
        caps = [[s, q * math.cos(t), q * math.sin(t)]
                for q in np.arange(0.0, r, spacing) for t in ring for s in (-below, h - below)]
        return np.array(side + caps)
    depth, width, h = body.size
    lo, hi = np.array([-below, -width / 2, -depth / 2]), np.array([h - below, width / 2, depth / 2])
    axes = [np.linspace(lo[i], hi[i], int(math.ceil((hi[i] - lo[i]) / spacing)) + 1) for i in range(3)]
    points = []
    for i in range(3):
        j, k = [n for n in range(3) if n != i]
        for v in (lo[i], hi[i]):
            for a in axes[j]:
                for b in axes[k]:
                    p = [0.0, 0.0, 0.0]
                    p[i], p[j], p[k] = v, a, b
                    points.append(p)
    return np.array(points)


class ArmGeometry:
    """Kinematic chain and surface points of every link, read from the expanded URDF.

    The gripper counts twice, half open as in the CAD file and fully open (greifer_offen.py): Open it is 43 mm wider, half
    open it reaches 10 mm further ahead. So the check holds for whatever the jaws are doing.
    """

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
                triangles = stl_triangles(Path(mesh_root) / mesh.get('filename').split('/')[-1])
                points = surface_points(triangles)
                if link.get('name') == prefix + 'link6':
                    points = np.vstack([points, surface_points(greifer_offen.offen(triangles))])
                self.points[link.get('name')] = points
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


def check_path(geometry, scene, joint_names, positions, extra=(), skip=(), step_deg=1.0, margin=0.0,
               attached=()):
    """First pose of a path at which a link surface enters the scene, or None.

    positions: list of joint vectors along the path. Between two of them the
    path is filled in so that no joint moves more than step_deg.
    extra: further bodies (test objects). skip: (link, body name) pairs that may touch.
    margin: required distance to every body, m.
    attached: bodies the arm carries, as (link, name, points in the frame of link), for example
    a held object at arm_grasp_point (see held_surface). They are checked against the scene
    like a link; skip pairs and the result use their name.
    Returns (index, link, body name, joint vector) for the first hit.
    """
    bodies = list(scene.obstacles) + list(extra)
    boxes = [(body, *(_bounds(body)[0] - margin, _bounds(body)[1] + margin)) for body in bodies]
    for index, q in enumerate(fill_in(positions, step_deg)):
        for link, pts in _surfaces(geometry, joint_names, q, attached).items():
            lo, hi = pts.min(0), pts.max(0)
            for body, blo, bhi in boxes:
                if (link, body.name) in skip or np.any(hi < blo) or np.any(lo > bhi):
                    continue
                near = pts[np.all((pts >= blo) & (pts <= bhi), axis=1)]
                if len(near) and body.contains(near, margin).any():
                    return index, link, body.name, q
    return None


def fill_in(positions, step_deg):
    """The path filled in so that no joint moves more than step_deg from one pose to the next."""
    positions = np.asarray(positions, float)
    out = [positions[0]]
    for a, b in zip(positions[:-1], positions[1:]):
        n = max(1, int(math.ceil(np.degrees(np.abs(b - a)).max() / step_deg)))
        out += [a + (b - a) * (i / n) for i in range(1, n + 1)]
    return out


def _surfaces(geometry, joint_names, q, attached):
    """Surface points of every link and of what the arm carries, by name."""
    joints = dict(zip(joint_names, q))
    world = geometry.world_points(joints)
    if attached:
        poses = geometry.poses(joints)
        for link, name, pts in attached:
            r, t = poses[link]
            world[name] = np.asarray(pts, float) @ r.T + t
    return world


def clearances(geometry, scene, joint_names, q, up_to, extra=(), skip=(), attached=()):
    """Distance of every link to every body that is nearer than up_to: {(link, body name): m}, 0 inside."""
    out = {}
    bodies = [(body, *_bounds(body)) for body in list(scene.obstacles) + list(extra)]
    for link, pts in _surfaces(geometry, joint_names, q, attached).items():
        low, high = pts.min(0), pts.max(0)          # once per link: a body model has 40 boxes
        for body, lo, hi in bodies:
            if (link, body.name) in skip or np.any(high < lo - up_to) or np.any(low > hi + up_to):
                continue
            near = pts[np.all((pts >= lo - up_to) & (pts <= hi + up_to), axis=1)]
            if len(near):
                distance = float(_distance(near, body).min())
                if distance < up_to:
                    out[link, body.name] = distance
    return out


def too_near(geometry, scene, joint_names, positions, margin, extra=(), skip=(), attached=(), step_deg=2.0):
    """Where a path comes nearer than margin to a body: (link, body name, distance in m) of the nearest spot, or None.

    The arm sags under its weight, so a planned path needs more than no contact. Where the first or the last pose is
    nearer by itself, that distance counts for the whole path instead of margin.
    """
    return nearest(along(geometry, scene, joint_names, positions, margin, extra, skip, attached, step_deg), margin)


def along(geometry, scene, joint_names, positions, margin, extra=(), skip=(), attached=(), step_deg=2.0):
    """What a path comes nearer to than margin, for every pose of it: [(number of the last waypoint, pose, clearances there)].

    Between two waypoints it is filled in as in check_path.
    """
    dense = [(0, positions[0])]
    for i in range(1, len(positions)):
        dense += [(i - 1, q) for q in fill_in(positions[i - 1:i + 1], step_deg)[1:-1]] + [(i, positions[i])]
    return [(i, q, clearances(geometry, scene, joint_names, q, margin, extra, skip, attached)) for i, q in dense]


def nearest(spots, margin):
    """Of along(): (link, body name, distance in m) as in too_near, or None."""
    first, last, worst = spots[0][2], spots[-1][2], None
    for *_, near in spots[1:-1]:
        for pair, distance in near.items():
            if distance < min(first.get(pair, margin), last.get(pair, margin)) - 1e-3:
                if worst is None or distance < worst[2]:
                    worst = (*pair, distance)
    return worst


def _distance(points, body):
    """Distance of points from the surface of a scene body, m, 0 inside."""
    if hasattr(body, 'distance'):                                       # a whole map (karte.Karte) knows it by itself
        return body.distance(points)
    if hasattr(body, 'size'):
        return np.linalg.norm(np.maximum(np.abs(body.local(points)) - np.array(body.size, float) / 2, 0.0), axis=1)
    p = np.abs(points - np.array(body.center, float))
    return np.hypot(np.maximum(np.hypot(p[:, 0], p[:, 1]) - body.radius, 0.0), np.maximum(p[:, 2] - body.height / 2, 0.0))


def _bounds(body):
    """Axis-aligned bounds of a scene body."""
    if hasattr(body, 'bounds'):
        return body.bounds()
    c = np.array(body.center, float)
    if hasattr(body, 'size'):
        cos, sin = abs(math.cos(body.yaw)), abs(math.sin(body.yaw))
        half = np.array([[cos, sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]]) @ np.array(body.size, float) / 2
    else:
        half = np.array([body.radius, body.radius, body.height / 2])
    return c - half, c + half
