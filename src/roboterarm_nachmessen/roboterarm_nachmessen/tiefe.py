"""Synthetic depth images of the Gemini 305. No ROS dependency.

The scene is made of simple bodies (boxes, upright cylinders, open cups)
that are ray cast exactly, plus the gripper's own mesh, rasterised, because
the fingers show up at the lower edge of the image. Then noise that grows
with the square of the distance, an optional scale error, and missing
values at depth edges, as stereo cameras have them.
"""
import math
from dataclasses import dataclass

import numpy as np

BIG = 1e9


@dataclass(frozen=True)
class DepthCamera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    min_range: float
    max_range: float
    noise_02: float
    scale: float
    edge_dropout: float

    def rays(self):
        """Ray direction of every pixel in the optical frame, z = 1."""
        u, v = np.meshgrid(np.arange(self.width, dtype=float), np.arange(self.height, dtype=float))
        return np.stack([(u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u)], axis=-1)

    def points(self, depth, stride=1):
        """Points (optical frame) of all pixels with a value."""
        d = depth[::stride, ::stride]
        rays = self.rays()[::stride, ::stride]
        valid = d > 0
        return rays[valid] * d[valid][:, None]


def from_config(cfg):
    t = cfg['tiefe']
    return DepthCamera(t['breite'], t['hoehe'], t['fx'], t['fy'], t['cx'], t['cy'], t['min'], t['max'],
                       t['rauschen_02m'], t['massstab'], t['kanten_ausfall'])


# ---- bodies ------------------------------------------------------------------------------

@dataclass(frozen=True)
class Box:
    """Box with a yaw about the vertical axis. size = (x, y, z) in its own frame."""
    name: str
    center: tuple
    size: tuple
    yaw: float = 0.0


@dataclass(frozen=True)
class Cylinder:
    """Upright closed cylinder standing at base z."""
    name: str
    x: float
    y: float
    base: float
    radius: float
    height: float


@dataclass(frozen=True)
class Cup:
    """Upright open cup: outer wall, rim, inner wall, inner bottom."""
    name: str
    x: float
    y: float
    base: float
    radius: float
    height: float
    wall: float
    bottom: float


@dataclass(frozen=True)
class Bottle:
    """Upright closed bottle: the body up to body m, above it 5 cm of shoulder, then the neck with its cap."""
    name: str
    x: float
    y: float
    base: float
    radius: float
    height: float
    body: float
    neck: float                     # radius
    SHOULDER = 0.05, 10             # m, and so many steps

    def parts(self):
        """The same as upright cylinders."""
        high, steps = self.SHOULDER
        out = [Cylinder(self.name, self.x, self.y, self.base, self.radius, self.body)]
        for i in range(steps):
            r = self.neck + (self.radius - self.neck) * math.cos((i + 1) / steps * math.pi / 2)
            out.append(Cylinder(self.name, self.x, self.y, self.base + self.body + high * i / steps, r, high / steps))
        low = self.body + high
        return out + [Cylinder(self.name, self.x, self.y, self.base + low, self.neck, self.height - low)]


def make_object(kind, spec, name, x, y, table_z, yaw=0.0):
    if spec['form'] == 'zylinder':
        return Cylinder(name, x, y, table_z, spec['durchmesser'] / 2, spec['hoehe'])
    if spec['form'] == 'becher':
        return Cup(name, x, y, table_z, spec['durchmesser'] / 2, spec['hoehe'], spec['wand'], spec['boden'])
    return Box(name, (x, y, table_z + spec['hoehe'] / 2), (spec['tiefe'], spec['breite'], spec['hoehe']), yaw)


def _box_hits(o, d, box):
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    r = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])          # world to box
    lo = r @ (o - np.array(box.center))
    dd = d @ r.T
    half = np.array(box.size) / 2
    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (-half - lo) / dd
        t2 = (half - lo) / dd
    tmin = np.nanmax(np.minimum(t1, t2), axis=-1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
    hit = (tmax >= tmin) & (tmax > 0)
    t = np.where(tmin > 0, tmin, tmax)
    return np.where(hit, t, BIG)


def _cylinder_side(o, d, x, y, radius, zlo, zhi, inner=False):
    ox, oy = o[0] - x, o[1] - y
    a = d[..., 0] ** 2 + d[..., 1] ** 2
    b = 2 * (ox * d[..., 0] + oy * d[..., 1])
    c = ox ** 2 + oy ** 2 - radius ** 2
    disc = b * b - 4 * a * c
    ok = (disc >= 0) & (a > 1e-12)
    sq = np.sqrt(np.where(ok, disc, 0))
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (-b + sq) / (2 * a) if inner else (-b - sq) / (2 * a)
    z = o[2] + t * d[..., 2]
    ok &= (t > 0) & (z >= zlo) & (z <= zhi)
    return np.where(ok, t, BIG)


def _disc(o, d, x, y, z0, r_out, r_in=0.0):
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (z0 - o[2]) / d[..., 2]
    px = o[0] + t * d[..., 0] - x
    py = o[1] + t * d[..., 1] - y
    rho2 = px ** 2 + py ** 2
    ok = (t > 0) & (rho2 <= r_out ** 2) & (rho2 >= r_in ** 2)
    return np.where(ok, t, BIG)


def hits(o, d, body):
    if isinstance(body, Box):
        return _box_hits(o, d, body)
    if isinstance(body, Bottle):
        return np.minimum.reduce([hits(o, d, part) for part in body.parts()])
    if isinstance(body, Cylinder):
        top = body.base + body.height
        return np.minimum(_cylinder_side(o, d, body.x, body.y, body.radius, body.base, top),
                          _disc(o, d, body.x, body.y, top, body.radius))
    top = body.base + body.height
    r_in = body.radius - body.wall
    return np.minimum.reduce([
        _cylinder_side(o, d, body.x, body.y, body.radius, body.base, top),
        _disc(o, d, body.x, body.y, top, body.radius, r_in),
        _cylinder_side(o, d, body.x, body.y, r_in, body.base + body.bottom, top, inner=True),
        _disc(o, d, body.x, body.y, body.base + body.bottom, r_in),
    ])


# ---- rendering ---------------------------------------------------------------------------

def rasterise(cam, camera_pose, triangles_world):
    """Depth (along the optical axis) of a triangle mesh, z-buffered. BIG where nothing."""
    inv = np.linalg.inv(camera_pose)
    tri = triangles_world @ inv[:3, :3].T + inv[:3, 3]          # optical frame
    z = tri[..., 2]
    keep = np.all(z > 0.01, axis=1)
    tri, z = tri[keep], z[keep]
    u = cam.fx * tri[..., 0] / z + cam.cx
    v = cam.fy * tri[..., 1] / z + cam.cy
    zbuf = np.full((cam.height, cam.width), BIG)
    inside = ~((u.max(1) < 0) | (u.min(1) >= cam.width) | (v.max(1) < 0) | (v.min(1) >= cam.height))
    for k in np.where(inside)[0]:
        x0, x1 = int(max(0, math.floor(u[k].min()))), int(min(cam.width - 1, math.ceil(u[k].max())))
        y0, y1 = int(max(0, math.floor(v[k].min()))), int(min(cam.height - 1, math.ceil(v[k].max())))
        if x1 < x0 or y1 < y0:
            continue
        px, py = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
        (ax, bx, cx), (ay, by, cy) = u[k], v[k]
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        w1 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / den
        w2 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / den
        w3 = 1 - w1 - w2
        m = (w1 >= 0) & (w2 >= 0) & (w3 >= 0)
        if not m.any():
            continue
        inv_z = w1 / z[k, 0] + w2 / z[k, 1] + w3 / z[k, 2]           # perspective correct
        depth = 1.0 / inv_z
        sub = zbuf[y0:y1 + 1, x0:x1 + 1]
        np.minimum(sub, np.where(m, depth, BIG), out=sub)
    return zbuf


def gripper_layer(cam, seat, link6_triangles):
    """Depth of the gripper alone. Gripper and camera sit on the same link, so this never changes."""
    return rasterise(cam, seat, link6_triangles)


def render(cam, camera_pose, bodies, gripper_triangles=None, rng=None, noise=True, gripper=None):
    """Depth image in metres, 0 = no value. gripper: a precomputed gripper_layer instead of triangles."""
    rng = rng or np.random.default_rng()
    rays_opt = cam.rays()
    d = rays_opt @ camera_pose[:3, :3].T                             # world direction, scaled so that z_opt = 1
    o = camera_pose[:3, 3]
    t = np.full(d.shape[:2], BIG)
    for body in bodies:
        t = np.minimum(t, hits(o, d, body))
    depth = t                                                        # with z_opt = 1 the ray parameter is the depth
    if gripper is not None:
        depth = np.minimum(depth, gripper)
    elif gripper_triangles is not None:
        depth = np.minimum(depth, rasterise(cam, camera_pose, gripper_triangles))
    depth = np.where(depth >= BIG / 2, 0.0, depth)
    if noise:
        valid, clean = depth > 0, depth
        sigma = cam.noise_02 * (depth / 0.2) ** 2
        depth = np.where(valid, depth * (1 + cam.scale) + rng.normal(0, 1, depth.shape) * sigma, 0.0)
        if cam.edge_dropout > 0:
            # An edge is a jump of the scene, not of the noise: Beyond 0.45 m two neighbours differ by 1 cm from noise alone.
            # A flat view over the table top steps by 1 cm per pixel, too, from 0.8 m on.
            jump, step = np.zeros_like(depth, dtype=bool), np.maximum(0.01, 0.03 * clean)
            dz_x = np.abs(np.diff(clean, axis=1)) > step[:, 1:]
            dz_y = np.abs(np.diff(clean, axis=0)) > step[1:, :]
            jump[:, 1:] |= dz_x
            jump[:, :-1] |= dz_x
            jump[1:, :] |= dz_y
            jump[:-1, :] |= dz_y
            depth = np.where(jump & (rng.random(depth.shape) < cam.edge_dropout), 0.0, depth)
    depth = np.where((depth < cam.min_range) | (depth > cam.max_range), 0.0, depth)
    return depth
