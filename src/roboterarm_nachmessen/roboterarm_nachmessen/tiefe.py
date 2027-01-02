"""Synthetic depth images of the Gemini 305. No ROS dependency.

The scene is made of simple bodies (boxes, upright cylinders, open cups)
that are ray cast exactly, plus the gripper's own mesh, rasterised, because
the fingers show up at the lower edge of the image. Then noise that grows
with the square of the distance, an optional scale error, and missing
values at depth edges, as stereo cameras have them.

Two more things the real camera does, measured on a tripod on 2026-12-31:
Its noise hangs together over several pixels (grain), and everything in
front of something else is a few pixels too wide in the image (smear).
trim() cuts that rim off again, for artificial and real images alike.
"""
import math
from dataclasses import dataclass, replace

import numpy as np
from scipy import ndimage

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
    smear: float = 0.0              # pixels of an image 640 wide: so far does something in front reach beyond its true edge
    grain: float = 0.0              # the same: over so many neighbours the noise hangs together
    baseline: float = 0.018         # m between the two eyes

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
                       t['rauschen_02m'], t['massstab'], t['kanten_ausfall'], t.get('saum', 0.0), t.get('korn', 0.0), t.get('augenabstand', 0.018))


def ideal(cam):
    """The same camera without smeared edges and grain, as it was assumed until 2026-12-31. For tests of the geometry alone."""
    return replace(cam, smear=0.0, grain=0.0, noise_02=0.001)


STEADY = 0.2                    # share of the noise (as variance) that is the same in all images from one place


def averaged(cam, images):
    """The camera for the middle of so many images. It gets quieter only down to what stays the same in all of them."""
    return replace(cam, noise_02=cam.noise_02 * math.sqrt(STEADY + (1.0 - STEADY) / images))


# ---- the rim around everything that stands in front of something else ----------------------

STEP = 0.3, 0.02                # an edge is a step of so many pixels of disparity (in an image 640 wide) and this share of the disparity more
SMEARED, LEFT = (0.6, 1.0), 1    # share of cam.smear by which an edge grew, and pixels more on the left, where only one eye sees what is behind


def _patch(radius):
    n = int(math.ceil(radius))
    y, x = np.mgrid[-n:n + 1, -n:n + 1]
    return x * x + y * y <= radius * radius + 0.5


def trim(cam, depth, rim, camera_pose=None):
    """Depth image with the rim marked: negative wherever something further away, by a STEP, begins within rim pixels (of an image 640 wide).

    A stereo camera compares small patches, and at an edge the nearer side wins. Seen from 0.45 m a can of 53 mm looked 66 mm wide,
    with a veil from its sides back to the table. Negative means: What is there, nobody knows, it counts as no value. But up to that
    distance there is nothing in the way, and the map (karte.py) needs that. Without it, the rim of a cup hid the free space above it
    from every side (2026-12-31).

    camera_pose: optical frame in a frame with z up. Then what lies behind also has to be lower by as much. Close and flat above a level
    surface its distance alone changes by more than a STEP within the rim. The whole table counted as rim, and of the top of a box seen
    from 23 cm the far 12 mm were missing (2027-01-02).
    """
    if rim <= 0:
        return depth
    seen, scale = depth > 0, cam.width / 640
    disparity = np.full(depth.shape, 1e3)
    disparity[seen] = cam.fx * cam.baseline / depth[seen]
    step, around = STEP[0] * scale + STEP[1] * disparity, _patch(rim * scale)
    edge = seen & (disparity - ndimage.minimum_filter(disparity, footprint=around, mode='nearest') >= step)
    if camera_pose is not None:
        falls = -cam.rays() @ camera_pose[2, :3]                    # how far the ray of a pixel goes down for each metre of depth
        down = falls > 0.02                                         # along a level ray nothing can be said
        # A level surface has the same value everywhere here: the disparity of each point as if its ray went straight down.
        level = np.where(down, disparity / np.where(down, falls, 1.0), 1e6)
        edge &= ~down | (falls * (level - ndimage.minimum_filter(level, footprint=around, mode='nearest')) >= step)
    return np.where(edge, -depth, depth)


def _smeared(cam, depth, rng):
    """What the camera makes of true depths: the nearer side grows and runs into what is behind it."""
    disparity = np.where(depth > 0, cam.fx * cam.baseline / np.maximum(depth, 1e-6), 0.0)
    scale = cam.width / 640
    patch, shift = _patch(cam.smear * scale * rng.uniform(*SMEARED)), (0, -round(LEFT * scale))
    before = ndimage.maximum_filter(disparity, footprint=patch, origin=shift)
    near_edge = ndimage.maximum_filter(_jumps(disparity), footprint=patch, origin=shift)        # a leaning plane stays where it is
    edge = near_edge & (before - disparity > STEP[0] * scale + STEP[1] * before)
    wide = np.where(edge, before, disparity)
    known = ndimage.gaussian_filter((wide > 0).astype(float), 0.2 * cam.smear * scale)
    soft = ndimage.gaussian_filter(wide, 0.2 * cam.smear * scale) / np.maximum(known, 1e-6)
    return np.where(wide > 0, cam.fx * cam.baseline / np.maximum(soft, 1e-6), 0.0)


def _jumps(disparity):
    """Pixels of a perfect image where a surface ends: The next one is further off than the slope on both sides explains."""
    out = np.zeros(disparity.shape, bool)
    for axis in (0, 1):
        step = np.diff(disparity, axis=axis)
        size = np.abs(np.moveaxis(step, axis, 0))
        beside = np.zeros_like(size)
        beside[1:-1] = np.minimum(size[:-2], size[2:])
        jump = np.moveaxis(size > 0.2 + 3.0 * beside, 0, axis)
        here, there = [slice(None)] * 2, [slice(None)] * 2
        here[axis], there[axis] = slice(None, -1), slice(1, None)
        out[tuple(here)] |= jump
        out[tuple(there)] |= jump
    return out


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


def box_hits(o, d, box):
    """How many times the ray d each ray from o needs to the box, BIG where it misses it."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    r = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]])          # world to box
    lo = r @ (o - np.array(box.center))
    tmin, tmax = -np.inf, np.inf
    for k, half in enumerate(np.array(box.size) / 2):           # one axis after the other: three times as fast as all in one array
        step = d @ r[k]
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (-half - lo[k]) / step, (half - lo[k]) / step
        tmin, tmax = np.fmax(tmin, np.minimum(t1, t2)), np.fmin(tmax, np.maximum(t1, t2))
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
        return box_hits(o, d, body)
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


def flicker(cam, rng):
    """Noise of variance 1 for every pixel. With cam.grain neighbours deviate together."""
    out = rng.normal(0, 1, (cam.height, cam.width))
    if cam.grain > 0:
        grain = cam.grain * cam.width / 640
        out = ndimage.gaussian_filter(out, grain) * 2.0 * math.sqrt(math.pi) * grain
    return out


def render(cam, camera_pose, bodies, gripper_triangles=None, rng=None, noise=True, gripper=None, steady=None):
    """Depth image in metres, 0 = no value. gripper: a precomputed gripper_layer instead of triangles.

    steady: flicker() that stays the same as long as the camera does not move, its share is STEADY. None: averaged() counts it in.
    """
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
        if cam.smear > 0:
            depth = _smeared(cam, depth, rng)
        valid, clean = depth > 0, depth
        sigma = cam.noise_02 * (depth / 0.2) ** 2
        fresh = flicker(cam, rng)
        if steady is not None:
            fresh = math.sqrt(1.0 - STEADY) * fresh + math.sqrt(STEADY) * steady
        depth = np.where(valid, depth * (1 + cam.scale) + fresh * sigma, 0.0)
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
