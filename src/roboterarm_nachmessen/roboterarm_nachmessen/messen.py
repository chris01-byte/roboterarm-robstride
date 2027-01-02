"""Nachmessen at a reported spot: position, width and height of one object. No ROS dependency.

The Gemini does not search. It is told roughly where the object stands (by
hand in section C, by the OAK in section D, to 5 cm) and measures it there:

1. depth image to points in the arm frame, using the calibrated camera pose
2. drop points on the gripper itself
3. find the table plane
4. points above the table within the search radius, grouped on a grid
5. take the group at the reported spot; a second group of similar size
   means doubt, and doubt means no measurement
6. the top face gives position, size and turn of a box, the table gives the height
7. a can or bottle is measured by a circle through its side, where it is
   thickest, a cup by its rim

The top face is used because a camera looking down sees it whole, while the
sides are only seen from one side. The side of a can is seen from one side
too, but its curve says how thick it is, and that does not depend on where
exactly the image makes it end.
"""
import math
from dataclasses import dataclass, field, replace

import numpy as np
from scipy import ndimage

KINDS_ROUND = ('dose', 'becher')
NEAR_GUESS = 0.010              # m, so well the height of the table is known beforehand (flaeche.KAMERA)
THIN = 0.75                     # share of the points within 8 mm of a table that lie within 4 mm, half in a slice of a wall
# Upright: seen from above, more than this share of its places of 1 cm have points further than 12 mm above or below as well.
# In 140 calculated views of tables and shelves 0.38 at most, at the front of a board 0.99 (2026-12-29).
UPRIGHT, PLACE, BESIDE = 0.6, 0.01, (0.012, 0.05)
SMALL_REST = 0.17               # m: Of a table seen less wide than that, the tilt is not to be trusted, see _layer
LEVEL = math.cos(math.radians(4.0))     # tables stand level, and the calibrated camera adds less than a degree
# So many points of the table around the object tell how noisy the image is there. Without them the arm looked past it: A finger hid the
# table and part of the object, and a box measured from there was 11 mm off (2027-01-02).
BESIDE_IT = 30
# m: The side of a round object is looked at in slices of this height. Each needs so many points, and they have to lie at one distance from
# the axis to so much. By so much it has to be thicker than the top to count.
SLICE, SIDE_POINTS, SAME, THICKER = 0.010, 40, 0.003, 0.004
# The side of a can or bottle: circles around one upright axis. A slice counts if half of its points lie so close to its circle (m, or this
# share of the noise). Its radius is in between these (m), and so many slices next to each other have to agree on it. A top that much
# smaller than the side is only a cap.
ON_CIRCLE, OF_NOISE, ROUND, NEIGHBOURS, CAP = 0.0015, 0.7, (0.008, 0.075), 5, 0.8


@dataclass
class Measurement:
    ok: bool
    reason: str = ''
    center: np.ndarray = None       # axis of the object on the table, arm frame
    height: float = 0.0
    width: float = 0.0              # across, for the gripper opening
    length: float = 0.0             # along the long side (boxes)
    yaw: float = 0.0                # direction of the long side (boxes)
    table_z: float = 0.0
    points: int = 0
    details: dict = field(default_factory=dict)


def median_of(results):
    """One measurement from several images: medians of place, size and table height, the rest from the first."""
    def middle(name):
        return float(np.median([getattr(r, name) for r in results]))
    return replace(results[0], center=np.median([r.center for r in results], axis=0), width=middle('width'),
                   height=middle('height'), table_z=middle('table_z'))


def table_plane(points, z_guess=None, tol=0.004, iterations=200, rng=None, sure=False):
    """Horizontal-ish plane with the most points near it: (normal, offset) with normal . p = offset.

    z_guess: where the table should be. A large plate or board on it can fill more of the image than the table itself, so
    a plane right there wins, if it has a fair share of the points. Only without one the search goes up to 5 cm away.
    sure: an earlier view has shown the table there. A view without it, of the rim or of a chair, then says nothing about it.
    """
    if z_guess is not None:
        close = np.abs(points[:, 2] - z_guess)
        near = points[close < NEAR_GUESS]
        if len(near) >= max(300, 0.2 * np.sum(close < 0.05)):
            found = _layer(near, tol)
            if found is not None and not _upright(points, *found):
                return found
        if sure:
            return None
    rng = rng or np.random.default_rng(0)
    pts = points if z_guess is None else points[np.abs(points[:, 2] - z_guess) < 0.05]
    if len(pts) < 50:
        return None
    best = (0, None)
    for _ in range(iterations):
        a, b, c = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        if abs(n[2]) < LEVEL:
            continue
        n = n if n[2] > 0 else -n
        count = int(np.sum(np.abs(pts @ n - n @ a) < tol))
        if count > best[0]:
            best = (count, (n, float(n @ a)))
    if best[1] is None:
        return None
    n, off = best[1]
    away = np.abs(pts @ n - off)
    if z_guess is not None and (np.sum(away < tol) < THIN * np.sum(away < 2 * tol) or _upright(points, n, off)):
        return None
    near = pts[away < tol]
    # least squares refinement on the inliers
    centroid = near.mean(axis=0)
    _, _, vt = np.linalg.svd(near - centroid, full_matrices=False)
    n = vt[-1] if vt[-1][2] > 0 else -vt[-1]
    return (n, float(n @ centroid)) if n[2] >= LEVEL else None        # a strip of wall in a cupboard is no table


def _upright(points, n, off, tol=0.004):
    """Is this plane only a slice of something upright, the front of a board or the back of a chair? It goes on above and below."""
    away, places = np.abs(points @ n - off), np.floor(points[:, :2] / PLACE).astype(np.int64) @ [1, 1 << 20]
    beside = np.unique(places[(away > BESIDE[0]) & (away < BESIDE[1])])
    return bool(np.isin(np.unique(places[away < tol]), beside).mean() > UPRIGHT)


def _layer(points, tol):
    """Plane through the level layer that holds the most of these points, None if that is less than half of them.

    Between other things often only a small rest of the table is to be seen. A plane that may tilt as it likes takes in the
    edge of a plate or board beside it, 1.6 degrees off, and at the object the table is then 6 mm too low (26.12.2026).
    So the search starts level, and a rest less than SMALL_REST wide stays level.
    """
    level = np.array([0.0, 0.0, 1.0])
    low, high = points[:, 2].min() - 2 * tol, points[:, 2].max() + 2 * tol
    counts, edges = np.histogram(points[:, 2], np.arange(low, high, 1e-3))
    n, off = level, float(edges[np.argmax(np.convolve(counts, np.ones(round(2e3 * tol)), 'same'))])
    for _ in range(4):
        inliers = points[np.abs(points @ n - off) < tol]
        if len(inliers) < 0.5 * len(points):
            return None
        middle = inliers.mean(axis=0)
        flat = inliers - middle
        spread = np.linalg.eigvalsh(flat[:, :2].T @ flat[:, :2] / len(flat))[0]
        if math.sqrt(12.0 * max(spread, 0.0)) < SMALL_REST:
            n = level
        else:
            slope = np.linalg.lstsq(flat[:, :2], flat[:, 2], rcond=None)[0]
            n = np.array([*-slope, 1.0]) / math.sqrt(1.0 + slope @ slope)
        off = float(n @ middle)
    return n, off


def measure(points, hint, kind, cfg, gripper_filter=None, z_guess=None, hint_error=None, sure=False):
    """Measure the object of kind ('dose', 'becher', 'schachtel') reported near hint (x, y) in the arm frame.

    hint_error: how far off the hint can be at most, m, if that is known. Then only a second object that close is a reason
    for doubt, and what begins further away is a neighbour: In a cupboard one was taken for the cup hidden behind it.
    None: as the OAK reports it, see suchradius and zweifel_abstand in nachmessen.yaml.
    sure: the camera has seen the table at z_guess before (table_plane).
    """
    m = cfg['messen']
    far = m['suchradius'] if hint_error is None else min(m['suchradius'], hint_error + m['halb'])
    if gripper_filter is not None:
        points = points[~gripper_filter(points)]
    plane = table_plane(points, z_guess, sure=sure)
    if plane is None:
        return Measurement(False, 'keine Tischebene')
    n, off = plane
    height = points @ n - off

    def table_at(xy):
        """Height of the table right there. Far from what was seen of it even a small tilt adds up."""
        return float((off - n[:2] @ xy) / n[2])
    hint = np.asarray(hint, float)[:2]
    # look a bit beyond the search circle, so that an object only touched by it is measured whole
    reach = m['suchradius'] + m['rand']
    dist = np.linalg.norm(points[:, :2] - hint, axis=1)
    near = (height > m['ueber_tisch']) & (height < 0.35) & (dist < reach)
    pts, h, d = points[near], height[near], dist[near]
    if len(pts) < m['min_punkte']:
        return Measurement(False, f'zu wenig Punkte an der Stelle ({len(pts)})', table_z=table_at(hint))
    # group on a grid in the table plane
    cell = m['raster']
    origin = hint - reach
    ij = np.floor((pts[:, :2] - origin) / cell).astype(int)
    size = int(np.ceil(2 * reach / cell)) + 1
    ij = np.clip(ij, 0, size - 1)
    grid = np.zeros((size, size), int)
    np.add.at(grid, (ij[:, 0], ij[:, 1]), 1)
    labels, count = ndimage.label(grid > 0, structure=np.ones((3, 3)))
    point_label = labels[ij[:, 0], ij[:, 1]]
    sizes = np.bincount(point_label, minlength=count + 1)
    sizes[0] = 0
    # groups that reach into the search circle, with how close they come to the reported spot
    groups = []
    for k in range(1, count + 1):
        if sizes[k] < m['min_punkte']:
            continue
        closest = float(d[point_label == k].min())
        if closest <= far:
            groups.append((closest, k))
    if not groups:
        return Measurement(False, 'kein Gegenstand an der Stelle', table_z=table_at(hint))
    groups.sort()
    best, chosen = groups[0]
    doubt = best + m['zweifel_abstand'] if hint_error is None else hint_error
    rivals = [(c, k) for c, k in groups[1:] if c < doubt and sizes[k] >= m['zweifel'] * sizes[chosen]]
    if rivals:
        return Measurement(False, f'Zweifel: {len(rivals) + 1} Gegenstände an der Stelle', table_z=table_at(hint),
                           details={'abstaende_mm': [round(1000 * c) for c, _ in groups]})
    obj, oh = pts[point_label == chosen], h[point_label == chosen]
    top = np.percentile(oh, 99)
    in_band = oh > top - m['deckel_band']
    band = obj[in_band]
    if len(band) < 30:
        return Measurement(False, 'Oberseite nicht zu sehen', table_z=table_at(hint))
    top = float(np.median(oh[in_band]))                               # the face itself, not its noise
    if kind != 'becher':                                              # a rim is too thin to pile up
        beside = np.abs(height[(np.abs(height) < 0.015) & (dist < reach)])
        if len(beside) < BESIDE_IT:
            return Measurement(False, 'kein Tisch daneben zu sehen', table_z=table_at(hint))
        noise = 1.48 * float(np.median(beside))                       # of the table around it
        wide = max(m['deckel_band'], 2.5 * noise)
        face = _face(oh, noise, m['deckel_band'])
        if np.sum(np.abs(oh - face) < wide) >= 30:
            band = obj[np.abs(oh - face) < wide]
    # the near half of the top is covered by more pixels than the far half; work on an even grid instead
    cells, cell = _face_cells(band[:, :2], m['deckel_raster'])
    if kind == 'becher':
        center, radius = _ring(band[:, :2], cell)
        width = length = 2 * radius
        yaw = 0.0
    elif kind in KINDS_ROUND:
        center, radius = _circle(cells, cell)
        width = length = 2 * radius
        yaw = 0.0
    else:
        center, width, length, yaw = _rectangle(cells, cell)
    if kind != 'schachtel':
        if kind == 'dose':
            center, radius = _can(obj, oh, face, center, radius, noise)
            width = length = 2 * radius
        else:
            side = _side_radius(obj, oh, center)
            if side > radius + THICKER:
                width = length = 2 * side
    here = table_at(np.asarray(center[:2]))
    return Measurement(True, '', np.array([center[0], center[1], here]), float(top), float(width), float(length),
                       float(yaw), here, len(obj), {'deckel': len(band), 'gesehen': obj[:, :2].mean(axis=0)})


def _face_cells(xy, cell):
    """Centres of the grid cells the top face covers, gaps closed and holes filled."""
    lo = xy.min(axis=0) - 3 * cell
    ij = np.floor((xy - lo) / cell).astype(int)
    shape = ij.max(axis=0) + 4
    grid = np.zeros(shape, bool)
    grid[ij[:, 0], ij[:, 1]] = True
    grid = ndimage.binary_closing(grid, structure=np.ones((3, 3)))
    grid = ndimage.binary_fill_holes(grid)
    labels, count = ndimage.label(grid)
    if count > 1:                                                     # keep the largest piece
        sizes = np.bincount(labels.ravel())
        sizes[0] = 0
        grid = labels == np.argmax(sizes)
    ii, jj = np.nonzero(grid)
    return lo + (np.column_stack([ii, jj]) + 0.5) * cell, cell


def _circle(cells, cell):
    """Centre and radius of the closed top of a can: the covered area is a disc.

    The cells along the edge are only partly covered; half a cell comes off the radius.
    """
    center = cells.mean(axis=0)
    radius = float(np.sqrt(len(cells) * cell * cell / np.pi)) - cell / 2
    return center, radius


def _face(heights, noise, band):
    """Height of the top face: the highest level where the points pile up.

    The highest per cent of the points is not enough to find it: From 0.4 m the noise lifted it 10 mm above a box, and the band below
    it held none of the face (2026-12-31).
    """
    highest = np.percentile(heights, 99.5)
    upper = heights[heights > highest - band - 4 * noise]
    levels = np.arange(highest - band - 4 * noise, highest + 0.004, 0.0005)
    counts, _ = np.histogram(upper, np.append(levels, levels[-1] + 0.0005))
    pile = ndimage.gaussian_filter1d(counts.astype(float), max(0.0015, noise) / 0.0005, mode='constant')
    tops = np.nonzero((pile[1:-1] >= pile[:-2]) & (pile[1:-1] > pile[2:]) & (pile[1:-1] > 0.5 * pile.max()))[0] + 1
    return float(levels[tops[-1] if len(tops) else np.argmax(pile)])


def _axis(xy, slice_, center):
    """Upright axis with the points of every slice at one distance from it: (centre, distance of each point, distance of its slice)."""
    _, index = np.unique(slice_, return_inverse=True)
    count = np.bincount(index).astype(float)
    weight = np.ones(len(xy))
    for _ in range(25):
        away = xy - center
        distance = np.maximum(np.linalg.norm(away, axis=1), 1e-6)
        out = away / distance[:, None]
        total = np.maximum(np.bincount(index, weight), 1e-9)
        radius = np.bincount(index, weight * distance) / total
        mean_out = np.column_stack([np.bincount(index, weight * out[:, k]) / total for k in (0, 1)])
        off, lever = distance - radius[index], out - mean_out[index]
        share = weight / count[index]                                       # every slice counts the same, however many points it has
        step = np.linalg.lstsq((lever * share[:, None]).T @ lever, (lever * share[:, None]).T @ off, rcond=None)[0]
        center = center + np.clip(step, -0.01, 0.01)
        weight = 1.0 / (1.0 + (off / 0.002) ** 2)
        if np.abs(step).max() < 2e-5:
            break
    return center, distance, radius[index]


def _thickest(radii):
    """The largest middle value of NEIGHBOURS slices next to each other: A single slice may be off by 5 mm."""
    some = min(NEIGHBOURS, len(radii))
    return max(float(np.median(radii[i:i + some])) for i in range(len(radii) - some + 1))


def _side(points, heights, face, center, noise):
    """A can or bottle where it is thickest, from the side that the camera sees: (centre, radius from the curve, half the outline, direction
    to the camera), or None if too little of it is to be seen."""
    side = (np.linalg.norm(points[:, :2] - center, axis=1) < ROUND[1] + 0.02) & (heights > SLICE) & (heights < face - max(0.004, 2 * noise))
    xy, slice_ = points[side][:, :2], (heights[side] // SLICE).astype(int)
    if len(xy):
        full = np.bincount(slice_)[slice_] >= SIDE_POINTS
        xy, slice_ = xy[full], slice_[full]
    if len(np.unique(slice_)) < 2:
        return None
    middle, distance, ring = _axis(xy, slice_, center)
    off = np.abs(distance - ring)
    curve, outline = [], []
    for k in np.unique(slice_):
        here = slice_ == k
        if np.median(off[here]) > max(ON_CIRCLE, OF_NOISE * noise):
            continue
        flat = xy[here] - xy[here].mean(axis=0)
        across = flat @ np.linalg.eigh(flat.T @ flat)[1][:, 1]
        curve.append(float(np.median(distance[here])))
        outline.append(float(np.ptp(np.percentile(across, [1, 99]))) / 2)
    toward = xy.mean(axis=0) - middle
    if len(curve) < 2 or np.linalg.norm(toward) < 1e-4:
        return None
    return middle, _thickest(curve), _thickest(outline), toward / np.linalg.norm(toward)


def _can(points, heights, face, center, radius, noise):
    """(centre, radius) of a can or bottle, the middle of three measures. center, radius: of its top face.

    Each of them fails on its own: The shiny lid of a real can was only half seen (41 mm instead of 53). The curve of the side is noisy, the
    outline ends a few pixels too far out or in. The top of a bottle is its cap and says nothing. The front is where it is seen, so the
    radius decides how far behind it the axis lies.
    """
    side = _side(points, heights, face, center, noise)
    if side is None:
        return center, radius
    middle, curve, outline, toward = side
    best = (curve + outline) / 2 if radius < CAP * min(curve, outline) else float(np.median([radius, curve, outline]))
    if not ROUND[0] < best < ROUND[1]:
        return center, radius
    return middle + (curve - best) * toward, best


def _side_radius(points, heights, center):
    """Radius of a round object around center where it is thickest, from the side that the camera sees. 0: too little of it.

    The top of a bottle is its cap. Measured there it was 30 mm wide instead of 68, and the arm would have opened its gripper by
    far too little (2026-12-29). In every slice counts the middle distance from the axis, so that the handle of a cup does not matter.
    """
    away, slice_, widest = np.linalg.norm(points[:, :2] - center, axis=1), (heights // SLICE).astype(int), 0.0
    for k in range(1, slice_.max() + 1):
        here = away[slice_ == k]
        middle = float(np.median(here)) if len(here) >= SIDE_POINTS else 0.0
        if middle > widest and np.median(np.abs(here - middle)) < SAME:
            widest = middle
    return widest


def _ring(xy, cell):
    """Centre and radius of the open top of a cup: a circle through its thin rim.

    The rim is a few millimetres wide and breaks up on the far side, so no area is
    filled. The points are first thinned to one per grid cell, so that the near
    side does not weigh more, then a least squares circle goes through them.
    """
    lo = xy.min(axis=0)
    ij = np.floor((xy - lo) / cell).astype(int)
    _, first = np.unique(ij, axis=0, return_index=True)
    pts = xy[first]
    a = np.column_stack([2 * pts, np.ones(len(pts))])
    b = (pts ** 2).sum(axis=1)
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    center = sol[:2]
    r = np.linalg.norm(pts - center, axis=1)
    return center, float(np.percentile(r, 95))


def _rectangle(cells, cell):
    """Centre, width (short side), length (long side) and yaw of the top of a box."""
    c0 = cells.mean(axis=0)
    best = None
    for angle in np.radians(np.arange(0, 90, 0.5)):
        u = np.array([np.cos(angle), np.sin(angle)])
        v = np.array([-u[1], u[0]])
        pu, pv = (cells - c0) @ u, (cells - c0) @ v
        area = (pu.max() - pu.min()) * (pv.max() - pv.min())
        if best is None or area < best[0]:
            best = (area, angle, pu.min(), pu.max(), pv.min(), pv.max(), u, v)
    _, angle, lo_u, hi_u, lo_v, hi_v, u, v = best
    center = c0 + u * (lo_u + hi_u) / 2 + v * (lo_v + hi_v) / 2
    # occupied cells reach a little past the edge, noise spreads the edge too: one cell comes off
    a, b = hi_u - lo_u - cell, hi_v - lo_v - cell
    if a >= b:
        return center, b, a, float(angle)
    return center, a, b, float(angle + np.pi / 2)
