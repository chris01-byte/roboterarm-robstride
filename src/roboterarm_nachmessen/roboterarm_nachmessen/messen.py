"""Nachmessen at a reported spot: position, width and height of one object. No ROS dependency.

The Gemini does not search. It is told roughly where the object stands (by
hand in section C, by the OAK in section D, to 5 cm) and measures it there:

1. depth image to points in the arm frame, using the calibrated camera pose
2. drop points on the gripper itself
3. find the table plane
4. points above the table within the search radius, grouped on a grid
5. take the group at the reported spot; a second group of similar size
   means doubt, and doubt means no measurement
6. the front faces of a box say how it is turned and where it begins, its top
   face how far it reaches, the table gives the height
7. a can or bottle is measured by a circle through its side, where it is
   thickest, a cup by its rim and its side together

What faces the camera is where it is seen. Where the top face ends at the back
is not: There the image is smeared, trim() cuts that off, and everything seemed
up to 6 mm too short and too near to the camera (2027-01-02).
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
# Lower than this share of the noise a point belongs to the table. From 0.7 m the empty table looked like things 8 to 15 mm high, and where
# nothing stood the arm looked ten times and then said the spot was blocked, in 18 of 24 tries (2027-01-02).
ABOVE = 3.5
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
WALL = 0.25                     # so far may the curve of the wall of a cup be off from its rim, as a share, or there is too little of it
# The front faces of a box: So many points of its sides (or this share of them) make a face, and hardly any (this share) may be in front of it.
FACE_POINTS, FACE_SHARE, IN_FRONT = 40, 0.05, 0.06
# A face ends where this share of its width next to there is left. At the back of the top trim() then cut off so many pixels too much, and at an
# upright edge it left some too many. With these numbers 200 artificial looks at boxes are right on average (width +0.4 mm, length +0.2 mm),
# and the two real boxes of 2026-12-31 are, too (width -4 to +2 mm). Where the blurred rim counts, see _box, it lies so many pixels too far out.
# Across the line of sight that is as much as it looks, along it nothing: 2 to 5 give nearly the same.
ENDS, BACK, ASIDE, BLURRED = 0.3, 0.25, -0.75, 3.0
# The front faces say where they end only so far below the top, m: That is whole in the image, further down fingers or the edge of the image
# cut them off. And only if they face the camera by this much (cosine): Along its surface a wall has holes, its depth changes as fast as at an edge.
BELOW, FACING = 0.03, 0.6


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


def measure(points, hint, kind, cfg, gripper_filter=None, z_guess=None, hint_error=None, sure=False, view=None):
    """Measure the object of kind ('dose', 'becher', 'schachtel') reported near hint (x, y) in the arm frame.

    hint_error: how far off the hint can be at most, m, if that is known. Then only a second object that close is a reason
    for doubt, and what begins further away is a neighbour: In a cupboard one was taken for the cup hidden behind it.
    None: as the OAK reports it, see suchradius and zweifel_abstand in nachmessen.yaml.
    sure: the camera has seen the table at z_guess before (table_plane).
    view: (camera, its pose in the frame of the points, its image after tiefe.trim). Without it a box is measured by its top face alone, and
    a cup by its rim.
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
    table = np.abs(height) < 0.015
    around = table & (dist < reach)
    # Noise of the table around it. If none of it is to be seen there, that of the rest decides what stands on it, see BESIDE_IT.
    noise = 1.48 * float(np.median(np.abs(height[around if around.sum() >= BESIDE_IT else table])))
    near = (height > max(m['ueber_tisch'], ABOVE * noise)) & (height < 0.35) & (dist < reach)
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
        if around.sum() < BESIDE_IT:
            return Measurement(False, 'kein Tisch daneben zu sehen', table_z=table_at(hint))
        wide = max(m['deckel_band'], 2.5 * noise)
        face = _face(oh, noise, m['deckel_band'])
        if np.sum(np.abs(oh - face) < wide) >= 30:
            band = obj[np.abs(oh - face) < wide]
    # the near half of the top is covered by more pixels than the far half; work on an even grid instead
    cells, cell = _face_cells(band[:, :2], m['deckel_raster'])
    if kind == 'becher':
        center, radius = _ring(band[:, :2], cell)
        if view is not None:
            center = _behind_its_wall(obj, oh, top, center, radius, noise, view[1][:2, 3])
        width = length = 2 * radius
        yaw = 0.0
    elif kind in KINDS_ROUND:
        center, radius = _circle(cells, cell)
        width = length = 2 * radius
        yaw = 0.0
    else:
        center, width, length, yaw = _rectangle(cells, cell)
        if view is not None:
            center, width, length, yaw = _box(obj, oh, face, noise, view[:2], (center, width, length, yaw), _blurred(*view, gripper_filter))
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


def _behind_its_wall(points, heights, top, center, radius, noise, eye):
    """Axis of a cup, measured from its wall that faces the camera. center, radius: of its rim. eye: (x, y) of the camera.

    Of the rim the far side is often missing. From 0.5 m a cup then stood 6 mm too near to the camera (2027-01-02). Of a shiny cup little is
    seen of the wall, and its curve says anything between 57 and 124 mm. Then the rim counts.
    """
    front = (points[:, :2] - center) @ (eye - center) > 0.0                 # not the far wall, seen from inside
    side = _side(points[front], heights[front], top, center, noise)
    if side is None or abs(side[1] - radius) > WALL * radius:
        return center
    middle, curve, outline, toward = side
    return middle + (curve - float(np.median([radius, curve, outline]))) * toward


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


def _peak(values, tol):
    """(How many of these values lie together within tol, where)."""
    if len(values) < 20:
        return 0, 0.0
    low = values.min()
    heap = np.convolve(np.bincount(((values - low) / 1e-3).astype(int)), np.ones(max(1, round(2e3 * tol))), 'same')
    best = int(np.argmax(heap))
    return int(heap[best]), low + (best + 0.5) * 1e-3


def _front(xy, toward, half, tol, angles):
    """Turn of a box and where its front faces lie, from above: (angle, [position along the first axis, along the second]), None: not seen.

    xy: points on its sides. toward: from its middle to the camera. half: nearer to its middle than that the camera sees no face from
    there. The angle is the one that puts the most points on one or two faces. Positions grow towards the camera.
    """
    def face(along, free):
        count, at = _peak(along[free], tol)
        return None if count < enough or np.sum(along > at + 1.5 * tol) > IN_FRONT * count else (count, at)
    enough, best = max(FACE_POINTS, FACE_SHARE * len(xy)), (-1, None, None)
    for angle in angles:
        axes = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
        along = [np.copysign(1.0, toward @ a) * (xy @ a) for a in axes]
        faces = [None, None]
        for i in sorted((0, 1), key=lambda i: -_peak(along[i], tol)[0]):
            if abs(toward @ axes[i]) >= half:
                other = faces[1 - i]
                faces[i] = face(along[i], np.ones(len(xy), bool) if other is None else np.abs(along[1 - i] - other[1]) > tol)
        count = sum(f[0] for f in faces if f is not None)
        if count > best[0]:
            best = count, angle, [None if f is None else f[1] for f in faces]
    return best[1:]


def _along(xy, angle, faces, toward, tol):
    """The angle of _front() made exact: the one at which the points of both faces spread the least across them."""
    spread = np.zeros((2, 2))
    for k, at in enumerate(faces):
        axis = np.array([math.cos(angle + k * math.pi / 2), math.sin(angle + k * math.pi / 2)])
        if at is not None:
            on_it = xy[np.abs(np.copysign(1.0, toward @ axis) * (xy @ axis) - at) < tol]
            on_it = (on_it - on_it.mean(axis=0)) @ (np.array([[0.0, -1.0], [1.0, 0.0]]) if k else np.eye(2))    # the second turned onto the first
            spread += on_it.T @ on_it
    across = np.linalg.eigh(spread)[1][:, 0]
    return angle + (math.atan2(across[1], across[0]) - angle + math.pi / 2) % math.pi - math.pi / 2


def _end(along, area, inside, blur):
    """Where a face ends on the side on which along gets smaller: There is less of it left than ENDS of the width next to it.

    area: so much of the face each point covers. inside: (from, to), certainly in the middle of it. blur: m, at least so far apart are its points.
    """
    low = min(along.min(), inside[0]) - 5e-3
    bins = int((max(along.max(), inside[1]) + 5e-3 - low) / 1e-3) + 2
    wide = ndimage.gaussian_filter1d(np.bincount(((along - low) / 1e-3).astype(int), area, minlength=bins), max(1.0, 1e3 * blur))
    first, last = (int((v - low) / 1e-3) for v in inside)
    level, start = np.median(wide[first:last + 1]), first
    for _ in range(2):                                                # the far end is often less well seen than the middle
        k = start
        while k > 0 and wide[k] > ENDS * level:
            k -= 1
        level, start = min(level, np.median(wide[k + 1:k + 1 + max(5, (first - k) // 2)])), min(first, k + 3)
    part = (ENDS * level - wide[k]) / max(wide[k + 1] - wide[k], 1e-9)
    return low + (k + 0.5 + min(max(part, 0.0), 1.0)) * 1e-3


def _blurred(camera, pose, depth, gripper_filter=None):
    """Points at the edges that trim() marked as blurred (negative), with the distance the camera gave them."""
    v, u = np.nonzero(depth < 0)
    z = -depth[v, u]
    points = np.column_stack([(u - camera.cx) / camera.fx * z, (v - camera.cy) / camera.fy * z, z]) @ pose[:3, :3].T + pose[:3, 3]
    return points if gripper_filter is None else points[~gripper_filter(points)]


def _box(points, heights, face, noise, view, rough, blurred):
    """Centre, width, length and yaw of a box from its front faces and where they and its top face end, rough if too little of it is seen.

    view: (camera, its pose). rough: the same from the top face alone. blurred: points at the edges, as from _blurred.

    How far it reaches back, both its top face and the front face beside say. What counts is the one whose end lies more across the line of
    sight: From flat in front the top is only a few pixels high, and 1 pixel of it is up to 8 mm.

    Within a few pixels of the far edge the camera gives every point the distance of what lies nearer. Only beyond the edge, where the image
    is blurred, comes the distance of the edge itself. trim() cuts that off where something is seen behind. Without it every fifth box seen
    flat from 20 to 30 cm came out 5 to 13 mm too short (2027-01-02).
    """
    (camera, pose), (middle, short, long, yaw) = view, rough
    eye, edge = pose[:3, 3], max(0.006, 2.5 * noise)
    sides, top = points[(heights > max(0.008, 2.5 * noise)) & (heights < face - edge)], points[np.abs(heights - face) < edge]
    if len(sides) < 150 or len(top) < 30:
        return rough
    sides = sides[np.random.default_rng(0).choice(len(sides), min(len(sides), 2500), replace=False)]
    foot = np.array([*middle, points[:, 2].min()]) - eye
    along_ray = noise * np.linalg.norm(foot) / max(abs(foot[2]), 0.03)        # the table shows only the upright part of the noise
    tol, toward, half = max(0.002, 1.2 * along_ray), eye[:2] - middle, 0.5 * short + 0.005
    angle, _ = _front(sides[:, :2], toward, half, tol, np.radians(np.arange(0.0, 90.0, 2.0)))
    if angle is None:
        return rough
    angle, faces = _front(sides[:, :2], toward, half, tol, angle + np.radians([-1.0, 0.0, 1.0]))
    straight, again = _front(sides[:, :2], toward, half, tol, [_along(sides[:, :2], angle, faces, toward, tol)])
    if straight is not None:
        angle, faces = straight, again
    axes = np.array([[math.cos(angle), math.sin(angle), 0.0], [-math.sin(angle), math.cos(angle), 0.0]])
    axes *= np.copysign(1.0, axes[:, :2] @ toward)[:, None]                   # both towards the camera
    ray = top.mean(axis=0) - eye
    there, ray = ray @ pose[:3, :3], ray / np.linalg.norm(ray)

    def pixel(along, end):
        """So many m along this direction does one pixel cover, across an end that runs in the direction end."""
        (ax, ay), (ex, ey) = (np.array([d[0] - there[0] / there[2] * d[2], d[1] - there[1] / there[2] * d[2]])
                              for d in (along @ pose[:3, :3], end @ pose[:3, :3]))
        return there[2] / camera.fx * math.hypot(ex, ey) / max(abs(ax * ey - ay * ex), 1e-3)
    abouts = (long, short) if abs(math.cos(yaw - angle)) > 0.707 else (short, long)
    blurred = blurred[np.abs(blurred[:, 2] - np.median(points[:, 2] - heights) - face) < edge]
    center, size = np.zeros(2), []
    for i, about in enumerate(abouts):
        axis, beside = axes[i], axes[1 - i]
        seen = [(pixel(axis, beside), BACK, top, ((top - eye) @ pose[:3, 2]) ** 3)]
        if faces[1 - i] is not None and beside @ -ray > FACING:
            wall = points[(heights > face - edge - BELOW) & (heights < face - edge) & (np.abs(points @ beside - faces[1 - i]) < tol)]
            if len(wall) >= FACE_POINTS:
                seen.append((pixel(axis, np.array([0.0, 0.0, 1.0])), ASIDE, wall, np.ones(len(wall))))
        one, cut, seen, area = min(seen, key=lambda s: s[0])
        along, blur = seen @ axis, max(0.5 * tol, one)
        inside = float(np.median(along))
        if faces[i] is None:                                          # the camera looks straight along this side
            near = -_end(-along, area, (-inside - 0.25 * about, -inside), blur) + cut * one
        else:
            on_it = sides @ axis
            near = float(np.median(on_it[np.abs(on_it - faces[i]) < tol]))
        inside = max(min(inside, near - 0.3 * about), near - 0.75 * about)
        if seen is top and len(blurred):
            behind, (left, right) = blurred @ axis, np.percentile(top @ beside, [10, 90])
            behind = blurred[(behind < inside) & (behind > near - 1.5 * about - 0.02) & (blurred @ beside > left) & (blurred @ beside < right)]
            along, area, cut = np.append(along, behind @ axis), np.append(area, ((behind - eye) @ pose[:3, 2]) ** 3), -BLURRED * ray[2] ** 2
        back = _end(along, area, (inside - 0.15 * about, inside + 0.15 * about), blur) - cut * one
        center += axis[:2] * (near + back) / 2
        size.append(near - back)
    if min(size) < 0.008 or max(size) > 1.5 * long + 0.02:
        return rough
    return (center, size[1], size[0], angle) if size[0] >= size[1] else (center, size[0], size[1], angle + math.pi / 2)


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
