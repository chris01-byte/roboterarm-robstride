"""Prüft das Nachmessen mit künstlichen Tiefenbildern (Meilenstein C2). Braucht kein ROS und keine Hardware."""
import math

import numpy as np
import pytest

from roboterarm_nachmessen import blick, kuenstlich, messen, tiefe

# Die Kamera im Rahmen des Arms, 69 cm vor dem Gegenstand, aufgezeichnet in ablauf_serie.py am 02.01.2027
SIDEWAYS = np.array([[-0.3492, -0.3727, 0.8597, -0.0017], [-0.9370, 0.1335, -0.3227, -0.3061], [0.0055, -0.9183, -0.3959, 0.1328]])


@pytest.fixture(scope='module')
def real():
    """Die Kamera verschmiert Kanten und rauscht körnig, wie die wirkliche."""
    return kuenstlich.World()


@pytest.fixture(scope='module')
def world():
    """Dieselbe Welt durch eine Kamera, die das nicht tut. So lässt sich prüfen, ob die Geometrie stimmt."""
    w = kuenstlich.World()
    w.camera = tiefe.ideal(w.camera)
    return w


def spot(world, dx=0.15, y=-0.05):
    return world.scene.table_front_x + dx, y


def look(world, x, y, distance=0.25, down=50, side=180):
    return world.look_at([x, y, world.scene.table_top_z + 0.06], distance, down, side)


def test_depth_of_the_table_is_exact(world):
    x, y = spot(world)
    cam = look(world, x, y, down=90, side=180)
    depth = tiefe.render(world.camera, cam, world.fixed, noise=False)
    c = world.camera
    centre = depth[int(c.cy), int(c.cx)]
    assert centre == pytest.approx(cam[2, 3] - world.scene.table_top_z, abs=1e-9)


def test_cylinder_top_and_side(world):
    x, y = spot(world)
    can = world.objects([('dose', 'd', x, y, 0.0)])
    cam = look(world, x, y, down=90, side=180)
    depth = tiefe.render(world.camera, cam, world.fixed + can, noise=False)
    c = world.camera
    top = world.scene.table_top_z + world.cfg['gegenstaende']['dose']['hoehe']
    assert depth[int(c.cy), int(c.cx)] == pytest.approx(cam[2, 3] - top, abs=1e-9)


def test_fingers_appear_at_the_lower_edge(world):
    layer = tiefe.gripper_layer(world.camera, world.arm.camera_nominal, world.gripper_mesh)
    rows = np.where((layer < 1.0).any(axis=1))[0]
    assert len(rows) > 0 and rows.min() > world.camera.height * 0.4, 'Finger nur in der unteren Bildhälfte'
    assert 0.05 < layer[layer < 1.0].min() < 0.12, 'Fingerspitzen etwa 6 bis 11 cm vor der Kamera'


def test_noise_grows_with_distance(world):
    rng = np.random.default_rng(0)
    cam = world.look_at([0.6, 0.0, world.scene.table_top_z], 0.2, 90, 180)
    exact = tiefe.render(world.camera, cam, world.fixed, noise=False)
    noisy = tiefe.render(world.camera, cam, world.fixed, rng=rng)
    ok = (exact > 0) & (noisy > 0)
    assert np.std((noisy - exact)[ok]) == pytest.approx(world.camera.noise_02, rel=0.15)


@pytest.mark.parametrize('kind', ['dose', 'becher', 'schachtel'])
def test_without_noise_the_object_is_measured_exactly(world, kind):
    x, y = spot(world)
    yaw = 0.5 if kind == 'schachtel' else 0.0
    bodies = world.objects([(kind, 'ziel', x, y, yaw)])
    cam = look(world, x, y)
    _, pts, link6 = world.view(cam, bodies, np.random.default_rng(1), noise=False)
    r = messen.measure(pts, (x + 0.03, y - 0.02), kind, world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    spec = world.cfg['gegenstaende'][kind]
    assert r.ok, r.reason
    assert np.linalg.norm(r.center[:2] - [x, y]) < 0.0015
    assert r.height == pytest.approx(spec['hoehe'], abs=0.0015)
    width = spec.get('durchmesser', min(spec.get('breite', 1), spec.get('tiefe', 1)))
    assert r.width == pytest.approx(width, abs=0.003)
    if kind == 'schachtel':
        # die lange Seite liegt quer zum Rahmen der Schachtel, die Richtung zählt nur bis auf 180 Grad
        off = (math.degrees(r.yaw) - math.degrees(yaw + math.pi / 2)) % 180
        assert min(off, 180 - off) < 2


@pytest.mark.parametrize('seed', [3, 4, 5])
def test_with_noise_the_position_is_within_5_mm(world, seed):
    """C2: Die Lage stimmt auf 5 mm, auch wenn die gemeldete Stelle 4 cm daneben liegt."""
    rng = np.random.default_rng(seed)
    x, y = spot(world, 0.10 + 0.05 * seed % 0.15, -0.1 + 0.03 * seed)
    kind = ['dose', 'becher', 'schachtel'][seed % 3]
    bodies = world.objects([(kind, 'ziel', x, y, 0.3 * seed)])
    hint = np.array([x, y]) + 0.04 * np.array([math.cos(seed), math.sin(seed)])
    cam = look(world, hint[0], hint[1], distance=0.22 + 0.02 * seed, down=40 + 5 * seed)
    _, pts, link6 = world.view(cam, bodies, rng)
    r = messen.measure(pts, hint, kind, world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    assert r.ok, r.reason
    assert np.linalg.norm(r.center[:2] - [x, y]) < 0.005


@pytest.mark.parametrize('seed', range(6))
@pytest.mark.parametrize('camera, exact', [('world', 0.005), ('real', 0.008)])
def test_a_bottle_is_measured_where_it_is_thick(request, camera, exact, seed):
    """Oben ist sie so schmal wie ihr Verschluss. So weit öffnete der Arm sonst den Greifer, und die Finger träfen den Bauch."""
    world, rng = request.getfixturevalue(camera), np.random.default_rng(seed)
    x, y = spot(world)
    dick, hoch = rng.uniform(0.025, 0.0375), rng.uniform(0.17, 0.26)
    flasche = tiefe.Bottle('ziel', x, y, world.scene.table_top_z, dick, hoch, rng.uniform(0.45, 0.6) * hoch, rng.uniform(0.012, 0.016))
    cam = world.look_at([x, y, world.scene.table_top_z + 0.6 * hoch], rng.uniform(0.24, 0.32), rng.uniform(38, 60), rng.uniform(150, 210))
    _, pts, link6 = world.view(cam, [flasche], rng)
    r = messen.measure(pts, (x + 0.01, y - 0.01), 'dose', world.cfg, world.gripper_filter(link6), z_guess=world.scene.table_top_z)
    assert r.ok, r.reason
    assert r.width == pytest.approx(2 * dick, abs=exact) and r.height == pytest.approx(hoch, abs=0.003)
    assert math.dist(r.center[:2], (x, y)) < 0.6 * exact


def test_the_artificial_camera_smears_edges_and_the_arm_cuts_the_rim_off(real):
    """Gemessen an der wirklichen Kamera am 31.12.2026: links 4,5 bis 6,5 Bildpunkte zu weit, rechts 2 bis 5."""
    x, y = spot(real)
    can, table = tiefe.Cylinder('ziel', x, y, real.scene.table_top_z, 0.0265, 0.135), real.fixed
    cam = real.look_at([x, y, real.scene.table_top_z + 0.06], 0.40, 45, 180)
    true = tiefe.render(real.camera, cam, table + [can], noise=False)
    is_can = true < tiefe.render(real.camera, cam, table, noise=False) - 0.004
    row = int(np.median(np.nonzero(is_can)[0]))
    left, right = np.nonzero(is_can[row])[0][[0, -1]]
    before, after = [], []
    for seed in range(8):
        image = tiefe.render(real.camera, cam, table + [can], rng=np.random.default_rng(seed))
        behind = np.median(image[row, left - 40:left - 20])
        for picture, out in ((image, before), (real.trim(image, cam), after)):
            u = np.nonzero((picture[row] > 0) & (picture[row] < (true[row, (left + right) // 2] + behind) / 2))[0]
            u = u[(u > left - 20) & (u < right + 20)]
            out.append((left - u[0], u[-1] - right))
    before, after = np.mean(before, axis=0), np.mean(after, axis=0)
    assert before[0] > before[1] + 1.0 and before[1] > 1.8, before       # auf der Seite, die nur ein Auge sieht, mehr
    assert np.abs(after).max() < 2.0, after


def test_averaging_helps_only_down_to_what_every_image_shares(real):
    """In den wirklichen Bildern war ein Fünftel der Varianz in jedem Bild dasselbe. averaged() rechnet genau das vor."""
    x, y = spot(real)
    cam, rng = real.look_at([x, y, real.scene.table_top_z], 0.30, 60, 180), np.random.default_rng(3)
    clean, still = tiefe.render(real.camera, cam, real.fixed, noise=False), tiefe.flicker(real.camera, rng)
    middle = (slice(100, 300), slice(200, 440))
    images = [(tiefe.render(real.camera, cam, real.fixed, rng=rng, steady=still) - clean)[middle] for _ in range(8)]
    for n in (1, 4, 8):
        expected = np.median(clean[middle] ** 2) / 0.04 * tiefe.averaged(real.camera, n).noise_02
        assert np.std(np.mean(images[:n], axis=0)) == pytest.approx(expected, rel=0.15), n


@pytest.mark.parametrize('distance, down', [(0.40, 25), (0.25, 30), (0.20, 35), (0.20, 60)])
def test_the_table_is_no_rim_however_flat_and_near_the_arm_looks_at_it(real, distance, down):
    """Aus 12 cm Höhe ändert sich die Tiefe von Bildpunkt zu Bildpunkt so stark wie an einer Kante. Erst galt dort der ganze Tisch als Rand."""
    x, y = spot(real)
    cam = real.look_at([x, y, real.scene.table_top_z], distance, down, 180)
    flat = tiefe.render(tiefe.averaged(real.camera, 3), cam, real.fixed, rng=np.random.default_rng(1))
    near, trimmed = (flat > 0) & (flat < 0.6), real.trim(flat, cam)
    assert (trimmed[near] > 0).mean() > 0.95
    height = (real.camera.points(np.where(near, trimmed, 0.0)) @ cam[:3, :3].T + cam[:3, 3])[:, 2] - real.scene.table_top_z
    assert abs(np.median(height)) < 0.001, 'und die künstliche Kamera verschiebt ihn nicht'


@pytest.mark.parametrize('seed', range(8))
@pytest.mark.parametrize('kind, body, width', [
    ('dose', lambda x, y, z, yaw: tiefe.Cylinder('ziel', x, y, z, 0.0325, 0.115), 0.065),
    ('becher', lambda x, y, z, yaw: tiefe.Cup('ziel', x, y, z, 0.0325, 0.095, 0.003, 0.006), 0.065),
    ('schachtel', lambda x, y, z, yaw: tiefe.Box('ziel', (x, y, z + 0.05), (0.060, 0.040, 0.100), yaw), 0.040)])
def test_what_the_arm_measures_with_the_real_camera(real, kind, body, width, seed):
    """Aus 18 bis 32 cm wie am Arm. Vor dem 31.12.2026 kam alles 3 bis 5 mm zu breit heraus."""
    rng = np.random.default_rng(seed)
    x, y = spot(real)
    cam = real.look_at([x, y, real.scene.table_top_z + 0.06], rng.uniform(0.18, 0.32), rng.uniform(35, 65), rng.uniform(150, 210))
    _, pts, link6 = real.view(cam, [body(x, y, real.scene.table_top_z, rng.uniform(0, 3))], rng)
    r = messen.measure(pts, (x + 0.01, y - 0.01), kind, real.cfg, real.gripper_filter(link6), z_guess=real.scene.table_top_z)
    assert r.ok and math.dist(r.center[:2], (x, y)) < 0.005 and r.width == pytest.approx(width, abs=0.007), r


@pytest.mark.parametrize('seed', range(6))
def test_things_measured_from_twice_as_far_as_usual(real, seed):
    """So stand die Kamera im ersten Test mit wirklichen Dingen: 35 cm über dem Tisch. Eine niedrige Schachtel kam mit 13 statt 95 mm heraus."""
    rng = np.random.default_rng(seed)
    x, y = spot(real)
    top = real.scene.table_top_z
    cam = real.look_at([x, y, top], 0.48, 46, rng.uniform(165, 195))
    quiet = tiefe.averaged(real.camera, 4)
    for kind, body, width, height in (
            ('schachtel', tiefe.Box('ziel', (x, y, top + 0.0305), (0.095, 0.107, 0.061), rng.uniform(0, 1.5)), 0.095, 0.061),
            ('dose', tiefe.Cylinder('ziel', x, y, top, 0.0265, 0.135), 0.053, 0.135)):
        depth = real.trim(tiefe.render(quiet, cam, real.fixed + [body], rng=rng), cam)
        r = messen.measure(real.camera.points(depth) @ cam[:3, :3].T + cam[:3, 3], (x, y), kind, real.cfg, z_guess=top)
        assert r.ok and r.width == pytest.approx(width, abs=0.015) and r.height == pytest.approx(height, abs=0.008), (kind, r)
        assert math.dist(r.center[:2], (x, y)) < 0.008


def test_a_can_with_a_shiny_lid_is_as_thick_as_its_side(real):
    """Von dem blanken Deckel einer wirklichen Dose war nur ein Teil zu sehen. Allein nach ihm war sie 41 statt 53 mm dick."""
    x, y = spot(real)
    can = tiefe.Cylinder('ziel', x, y, real.scene.table_top_z, 0.0265, 0.135)
    _, pts, link6 = real.view(look(real, x, y, distance=0.30, down=42), [can], np.random.default_rng(3))
    lid = pts[:, 2] > real.scene.table_top_z + 0.130
    pts = pts[~lid | (np.hypot(pts[:, 0] - x + 0.006, pts[:, 1] - y - 0.004) < 0.014)]
    r = messen.measure(pts, (x, y), 'dose', real.cfg, real.gripper_filter(link6), z_guess=real.scene.table_top_z)
    assert r.ok and r.width == pytest.approx(0.053, abs=0.006) and math.dist(r.center[:2], (x, y)) < 0.004


@pytest.mark.parametrize('side', [0, 60, 120, 180])
def test_the_handle_of_a_cup_does_not_count(world, side):
    x, y = spot(world)
    cup, a = world.objects([('becher', 'ziel', x, y, 0.0)])[0], math.radians(side)
    handle = [tiefe.Box('henkel', (x + r * math.cos(a), y + r * math.sin(a), cup.base + z), (lang, 0.010, hoch), a)
              for r, z, lang, hoch in ((0.047, 0.075, 0.03, 0.01), (0.047, 0.025, 0.03, 0.01), (0.058, 0.05, 0.01, 0.06))]
    _, pts, link6 = world.view(look(world, x, y), [cup] + handle, np.random.default_rng(side))
    r = messen.measure(pts, (x, y), 'becher', world.cfg, world.gripper_filter(link6), z_guess=world.scene.table_top_z)
    assert r.ok and r.width == pytest.approx(2 * cup.radius, abs=0.005) and math.dist(r.center[:2], (x, y)) < 0.003


def test_two_similar_candidates_mean_doubt(world):
    x, y = spot(world)
    bodies = world.objects([('dose', 'a', x, y - 0.045, 0.0), ('dose', 'b', x, y + 0.045, 0.0)])
    cam = look(world, x, y)
    _, pts, link6 = world.view(cam, bodies, np.random.default_rng(2))
    r = messen.measure(pts, (x, y), 'dose', world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    assert not r.ok and r.reason.startswith('Zweifel')


def test_a_clearly_nearer_object_is_taken(world):
    x, y = spot(world)
    bodies = world.objects([('dose', 'a', x, y, 0.0), ('schachtel', 'b', x + 0.03, y + 0.13, 0.0)])
    cam = look(world, x, y)
    _, pts, link6 = world.view(cam, bodies, np.random.default_rng(2))
    r = messen.measure(pts, (x + 0.01, y - 0.01), 'dose', world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    assert r.ok, r.reason
    assert np.linalg.norm(r.center[:2] - [x, y]) < 0.003


def test_a_neighbour_is_not_taken_for_an_object_reported_exactly(world):
    """Der gemeldete Becher ist verdeckt, zu sehen ist nur etwas 11 cm daneben. Auf 1,5 cm gemeldet kann er das nicht sein."""
    x, y = spot(world)
    cam = look(world, x, y + 0.05)
    _, pts, link6 = world.view(cam, world.objects([('dose', 'nachbar', x, y + 0.11, 0.0)]), np.random.default_rng(2))

    def gemessen(genau):
        return messen.measure(pts, (x, y), 'dose', world.cfg, world.gripper_filter(link6), world.scene.table_top_z, genau)
    assert not gemessen(0.015).ok and 'kein Gegenstand' in gemessen(0.015).reason
    assert gemessen(None).ok, 'die OAK liegt bis 8 cm daneben, dann zählt er'


def test_a_half_hidden_cup_still_tells_where_it_was_seen(world):
    """Von einem Rand, der nur zum Teil zu sehen ist, geht der Kreis daneben. Wo die Punkte lagen, stimmt trotzdem."""
    x, y = spot(world)
    cam = look(world, x, y)
    vorn = cam[:3, 3] - [x, y, world.scene.table_top_z]
    zur = vorn[:2] / np.hypot(*vorn[:2])
    davor = np.array([x, y]) + 0.075 * zur
    _, pts, link6 = world.view(cam, world.objects([('becher', 'ziel', x, y, 0.0), ('schachtel', 'davor', *davor, math.atan2(*zur[::-1]))]),
                               np.random.default_rng(3))
    r = messen.measure(pts, (x, y), 'becher', world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    assert r.ok, r.reason
    assert np.linalg.norm(r.details['gesehen'] - [x, y]) < 0.045


def test_a_strip_of_wall_is_no_table(world):
    """In einem Schrankfach sah die Kamera fast nur Wand. Die Ebene darin stand senkrecht, der Tisch lag angeblich 46 m höher."""
    rng = np.random.default_rng(0)
    wand = np.column_stack([rng.uniform(0.3, 0.6, 400), 0.25 + rng.normal(0, 0.001, 400), rng.uniform(-0.05, 0.05, 400) - 0.30])
    assert messen.table_plane(wand, -0.30) is None
    boden = np.column_stack([rng.uniform(0.3, 0.6, 200), rng.uniform(0.0, 0.25, 200), -0.27 + rng.normal(0, 0.001, 200)])
    n, off = messen.table_plane(np.vstack([wand, boden]), -0.30)
    assert n[2] > 0.999 and off == pytest.approx(-0.27, abs=0.002), 'ein Boden 3 cm höher als gemeldet fällt weiter auf'


def aufrecht(rng, x, y, z, anzahl, rauschen=0.0015):
    """Punkte einer senkrechten Vorderseite bei x, von bis quer und hoch."""
    return np.column_stack([np.full(anzahl, x), rng.uniform(*y, anzahl), rng.uniform(*z, anzahl)]) + rng.normal(0, rauschen, (anzahl, 3))


@pytest.mark.parametrize('von, bis', [(-0.025, 0.0), (-0.026, -0.010)])
def test_the_front_of_a_board_is_no_table(von, bis):
    """Die Kamera sieht ein 2,5 cm dickes Brett von vorn, ganz oder nur unten, daneben eine Wand, aber nicht seine Oberseite.

    Am runden Tisch neben einem Stuhl und in einem 1,02 m hohen Fach blieb der Arm deshalb stehen: „2,1 cm tiefer, als der
    Roboter gemessen hat“ (29.12.2026).
    """
    rng = np.random.default_rng(1)
    brett = aufrecht(rng, 0.40, (-0.3, 0.3), (von, bis), 6000)
    wand = aufrecht(rng, 0.60, (0.2, 0.4), (-0.3, 0.3), 12000)
    for punkte in (brett, np.vstack([brett, wand])):
        assert messen.table_plane(punkte, 0.0) is None


def test_a_thin_board_on_the_table_changes_nothing():
    """Es liegt auf der Fläche und füllt die Hälfte des Bilds. Senkrecht ist daran nur sein Rand."""
    rng = np.random.default_rng(4)
    platte = np.column_stack([rng.uniform(0.4, 0.8, 9000), rng.uniform(-0.3, 0.0, 9000), rng.normal(0, 0.0012, 9000)])
    brett = np.column_stack([rng.uniform(0.4, 0.8, 9000), rng.uniform(0.0, 0.3, 9000), 0.008 + rng.normal(0, 0.0012, 9000)])
    rand = aufrecht(rng, 0.40, (0.0, 0.3), (0.0, 0.008), 600)
    gefunden = messen.table_plane(np.vstack([platte, brett, rand]), 0.0)
    assert gefunden is not None and abs(gefunden[1]) < 0.009


@pytest.mark.parametrize('daneben', [-0.03, 0.03])
def test_a_table_at_the_wrong_height_is_still_noticed(daneben):
    """Beim ersten Blick muss er merken, wenn der Roboter sich um 3 cm vermessen hat, auch mit einer Wand im Bild."""
    rng = np.random.default_rng(2)
    n = 8000
    tisch = np.column_stack([rng.uniform(0.4, 0.8, n), rng.uniform(-0.3, 0.3, n), daneben + rng.normal(0, 0.0015, n)])
    wand = aufrecht(rng, 0.80, (-0.4, 0.4), (-0.3, 0.3), 12000)
    gefunden = messen.table_plane(np.vstack([tisch, wand]), 0.0)
    assert gefunden is not None and gefunden[1] == pytest.approx(daneben, abs=0.002)
    assert messen.table_plane(np.vstack([tisch, wand]), 0.0, sure=True) is None         # später nicht mehr: Da kennt er die Höhe
    assert messen.table_plane(np.vstack([tisch, wand]), daneben, sure=True)[1] == pytest.approx(daneben, abs=0.002)


def test_nothing_there(world):
    x, y = spot(world)
    cam = look(world, x, y)
    _, pts, link6 = world.view(cam, [], np.random.default_rng(2))
    r = messen.measure(pts, (x, y), 'dose', world.cfg, world.gripper_filter(link6), world.scene.table_top_z)
    assert not r.ok


@pytest.mark.parametrize('kind, yaw', [('dose', 0.0), ('schachtel', 0.6)])
def test_an_object_behind_a_finger_is_not_measured(real, kind, yaw):
    """Ein Blick über den Tisch auf den Weg zum Griff, wie in der Simulation am 02.01.2027: Der Gegenstand steht am Bildrand hinter
    einem Finger, und der verdeckt den Tisch um ihn herum. Ohne den fehlt das Maß für das Rauschen. Die Messung stürzte hier ab, und
    eine Schachtel läge von hier aus gemessen 11 mm daneben."""
    x, y = spot(real, 0.26, -0.05)
    cam = np.vstack([SIDEWAYS, [0.0, 0.0, 0.0, 1.0]])
    depth = tiefe.render(tiefe.averaged(real.camera, 3), cam, real.fixed + real.objects([(kind, 'ziel', x, y, yaw)]),
                         rng=np.random.default_rng(1), gripper=real.gripper_depth())
    pts = real.camera.points(real.trim(depth, cam)) @ cam[:3, :3].T + cam[:3, 3]
    fingers = real.gripper_filter(cam @ np.linalg.inv(real.arm.camera_nominal))
    r = messen.measure(pts, (x, y), kind, real.cfg, fingers, real.scene.table_top_z, hint_error=0.005, sure=True)
    assert not r.ok and r.reason == 'kein Tisch daneben zu sehen'
    assert r.table_z == pytest.approx(real.scene.table_top_z, abs=0.003), 'die Fläche selbst sieht er weiter weg sehr wohl'


def test_one_bad_image_does_not_move_the_result():
    """Ein Bild aus der Fahrt zieht weder Lage noch Maße noch Tischhöhe mit, wenn zwei gute dabei sind."""
    def measured(x, table):
        return messen.Measurement(True, '', np.array([x, -0.1, table]), 0.115, 0.065, 0.065, table_z=table)
    result = messen.median_of([measured(0.62, -0.520), measured(0.401, -0.307), measured(0.400, -0.306)])
    assert result.table_z == pytest.approx(-0.307)
    assert result.center == pytest.approx([0.401, -0.1, -0.307])


def test_gripper_points_are_filtered(world):
    x, y = spot(world)
    cam = look(world, x, y)
    _, pts, link6 = world.view(cam, [], np.random.default_rng(2))
    on_gripper = world.gripper_filter(link6)(pts)
    assert on_gripper.sum() > 1000, 'die Finger sind im Bild'
    rest = pts[~on_gripper]
    near = rest[np.linalg.norm(rest - cam[:3, 3], axis=1) < 0.4]       # weiter hinten streut die Tiefe um Zentimeter
    assert np.all(near[:, 2] < world.scene.table_top_z + 0.01), 'ohne Finger bleibt nur der Tisch'


@pytest.mark.parametrize('dx, y', [(0.10, 0.08), (0.12, -0.02), (0.24, -0.20), (0.26, 0.10)])
def test_a_free_view_is_found_near_the_shoulder_and_far_out(world, dx, y):
    x, y = spot(world, dx, y)
    target = np.array([x, y, world.scene.table_top_z + 0.06])
    unknown = blick.unknown_volume((x, y), world.scene.table_top_z)
    q, (distance, down, side) = blick.find_view(world, target, blick.FIRST_LOOK, extra=[unknown])
    assert q is not None
    assert np.all(q >= world.arm.lower) and np.all(q <= world.arm.upper)
    cam = world.arm.camera(q)
    to_target = target - cam[:3, 3]
    assert np.linalg.norm(to_target) == pytest.approx(distance, abs=0.002)
    assert math.degrees(math.acos(np.clip(cam[:3, 2] @ to_target / np.linalg.norm(to_target), -1, 1))) < 0.5


def test_a_small_rest_of_the_table_does_not_tilt_towards_the_board_beside_it():
    """Frei angepasst kippte die Ebene dort um 1,6 Grad, und die Fläche schien 1 bis 3 cm tiefer zu liegen."""
    rng, oben = np.random.default_rng(4), -0.31
    rest = np.column_stack([rng.uniform(0.40, 0.46, 9000), rng.uniform(-0.2, 0.0, 9000), rng.normal(oben, 0.001, 9000)])
    brett = np.column_stack([rng.uniform(0.46, 0.60, 5000), rng.uniform(-0.2, 0.0, 5000), rng.normal(oben + 0.007, 0.001, 5000)])
    dose = np.column_stack([rng.uniform(0.47, 0.52, 800), rng.uniform(-0.12, -0.07, 800), rng.normal(oben + 0.115, 0.001, 800)])
    m = messen.measure(np.vstack([rest, brett, dose]), (0.495, -0.095), 'dose', kuenstlich.World().cfg, z_guess=oben + 0.004)
    assert m.table_z == pytest.approx(oben, abs=0.001) and m.height == pytest.approx(0.115, abs=0.002)
    n, off = messen.table_plane(np.vstack([rest, brett]), oben + 0.004)
    assert n[2] == 1.0 and off == pytest.approx(oben, abs=0.001)


def test_a_tilted_table_is_measured_at_the_object_not_below_the_shoulder():
    rng, neig = np.random.default_rng(5), math.radians(0.6)
    xy = rng.uniform((0.3, -0.4), (0.8, 0.3), (40000, 2))
    platte = np.column_stack([xy, -0.30 + math.tan(neig) * (xy[:, 0] - 0.5) + rng.normal(0, 0.001, len(xy))])
    dose = np.column_stack([rng.uniform(0.6, 0.65, 800), rng.uniform(-0.12, -0.07, 800), rng.normal(-0.185, 0.001, 800)])
    m = messen.measure(np.vstack([platte, dose]), (0.62, -0.09), 'dose', kuenstlich.World().cfg, z_guess=-0.302)
    assert m.table_z == pytest.approx(-0.30 + math.tan(neig) * (m.center[0] - 0.5), abs=0.001) and m.center[2] == m.table_z


def test_a_large_plate_is_not_taken_for_the_table(world):
    """Der Teller füllt den größten Teil des Bilds und ist 17 mm hoch. Die Höhe des Tischs ist vorher auf 1 cm bekannt."""
    x, y = spot(world)
    oben = world.scene.table_top_z
    teller = tiefe.Cylinder('teller', x + 0.02, y, oben, 0.14, 0.017)
    _, pts, _ = world.view(look(world, x + 0.02, y, distance=0.15, down=85), [teller], np.random.default_rng(2))
    wide, near = messen.table_plane(pts), messen.table_plane(pts, oben + 0.004)
    assert wide[1] == pytest.approx(oben + 0.017, abs=0.002)
    assert near[1] == pytest.approx(oben, abs=0.002)
    # Liegt der Tisch wirklich woanders, wird er auch dort gefunden
    assert messen.table_plane(pts[pts[:, 2] < oben + 0.008], oben - 0.03)[1] == pytest.approx(oben, abs=0.002)
