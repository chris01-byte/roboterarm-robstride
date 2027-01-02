"""Prüft Prüfszene, Griffe und die unabhängige Kollisionsprüfung. Braucht xacro und numpy, kein ROS."""
import dataclasses
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import xacro

from roboterarm_planning import griff, griffablauf, koerper, szene
from roboterarm_planning.griffablauf import LIMIT_MARGIN, clear_of_limits
from roboterarm_planning.pruefung import ArmGeometry, check_path, clearances, held_surface, too_near

SRC = Path(__file__).resolve().parents[2]
DESC = SRC / 'roboterarm_description'
JOINTS = [f'arm_j{i}' for i in range(1, 7)]
TRAGEN = (0, 0, 0, 90, 90, 0)
TRAGEN_AM_TISCH = (-55, 88, 134, 107, 161, 41)    # SRDF tragen_am_tisch, contracts/gelenke.md


@pytest.fixture(scope='module')
def geometry():
    urdf = xacro.process_file(str(DESC / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
    return ArmGeometry(urdf, DESC / 'meshes' / 'visual')


@pytest.fixture(scope='module')
def scene():
    return szene.load()


def deg(*v):
    return [math.radians(x) for x in v]


def test_scene_layout(scene):
    names = [b.name for b in scene.obstacles]
    assert names[-2:] == ['tisch', 'boden'] and 'koerper_saeule' in names
    assert scene.floor_z == pytest.approx(-1.057)
    assert scene.table_top_z == pytest.approx(0.75 - 1.057)
    column = next(b for b in scene.obstacles if b.name == 'koerper_saeule')
    assert column.center[1] - column.size[1] / 2 == pytest.approx(0.085), 'Säule 85 mm neben der J1-Achse'
    assert scene.contains([[0.5, 0.0, scene.table_top_z - 0.01]])[0]
    assert not scene.contains([[0.5, 0.0, scene.table_top_z + 0.01]])[0]


def housing_only(scene):
    h = next(b for b in scene.obstacles if b.name == 'koerper_l2_gehaeuse')
    return szene.Scene(scene.floor_z, scene.table_top_z, scene.table_front_x, (h,), scene.objects)


def test_the_l2_housing_sits_in_front_of_the_tower(scene):
    """Unitree L2 an der Stirn (HomeMy, Entscheidung vom 20.12.2026): Quader um Gehäuse und Kuppel."""
    names = [b.name for b in scene.obstacles]
    assert names.index('koerper_l2_gehaeuse') < names.index('tisch')
    h = next(b for b in scene.obstacles if b.name == 'koerper_l2_gehaeuse')
    assert h.center[0] + h.size[0] / 2 == pytest.approx(0.215), 'ragt bis 0,215 m vor die Robotermitte'
    assert h.center[1] == pytest.approx(0.26), 'mittig vor dem Turm'
    assert h.center[2] - h.size[2] / 2 == pytest.approx(0.915 - 1.057)
    assert scene.contains([[0.20, 0.26, 0.96 - 1.057]])[0]
    assert not scene.contains([[0.23, 0.26, 0.96 - 1.057]])[0]
    low = szene.load(hub=0.25)
    lh = next(b for b in low.obstacles if b.name == 'koerper_l2_gehaeuse')
    assert lh.center[2] == pytest.approx(h.center[2] + 0.25), 'der Hub senkt den Arm, das Gehäuse bleibt am Turm'


@pytest.mark.parametrize('pose', [(0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 90, 0), (0, 0, 0, 90, 90, 0),
                                  (0, 35, 0, 90, 90, -20), TRAGEN_AM_TISCH])
def test_fixed_poses_keep_3_cm_from_the_l2_housing(geometry, scene, pose):
    """Ruhe, Kamera vorn, Tragen, Bereit und Tragen am Tisch."""
    assert check_path(geometry, housing_only(scene), JOINTS, [deg(*pose)], margin=0.03) is None


def test_check_finds_the_arm_in_the_l2_housing(geometry, scene):
    hit = check_path(geometry, housing_only(scene), JOINTS, [deg(5, 80, 110, 60, 115, 80)])
    assert hit is not None and hit[2] == 'koerper_l2_gehaeuse'


def test_lowering_the_lift_moves_the_scene_up(scene):
    low = szene.load(hub=0.1)
    assert low.table_top_z == pytest.approx(scene.table_top_z + 0.1)


def test_objects_stand_on_the_table(scene):
    can = scene.place('dose', 'dose_1', 0.4, 0.0)
    assert can.center[2] - can.height / 2 == pytest.approx(scene.table_top_z)
    box = scene.place('schachtel', 's', 0.4, 0.0)
    assert box.size == (0.04, 0.06, 0.10)


def test_grasp_frame():
    """Greifrichtung z, Backen entlang y, Kamera oben."""
    g = griff.candidates((0.4, 0.0), -0.25)[0]
    assert (g.yaw_deg, g.pitch_deg) == (0, 0)
    assert g.rotation[:, 2] == pytest.approx([1, 0, 0])
    assert g.rotation[:, 0] == pytest.approx([0, 0, 1]), 'Kamera oben'
    assert abs(g.rotation[2, 1]) < 1e-12, 'Backen schließen waagrecht'
    assert np.linalg.det(g.rotation) == pytest.approx(1)
    assert g.pre == pytest.approx((0.3, 0.0, -0.25))
    assert g.lift == pytest.approx((0.4, 0.0, -0.2))


@pytest.mark.parametrize('turned', range(0, 180, 15))
@pytest.mark.parametrize('center', [(0.37, -0.25), (0.44, 0.05), (0.58, -0.05)])
def test_box_grasps_lie_flat_on_a_side(center, turned):
    """Wie auch immer die Schachtel steht: Erst kommen alle Griffe mit waagrechter Hand, zuerst flach an eine Seite, danach
    immer schrägere bis über Eck. side nennt die Seite, width den Platz, den sie zwischen den Backen braucht."""
    yaw, width, length = math.radians(turned), 0.040, 0.060
    long_side = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    grasps = griff.box_candidates(center, -0.25, yaw, width, length)
    skews = []
    for g in grasps:
        to_long = math.degrees(math.acos(min(1.0, abs(float(g.rotation[:, 1] @ long_side)))))     # Backenachse zur langen Seite
        skew = 90.0 - to_long if g.side == width else to_long
        depth = length if g.side == width else width
        skews.append(round(skew, 3))
        assert skew <= 45.0 + 1e-3
        assert g.width == pytest.approx(g.side * math.cos(math.radians(skew)) + depth * math.sin(math.radians(skew)), abs=1e-5)
        assert abs(g.yaw_deg) <= griff.BOX_TURN_MAX_DEG and g.width + 0.010 < 0.085, 'passt mit 5 mm Luft je Seite hinein'
        assert g.position == pytest.approx((*center, -0.25)) and np.linalg.det(g.rotation) == pytest.approx(1.0)
    assert [g.pitch_deg for g in grasps] == sorted(g.pitch_deg for g in grasps) and grasps[0].pitch_deg == 0
    short = [math.dist(g.position, g.pre) < griff.PRE_GRASP - 1e-6 for g in grasps]
    assert any(short) == (math.hypot(*center) < griff.NAH), 'nah an der Schulter dieselben Griffe noch einmal mit kürzerem Weg'
    for pitch in griff.PITCH_STEPS_DEG:
        for way in set(short):
            same = [s for g, s, k in zip(grasps, skews, short) if g.pitch_deg == pitch and k == way]
            assert same == sorted(same) and same[0] == pytest.approx(0.0, abs=1e-3)
    grasps, skews = zip(*[(g, s) for g, s, k in zip(grasps, skews, short) if not k])
    flat = [abs(g.yaw_deg) for g, s in zip(grasps, skews) if s < 1e-3 and g.pitch_deg == 0]
    assert flat == sorted(flat) and flat[0] <= 45.0 + 1e-6

    # Alle 5° gibt es eine Richtung, über den ganzen Bereich der Hand, und keine doppelt
    directions = sorted(g.yaw_deg for g in grasps if g.pitch_deg == 0)
    assert np.diff(directions) == pytest.approx(griff.BOX_SKEW_STEP_DEG, abs=1e-6)
    assert directions[0] < -55.0 and directions[-1] > 55.0


def test_a_box_is_gripped_only_where_the_jaws_open_wide_enough():
    """Bis zum 31.12.2026 bot er auch Griffe über Seiten an, für die der Greifer nicht weit genug aufgeht."""
    schmal = griff.box_candidates((0.44, 0.0), -0.25, 0.3, 0.060, 0.100)
    assert schmal and {g.side for g in schmal} == {0.060} and max(g.width for g in schmal) <= griff.GREIFBAR < griff.GANZ_OFFEN
    assert griff.box_candidates((0.44, 0.0), -0.25, 0.3, 0.095, 0.107) == []


@pytest.mark.parametrize('height, expected', [(0.115, 0.06), (0.095, 0.06), (0.100, 0.06), (0.070, 0.045), (0.04, 0.03)])
def test_grip_height_stays_high_but_below_the_top(height, expected):
    assert griff.grip_height(height) == pytest.approx(expected)


@pytest.mark.parametrize('body', [szene.Box('tisch', (0.5, 0.0, -0.4), (0.5, 1.2, 0.04)),
                                  szene.Cylinder('ziel', (0.4, 0.1, -0.3), 0.03, 0.1)])
def test_a_grown_body_holds_exactly_what_is_nearer_than_the_margin(body):
    big = szene.grown(body, 0.010)
    assert big.name == f'luft_{body.name}' and big.center == body.center
    points = np.array(body.center) + np.random.default_rng(1).uniform(-0.35, 0.35, (20000, 3))
    points = np.vstack([points, np.array(body.center) + np.random.default_rng(2).uniform(-0.07, 0.07, (20000, 3))])
    assert big.contains(points).any() and (big.contains(points) == body.contains(points, 0.010)).all()


def test_clearance_is_the_distance_to_the_nearest_body(geometry, scene):
    """Bereit über dem Tisch: Bei Gliedern, die ganz über der Platte stehen, ist es die Höhe ihres tiefsten Punkts."""
    q, skip = deg(0, 35, 0, 90, 90, -20), fixed_to_body(scene)
    found = clearances(geometry, scene, JOINTS, q, 0.25, skip=skip)
    height = {link: pts[:, 2].min() - scene.table_top_z for link, pts in geometry.world_points(dict(zip(JOINTS, q))).items()
              if pts[:, 0].min() > scene.table_front_x}
    assert 'arm_link6' in height
    for link, h in height.items():
        assert found[link, 'tisch'] == pytest.approx(h, abs=1e-6)
    nearest = min(found.values())
    assert nearest > 0.010 and clearances(geometry, scene, JOINTS, q, nearest - 1e-4, skip=skip) == {}


def test_a_path_that_shaves_the_table_is_too_near(geometry, scene):
    """Frei, aber zu knapp: check_path lässt die Bahn durch, too_near nennt Glied, Tisch und Abstand."""
    skip, high = fixed_to_body(scene), deg(0, 35, 0, 95, 90, -20)
    gap = {j: clearances(geometry, scene, JOINTS, deg(0, 35, 0, j, 90, -20), 0.2, skip=skip) for j in range(60, 96)}
    table = {j: min(d for (_, body), d in g.items() if body == 'tisch') for j, g in gap.items()}
    low = min((j for j in table if 0.001 < table[j] < 0.009), key=lambda j: table[j])
    path = [high, deg(0, 35, 0, low, 90, -20), high]
    assert check_path(geometry, scene, JOINTS, path, skip=skip) is None
    link, body, distance = too_near(geometry, scene, JOINTS, path, 0.010, skip=skip)
    assert body == 'tisch' and distance == pytest.approx(table[low], abs=5e-4)
    assert too_near(geometry, scene, JOINTS, path, distance / 2, skip=skip) is None
    ends_low = [high, deg(0, 35, 0, low, 90, -20)]
    assert too_near(geometry, scene, JOINTS, ends_low, 0.010, skip=skip) is None, 'so nah wie das Ziel selbst ist erlaubt'


def test_round_objects_leave_the_width_to_the_measurement():
    assert {(g.width, g.side) for g in griff.candidates((0.4, 0.0), -0.25)} == {(None, None)}


def test_grasp_candidates_tilt_down_and_turn():
    all_ = griff.candidates((0.4, 0.4), -0.25)
    assert len(all_) == len(griff.YAW_STEPS_DEG) * len(griff.PITCH_STEPS_DEG)
    tilted = next(g for g in all_ if g.pitch_deg == 40 and g.yaw_deg == 0)
    assert tilted.rotation[2, 2] == pytest.approx(-math.sin(math.radians(40)))
    assert tilted.rotation[:, 2][:2] / np.linalg.norm(tilted.rotation[:, 2][:2]) == pytest.approx(
        [math.sqrt(0.5), math.sqrt(0.5)])
    for g in all_:
        assert g.rotation[2, 0] > 0, 'Kamera nie unter dem Greifer'


def test_close_to_the_shoulder_a_shorter_approach_helps_out():
    """Dort fehlt manchmal der Platz für 10 cm. Der lange Weg geht vor, aber waagrecht mit kurzem Weg ist besser als geneigt:
    Sonst hängt der Gegenstand in „Tragen am Tisch“ schief. Weiter weg gibt es nur den langen."""
    def wie(center):
        return [(g.pitch_deg, round(math.dist(g.position, g.pre), 3)) for g in griff.candidates(center, -0.25)]
    turns, tilts = len(griff.YAW_STEPS_DEG), griff.PITCH_STEPS_DEG
    assert wie((0.40, -0.05)) == [(p, way) for p in tilts for way in (0.10, 0.08) for _ in range(turns)]
    assert wie((0.46, 0.0)) == [(p, 0.10) for p in tilts for _ in range(turns)]


class EngerPlaner:
    """Statt MoveIt: Jeder Griff ist erreichbar, aber 10 cm davor ist kein Platz."""
    limits = [-3.0] * 6, [3.0] * 6

    def ik_solution(self, position, quaternion, seed=None, avoid_collisions=True):
        if avoid_collisions and math.dist(position, self.griff) > 0.09:
            return None
        self.griff = self.griff if avoid_collisions else position
        return [0.5] * 6

    def joints(self, goal, start=None):
        return SimpleNamespace(ok=True, end=goal), None

    def pose(self, position, quaternion, start=None, linear=False):
        return SimpleNamespace(ok=True, end=[0.5] * 6)

    def allow(self, *args, **mehr):
        pass
    attach = detach = allow


def test_the_planner_takes_the_shorter_approach_where_the_long_one_does_not_fit():
    """Beide Wege enden in derselben Griffstellung. Der kurze galt deshalb zuerst als schon ausprobiert (25.12.2026)."""
    out = griffablauf.plan_grasp(EngerPlaner(), 'dose', (0.38, -0.01), -0.2, [0.0] * 6)
    assert out.ok and math.dist(out.grasp.position, out.grasp.pre) == pytest.approx(0.08) and out.grasp.pitch_deg == 0
    assert not griffablauf.plan_grasp(EngerPlaner(), 'dose', (0.50, -0.01), -0.2, [0.0] * 6).ok


def test_another_table_than_the_one_in_the_file(monkeypatch):
    """So steht der Tisch nach der Anfahrt des HomeMy: für einen Aufruf oder für alle Prozesse."""
    fest = szene.load()
    for anders in (szene.load(tisch=(0.28, 0.72)), monkeypatch.setenv(szene.TISCH_ENV, '0.28 0.72') or szene.load()):
        assert anders.table_front_x == 0.28 and anders.table_top_z == pytest.approx(fest.table_top_z - 0.03)
        tisch = next(b for b in anders.obstacles if b.name == 'tisch')
        assert tisch.center[0] - tisch.size[0] / 2 == pytest.approx(0.28)
        assert tisch.center[2] + tisch.size[2] / 2 == pytest.approx(anders.table_top_z)
        assert [b for b in anders.obstacles if b.name != 'tisch'] == [b for b in fest.obstacles if b.name != 'tisch']
    monkeypatch.setenv(szene.TISCH_ENV, '0.28')
    with pytest.raises(ValueError):
        szene.load()


def test_quaternion_roundtrip():
    for g in griff.candidates((0.3, -0.2), -0.25):
        x, y, z, w = g.quaternion
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        assert r == pytest.approx(g.rotation, abs=1e-9)


def test_rest_pose_is_free_at_the_top_lift_position(geometry, scene):
    assert check_path(geometry, scene, [f'arm_j{i}' for i in range(1, 7)], [deg(0, 0, 0, 0, 0, 0)]) is None


def test_rest_pose_touches_the_body_when_the_lift_goes_far_down(geometry):
    hit = check_path(geometry, szene.load(hub=0.15), JOINTS, [deg(0, 0, 0, 0, 0, 0)])
    assert hit is not None and hit[2].startswith('koerper_'), hit


def test_check_finds_a_sweep_through_the_table(geometry, scene):
    """Gerade Gelenkfahrt von Ruhe nach Bereit schwenkt den Unterarm durch die Tischplatte."""
    hit = check_path(geometry, scene, JOINTS, [deg(0, 0, 0, 0, 0, 0), deg(0, 35, 0, 90, 90, -20)])
    assert hit is not None and hit[2] == 'tisch', hit


def test_check_respects_allowed_contacts(geometry, scene):
    can = scene.place('dose', 'dose', 0.25, 0.0)
    q = deg(0, 0, 0, 0, 0, 0)
    assert check_path(geometry, scene, JOINTS, [q], extra=[szene.Cylinder('nah', (0.0, 0.0, -0.69), 0.05, 0.04)]) is not None
    assert check_path(geometry, scene, JOINTS, [q], extra=[szene.Cylinder('nah', (0.0, 0.0, -0.69), 0.05, 0.04)],
                      skip={('arm_link6', 'nah')}) is None
    assert can.name == 'dose'


def fixed_to_body(scene):
    """Der Fuß des Arms sitzt am Rumpf; er zählt nicht als Annäherung."""
    return {('arm_base_link', b.name) for b in scene.obstacles}


def held(scene, kind):
    """Gegenstand am Greifpunkt, gegriffen wie im Ablauf: 6 cm über seinem Boden, ein niedriger tiefer."""
    o = scene.objects[kind]
    if o['form'] == 'zylinder':
        body = szene.Cylinder(kind, (0, 0, 0), o['durchmesser'] / 2, o['hoehe'])
    else:
        body = szene.Box(kind, (0, 0, 0), (o['tiefe'], o['breite'], o['hoehe']))
    return [('arm_grasp_point', 'last', held_surface(body, griff.grip_height(o['hoehe'])))]


@pytest.mark.parametrize('pitch', [0, 20, 40])
def test_the_held_object_hangs_as_it_stood_when_the_gripper_tilted(pitch):
    """Mit geneigter Hand gegriffen: Aus Sicht des Greifers hängt der Gegenstand schief, am Griff selbst steht er senkrecht."""
    can, below = szene.Cylinder('dose', (0, 0, 0), 0.0325, 0.115), 0.06
    rotation = griff.grasp_rotation(math.radians(25), math.radians(pitch))
    points = held_surface(can, below, pitch=math.radians(pitch)) @ rotation.T            # wie er auf dem Tisch steht
    assert points[:, 2].min() == pytest.approx(-below, abs=1e-9) and points[:, 2].max() == pytest.approx(0.055, abs=1e-9)
    assert np.hypot(points[:, 0], points[:, 1]).max() == pytest.approx(can.radius, abs=1e-9)


def back_off(scene, dx):
    """Die Szene, nachdem der Roboter dx gerade zurückgefahren ist: der Tisch steht dx weiter weg."""
    obstacles = tuple(dataclasses.replace(b, center=(b.center[0] + dx, *b.center[1:])) if b.name == 'tisch' else b
                      for b in scene.obstacles)
    return dataclasses.replace(scene, table_front_x=scene.table_front_x + dx, obstacles=obstacles)


def test_carry_at_the_table_holds_the_object_upright_14_cm_above_the_table(geometry, scene):
    r, t = geometry.poses(dict(zip(JOINTS, deg(*TRAGEN_AM_TISCH))))['arm_grasp_point']
    assert t[2] - scene.table_top_z == pytest.approx(0.142, abs=0.002)
    assert r[:, 0] @ [0, 0, 1] > math.cos(math.radians(2)), 'Kameraseite oben, der Gegenstand steht aufrecht'
    assert 0.0 < t[1] < 0.26, 'innerhalb der Schulterlinie, zur Robotermitte hin'


@pytest.mark.parametrize('kind', ['dose', 'becher', 'schachtel'])
def test_carry_at_the_table_keeps_3_cm_with_the_held_object(geometry, scene, kind):
    q = deg(*TRAGEN_AM_TISCH)
    assert check_path(geometry, scene, JOINTS, [q], skip=fixed_to_body(scene), attached=held(scene, kind),
                      margin=0.03) is None
    gaps = clearances(geometry, scene, JOINTS, q, 0.2, skip=fixed_to_body(scene), attached=held(scene, kind))
    assert min(d for (_, body), d in gaps.items() if body == 'tisch') == pytest.approx(0.0818, abs=0.0005), 'laut Vertrag mindestens 8 cm'
    assert min(d for (_, body), d in gaps.items() if body.startswith('koerper')) == pytest.approx(0.0354, abs=0.0005)


def test_carry_at_the_table_keeps_the_arm_off_the_can(geometry, scene):
    """Nur der Greifer hält die Dose; die übrigen Glieder bleiben 1 cm weg."""
    q = deg(*TRAGEN_AM_TISCH)
    _, t = geometry.poses(dict(zip(JOINTS, q)))['arm_grasp_point']
    can = szene.Cylinder('dose', (t[0], t[1], t[2] + 0.115 / 2 - griff.grip_height(0.115)), 0.0325, 0.115)
    empty = szene.Scene(scene.floor_z, scene.table_top_z, scene.table_front_x, (), scene.objects)
    assert check_path(geometry, empty, JOINTS, [q], extra=[can], skip={('arm_link6', 'dose')}, margin=0.01) is None
    hit = check_path(geometry, empty, JOINTS, [q], extra=[can])
    assert hit is not None and hit[1] == 'arm_link6', 'die Dose sitzt im Greifer'


def test_carry_at_the_table_allows_the_lift_4_cm_lower(geometry):
    """Regel: Tischplatte mindestens 0,26 m unter arm_base_link. Gleichwertig: Tisch bis 0,79 m bei Hub ganz oben."""
    q = deg(*TRAGEN_AM_TISCH)
    low = szene.load(hub=0.04)
    assert check_path(geometry, low, JOINTS, [q], skip=fixed_to_body(low), attached=held(low, 'dose'),
                      margin=0.03) is None
    lower = szene.load(hub=0.08)
    hit = check_path(geometry, lower, JOINTS, [q], skip=fixed_to_body(lower), attached=held(lower, 'dose'),
                     margin=0.03)
    assert hit is not None and hit[2] == 'tisch', 'noch tiefer kommt der Gegenstand der Platte zu nahe'


def test_tragen_only_after_backing_off_22_cm(geometry, scene):
    """Nach Tragen erst, wenn der Roboter 0,22 m zurückgefahren ist: J1-Achse 0,47 m vor der Tischkante."""
    path = [deg(*TRAGEN_AM_TISCH), deg(*TRAGEN)]
    far = back_off(scene, 0.22)
    assert check_path(geometry, far, JOINTS, path, skip=fixed_to_body(far), attached=held(far, 'dose'),
                      margin=0.03) is None
    near = back_off(scene, 0.16)
    hit = check_path(geometry, near, JOINTS, path, skip=fixed_to_body(near), attached=held(near, 'dose'),
                     margin=0.03)
    assert hit is not None and hit[2] == 'tisch'


def test_check_carries_a_held_body_with_the_gripper(geometry, scene):
    """Ein gehaltener Körper wandert mit dem Greifer und wird unter seinem Namen gemeldet."""
    q = deg(*TRAGEN_AM_TISCH)
    stick = [('arm_grasp_point', 'stange', held_surface(szene.Box('stange', (0, 0, 0), (0.01, 0.01, 0.30)), 0.29))]
    assert check_path(geometry, scene, JOINTS, [q], skip=fixed_to_body(scene)) is None
    hit = check_path(geometry, scene, JOINTS, [q], skip=fixed_to_body(scene), attached=stick)
    assert hit is not None and hit[1:3] == ('stange', 'tisch')
    assert check_path(geometry, scene, JOINTS, [q], skip=fixed_to_body(scene) | {('stange', 'tisch')},
                      attached=stick) is None


def test_pre_grasp_keeps_room_for_the_sag_correction():
    """Am Vorgriff wird gegen den Durchhang nachgestellt, in der Simulation um bis zu 0,6°. Soll plus Durchhang
    muss innerhalb der Grenze bleiben, sonst lehnt MoveIt ab (A3: Becher-Platz 2, J4 auf 118°)."""
    import xml.etree.ElementTree as ET
    root = ET.fromstring(xacro.process_file(str(DESC / 'urdf' / 'roboterarm.urdf.xacro')).toxml())
    limit = {j.get('name'): j.find('limit') for j in root.iter('joint')}
    lower = np.array([float(limit[n].get('lower')) for n in JOINTS])
    upper = np.array([float(limit[n].get('upper')) for n in JOINTS])
    middle, sag = (lower + upper) / 2, math.radians(0.6)
    for i in range(6):
        for edge, inward in ((upper[i], -1), (lower[i], +1)):
            q = middle.copy()
            q[i] = edge
            assert not clear_of_limits(q, (lower, upper)), JOINTS[i]
            q[i] = edge + inward * (LIMIT_MARGIN - math.radians(0.1))
            assert not clear_of_limits(q, (lower, upper)), JOINTS[i]
            q[i] = edge + inward * (LIMIT_MARGIN + math.radians(0.1))
            assert clear_of_limits(q, (lower, upper)), JOINTS[i]
            assert lower[i] <= q[i] - inward * sag <= upper[i]      # Nachstellen nach außen bleibt drin


# ---- Körpermodell (A9, contracts/koerpermodell.md) -------------------------------------------

# Hindernisse der Prüfszene, bevor der Körper in ein Körpermodell umzog: Mitte und Größe im Armrahmen, Hub 0
BEFORE = {
    'sockel': ((0.0, 0.26, -0.937), (0.4, 0.5, 0.24)), 'glocke_1': ((0.0, 0.26, -0.797), (0.4, 0.5, 0.04)),
    'glocke_2': ((0.0, 0.26, -0.757), (0.4, 0.483, 0.04)), 'glocke_3': ((0.0, 0.26, -0.717), (0.4, 0.4458, 0.04)),
    'glocke_4': ((0.0, 0.26, -0.677), (0.4, 0.4018, 0.04)), 'glocke_5': ((0.0, 0.26, -0.637), (0.4, 0.365, 0.04)),
    'glocke_6': ((0.0, 0.26, -0.577), (0.4, 0.35, 0.08)), 'saeule': ((0.0, 0.26, -0.172), (0.276, 0.35, 0.73)),
    'l2_gehaeuse': ((0.1725, 0.26, -0.097), (0.085, 0.09, 0.09)),
}


def test_the_example_body_model_gives_the_scene_of_before(scene):
    body = {b.name: b for b in scene.obstacles if b.name.startswith('koerper_')}
    assert list(body) == ['koerper_' + n for n in BEFORE]
    for name, (center, size) in BEFORE.items():
        assert body['koerper_' + name].center == pytest.approx(center, abs=1e-9), name
        assert body['koerper_' + name].size == pytest.approx(size, abs=1e-9), name


def model(**change):
    raw = {'format': 1, 'roboter': 'Probe', 'hubweg': 0.2,
           'arme': {'rechts': {'fuss': [0.0, -0.26, 1.0]}, 'links': {'fuss': [0.0, 0.26, 1.0], 'gespiegelt': True}},
           'koerper': [{'name': 'turm', 'von': [-0.1, -0.15, 0.0], 'bis': [0.1, 0.15, 1.2]},
                       {'name': 'arm_rechts_ruhe', 'von': [-0.05, -0.31, 0.35], 'bis': [0.05, -0.18, 1.1],
                        'gehoert_zu': 'rechts', 'mit_hub': True},
                       {'name': 'arm_links_ruhe', 'von': [-0.05, 0.18, 0.35], 'bis': [0.05, 0.31, 1.1],
                        'gehoert_zu': 'links', 'mit_hub': True}]}
    raw.update(change)
    return raw


def test_each_arm_sees_the_body_and_the_other_arm_but_not_itself():
    m = koerper.parse(model())
    right = dict((n, (c, s)) for n, c, s in m.hindernisse('rechts'))
    left = dict((n, (c, s)) for n, c, s in m.hindernisse('links'))
    assert set(right) == {'koerper_turm', 'koerper_arm_links_ruhe'}
    assert set(left) == {'koerper_turm', 'koerper_arm_rechts_ruhe'}
    assert right['koerper_turm'][0] == pytest.approx((0.0, 0.26, -0.4)), 'die Robotermitte liegt links vom rechten Arm'
    assert left['koerper_turm'][0] == pytest.approx((0.0, 0.26, -0.4)), 'gespiegelt: auch für den linken Arm bei +y'
    for a, b in zip(left['koerper_arm_rechts_ruhe'], right['koerper_arm_links_ruhe']):
        assert a == pytest.approx(b), 'der Roboter ist symmetrisch'


def test_the_lift_lowers_the_arms_and_what_moves_with_them():
    m = koerper.parse(model())
    up = dict((n, c) for n, c, s in m.hindernisse('rechts', 0.0))
    down = dict((n, c) for n, c, s in m.hindernisse('rechts', 0.2))
    assert down['koerper_turm'][2] == pytest.approx(up['koerper_turm'][2] + 0.2), 'der Körper bleibt, der Arm sinkt'
    assert down['koerper_arm_links_ruhe'] == pytest.approx(up['koerper_arm_links_ruhe']), 'der andere Arm sinkt mit'
    with pytest.raises(ValueError, match='Hub'):
        m.hindernisse('rechts', 0.25)


@pytest.mark.parametrize('change, problem', [
    ({'farbe': 'rot'}, 'unbekannte Schlüssel'),
    ({'format': 2}, 'format'),
    ({'roboter': ''}, 'roboter'),
    ({'hubweg': -0.1}, 'hubweg'),
    ({'arme': {'rechts': {'fuss': [0.0, -0.26]}}}, '3 Zahlen'),
    ({'arme': {'rechts': {'fuss': [0.0, -0.26, 1.0], 'gespiegelt': 'ja'}}}, 'gespiegelt'),
    ({'koerper': [{'name': 'turm', 'von': [0.1, -0.1, 0.0], 'bis': [0.1, 0.1, 1.0]}]}, 'kleiner'),
    ({'koerper': [{'name': 'a', 'von': [0, 0, 0], 'bis': [0.1, 0.1, 0.1]},
                  {'name': 'a', 'von': [0, 0, 0.2], 'bis': [0.1, 0.1, 0.3]}]}, 'doppelt'),
    ({'koerper': [{'name': 'turm-1', 'von': [0, 0, 0], 'bis': [0.1, 0.1, 0.1]}]}, 'name'),
    ({'koerper': [{'name': 'a', 'von': [0, 0, 0], 'bis': [0.1, 0.1, 0.1], 'gehoert_zu': 'mitte'}]}, 'gehoert_zu'),
    ({'koerper': [{'name': 'kasten', 'von': [-0.1, -0.4, 0.9], 'bis': [0.1, 0.0, 1.1]}]}, 'Fuß'),
])
def test_a_faulty_body_model_is_refused(change, problem):
    with pytest.raises(ValueError, match=problem):
        koerper.parse(model(**change))


def test_a_given_body_model_never_falls_back_to_the_example(tmp_path, monkeypatch):
    with pytest.raises(FileNotFoundError):
        szene.load(koerper=tmp_path / 'fehlt.yaml')
    monkeypatch.setenv('ROBOTERARM_KOERPER', str(tmp_path / 'fehlt.yaml'))
    with pytest.raises(FileNotFoundError):
        szene.load()


def test_the_body_model_can_come_from_the_environment(tmp_path, monkeypatch):
    import yaml
    path = tmp_path / 'probe.yaml'
    path.write_text(yaml.safe_dump(model(arme={'rechts': {'fuss': [0.0, -0.26, 1.0]}},
                                         koerper=[{'name': 'probe', 'von': [-0.1, -0.1, 0.0], 'bis': [0.1, 0.1, 0.5]}])))
    monkeypatch.setenv('ROBOTERARM_KOERPER', str(path))
    s = szene.load()
    assert [b.name for b in s.obstacles] == ['koerper_probe', 'tisch', 'boden']
    assert s.floor_z == pytest.approx(-1.0)


# ---- Prüfwerkzeug für ein Körpermodell (koerper_pruefen) ------------------------------------

BEISPIEL = SRC / 'roboterarm_planning' / 'config' / 'koerper_beispiel.yaml'


@pytest.fixture(scope='module')
def pruefer():
    from roboterarm_planning import koerper_pruefen
    koerper_pruefen._quellen()                  # Kalibrierlagen, Suchblick und Armgeometrie aus dem Quellbaum
    return koerper_pruefen


def test_the_checker_passes_the_example_and_leaves_the_environment_as_it_was(pruefer, monkeypatch):
    monkeypatch.delenv(szene.KOERPER_ENV, raising=False)
    bericht = pruefer.pruefen(BEISPIEL, arbeit=False)
    assert bericht['fehler'] == []
    assert len(bericht['gruppen']['feste Haltungen']) == 6
    assert len(bericht['gruppen']['Kalibrierlagen']) == 24
    assert not any('ruhe:' in h for h in bericht['hinweise']), 'die Ruhe hängt mit Absicht nah am Körper'
    for gruppe in bericht['gruppen'].values():
        assert all(z['umriss_mm'] > 0.0 for z in gruppe.values()), 'MoveIt plant alle Haltungen, auch mit offenem Greifer'
    assert szene.KOERPER_ENV not in os.environ


def test_the_checker_finds_a_body_part_in_the_way(pruefer, tmp_path, capsys):
    import yaml
    raw = yaml.safe_load(BEISPIEL.read_text(encoding='utf-8'))
    # gleich unter dem Fuß: dort steckt arm_link1 in jeder Haltung, der Fuß selbst bleibt draußen
    raw['koerper'].append({'name': 'im_weg', 'von': [-0.06, -0.32, 0.96], 'bis': [0.06, -0.20, 1.04]})
    path = tmp_path / 'im_weg.yaml'
    path.write_text(yaml.safe_dump(raw, allow_unicode=True), encoding='utf-8')
    assert pruefer.main([str(path), '--ohne-arbeit']) == 1
    out = capsys.readouterr().out
    assert 'FEHLER feste Haltungen, ruhe: arm_link1 berührt koerper_im_weg' in out


def test_the_checker_sees_the_open_gripper_like_moveit(geometry, pruefer, tmp_path, capsys):
    import yaml

    def pruefen(name, von, bis):
        raw = yaml.safe_load(BEISPIEL.read_text(encoding='utf-8'))
        raw['koerper'].append({'name': name, 'von': von, 'bis': bis})
        path = tmp_path / f'{name}.yaml'
        path.write_text(yaml.safe_dump(raw, allow_unicode=True), encoding='utf-8')
        assert pruefer.main([str(path), '--ohne-arbeit']) == 1
        return capsys.readouterr().out
    # vor den Fingern der hängenden Hand: dort sind nur die ganz offenen Finger, nicht die halb offenen
    assert 'FEHLER feste Haltungen, ruhe: arm_link6 berührt koerper_fingerweite' in \
        pruefen('fingerweite', [0.055, -0.27, 0.36], [0.065, -0.25, 0.40])
    # 6 mm unter den Fingerspitzen: Dort ist nur der einfache Körper, mit dem MoveIt plant
    spitze = np.array(szene.load().foot) + geometry.world_points(dict(zip(JOINTS, [0.0] * 6)))['arm_link6'].min(axis=0)
    out = pruefen('spitze', [0.02, -0.27, float(spitze[2]) - 0.008], [0.04, -0.25, float(spitze[2]) - 0.004])
    assert 'FEHLER feste Haltungen, ruhe: Umriss von arm_link6 berührt koerper_spitze' in out
    assert 'ruhe: arm_link6 berührt' not in out


def test_the_gripper_counts_half_open_and_fully_open(geometry):
    """Offen ist er außen 141 mm breit, halb offen reicht er 10 mm weiter vor. MoveIts Körper umschließen beides."""
    p = geometry.points['arm_link6']
    vorn = p[p[:, 2] < -0.170]
    assert np.ptp(p[p[:, 2] < -0.130][:, 0]) == pytest.approx(0.140, abs=0.002)
    assert np.ptp(vorn[vorn[:, 2] < -0.198][:, 0]) == pytest.approx(0.072, abs=0.003), 'ganz vorn nur halb offen'
    dazwischen = np.abs(vorn[:, 0])
    assert dazwischen.min() == pytest.approx(0.021, abs=0.001) and not np.any(np.abs(dazwischen - 0.0) < 0.020)
    drin = np.zeros(len(p), bool)
    for r, t, (kind, dim) in geometry.bodies['arm_link6']:
        drin |= np.all(np.abs((p - t) @ r) <= np.array(dim) / 2 + 2e-4, axis=1)
    assert drin.all()


@pytest.fixture(scope='module')
def body_gap(geometry, pruefer):
    """Kleinster Abstand der Kollisionskörper (Greifer offen, wie MoveIt) zum Beispielkörper, in m, Winkel in Grad."""
    boxen = pruefer.koerper_boxen(szene.load())
    punkte = pruefer.umriss(geometry)
    kugeln = pruefer._umkugel(punkte)
    return lambda *q: pruefer.naechster(geometry, punkte, boxen, deg(*q), kugeln)[0]


def test_from_rest_j4_lifts_first_and_then_j5_turns(body_gap):
    way = [(0, 0, 0, j4, 0, 0) for j4 in range(0, 51, 5)] + [(0, 0, 0, 50, j5, 0) for j5 in range(0, 91, 5)] + \
          [(0, 0, 0, j4, 90, 0) for j4 in range(50, 91, 5)]
    assert min(body_gap(*q) for q in way) >= 0.009, 'nirgends näher als in der Ruhe selbst (10 mm)'
    assert body_gap(0, 0, 0, 50, 90, 0) >= 0.015, 'in Kamera vorn; die Beispielglocke steht vorn bis x 0,20 m heraus'


def test_turning_j5_while_the_arm_hangs_would_touch_the_bell(body_gap):
    assert body_gap(0, 0, 0, 0, 90, 0) <= 0.0, 'so stand Kamera vorn bis zum 21.12.2026'
    assert body_gap(0, 0, 0, 25, 45, 0) <= 0.0, 'auch J4 und J5 zusammen zu bewegen hilft nicht'


def test_the_checker_refuses_a_faulty_file_with_2(pruefer, tmp_path, capsys):
    import yaml
    path = tmp_path / 'falsch.yaml'
    path.write_text(yaml.safe_dump(model(format=2)), encoding='utf-8')
    assert pruefer.main([str(path)]) == 2
    assert pruefer.main([str(tmp_path / 'fehlt.yaml')]) == 2
    assert 'FEHLER' in capsys.readouterr().out
