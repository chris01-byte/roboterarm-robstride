"""Prüft Prüfszene, Griffe und die unabhängige Kollisionsprüfung. Braucht xacro und numpy, kein ROS."""
import dataclasses
import math
from pathlib import Path

import numpy as np
import pytest
import xacro

from roboterarm_planning import griff, szene
from roboterarm_planning.griffablauf import LIMIT_MARGIN, clear_of_limits
from roboterarm_planning.pruefung import ArmGeometry, check_path, held_surface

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
    assert names[-2:] == ['tisch', 'boden'] and 'rumpf_saeule' in names
    assert scene.floor_z == pytest.approx(-1.057)
    assert scene.table_top_z == pytest.approx(0.75 - 1.057)
    column = next(b for b in scene.obstacles if b.name == 'rumpf_saeule')
    assert column.center[1] - column.size[1] / 2 == pytest.approx(0.085), 'Säule 85 mm neben der J1-Achse'
    assert scene.contains([[0.5, 0.0, scene.table_top_z - 0.01]])[0]
    assert not scene.contains([[0.5, 0.0, scene.table_top_z + 0.01]])[0]


def housing_only(scene):
    h = next(b for b in scene.obstacles if b.name == 'anbau_l2_gehaeuse')
    return szene.Scene(scene.floor_z, scene.table_top_z, scene.table_front_x, (h,), scene.objects)


def test_the_l2_housing_sits_in_front_of_the_tower(scene):
    """Unitree L2 an der Stirn (HomeMy, Entscheidung vom 20.12.2026): Quader um Gehäuse und Kuppel."""
    names = [b.name for b in scene.obstacles]
    assert names.index('anbau_l2_gehaeuse') < names.index('tisch')
    h = next(b for b in scene.obstacles if b.name == 'anbau_l2_gehaeuse')
    assert h.center[0] + h.size[0] / 2 == pytest.approx(0.215), 'ragt bis 0,215 m vor die Robotermitte'
    assert h.center[1] == pytest.approx(0.26), 'mittig vor dem Turm'
    assert h.center[2] - h.size[2] / 2 == pytest.approx(0.915 - 1.057)
    assert scene.contains([[0.20, 0.26, 0.96 - 1.057]])[0]
    assert not scene.contains([[0.23, 0.26, 0.96 - 1.057]])[0]
    low = szene.load(hub=0.25)
    lh = next(b for b in low.obstacles if b.name == 'anbau_l2_gehaeuse')
    assert lh.center[2] == pytest.approx(h.center[2] + 0.25), 'der Hub senkt den Arm, das Gehäuse bleibt am Turm'


@pytest.mark.parametrize('pose', [(0, 0, 0, 0, 0, 0), (0, 0, 0, 0, 90, 0), (0, 0, 0, 90, 90, 0),
                                  (0, 35, 0, 90, 90, -20), TRAGEN_AM_TISCH])
def test_fixed_poses_keep_3_cm_from_the_l2_housing(geometry, scene, pose):
    """Ruhe, Kamera vorn, Tragen, Bereit und Tragen am Tisch."""
    assert check_path(geometry, housing_only(scene), JOINTS, [deg(*pose)], margin=0.03) is None


def test_check_finds_the_arm_in_the_l2_housing(geometry, scene):
    hit = check_path(geometry, housing_only(scene), JOINTS, [deg(5, 80, 110, 60, 115, 80)])
    assert hit is not None and hit[2] == 'anbau_l2_gehaeuse'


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


def test_grasp_candidates_tilt_down_and_turn():
    all_ = griff.candidates((0.3, 0.3), -0.25)
    assert len(all_) == len(griff.YAW_STEPS_DEG) * len(griff.PITCH_STEPS_DEG)
    tilted = next(g for g in all_ if g.pitch_deg == 40 and g.yaw_deg == 0)
    assert tilted.rotation[2, 2] == pytest.approx(-math.sin(math.radians(40)))
    assert tilted.rotation[:, 2][:2] / np.linalg.norm(tilted.rotation[:, 2][:2]) == pytest.approx(
        [math.sqrt(0.5), math.sqrt(0.5)])
    for g in all_:
        assert g.rotation[2, 0] > 0, 'Kamera nie unter dem Greifer'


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
    assert hit is not None and hit[2].startswith('rumpf'), hit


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
    """Gegenstand am Greifpunkt, gegriffen wie in C5: in halber Höhe, 3 bis 6 cm über seinem Boden."""
    o = scene.objects[kind]
    if o['form'] == 'zylinder':
        body = szene.Cylinder(kind, (0, 0, 0), o['durchmesser'] / 2, o['hoehe'])
    else:
        body = szene.Box(kind, (0, 0, 0), (o['tiefe'], o['breite'], o['hoehe']))
    return [('arm_grasp_point', 'last', held_surface(body, min(max(o['hoehe'] / 2, 0.03), 0.06)))]


def back_off(scene, dx):
    """Die Szene, nachdem der Roboter dx gerade zurückgefahren ist: der Tisch steht dx weiter weg."""
    obstacles = tuple(dataclasses.replace(b, center=(b.center[0] + dx, *b.center[1:])) if b.name == 'tisch' else b
                      for b in scene.obstacles)
    return dataclasses.replace(scene, table_front_x=scene.table_front_x + dx, obstacles=obstacles)


def test_carry_at_the_table_holds_the_object_upright_14_cm_above_the_table(geometry, scene):
    r, t = geometry.poses(dict(zip(JOINTS, deg(*TRAGEN_AM_TISCH))))['arm_grasp_point']
    assert t[2] - scene.table_top_z == pytest.approx(0.14, abs=0.002)
    assert r[:, 0] @ [0, 0, 1] > math.cos(math.radians(2)), 'Kameraseite oben, der Gegenstand steht aufrecht'
    assert 0.0 < t[1] < 0.26, 'innerhalb der Schulterlinie, zur Robotermitte hin'


@pytest.mark.parametrize('kind', ['dose', 'becher', 'schachtel'])
def test_carry_at_the_table_keeps_3_cm_with_the_held_object(geometry, scene, kind):
    q = deg(*TRAGEN_AM_TISCH)
    assert check_path(geometry, scene, JOINTS, [q], skip=fixed_to_body(scene), attached=held(scene, kind),
                      margin=0.03) is None


def test_carry_at_the_table_keeps_the_arm_off_the_can(geometry, scene):
    """Nur der Greifer hält die Dose; die übrigen Glieder bleiben 1 cm weg."""
    q = deg(*TRAGEN_AM_TISCH)
    _, t = geometry.poses(dict(zip(JOINTS, q)))['arm_grasp_point']
    can = szene.Cylinder('dose', tuple(t), 0.0325, 0.115)          # in halber Höhe gegriffen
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
