"""Prüft Prüfszene, Griffe und die unabhängige Kollisionsprüfung. Braucht xacro und numpy, kein ROS."""
import math
from pathlib import Path

import numpy as np
import pytest
import xacro

from roboterarm_planning import griff, szene
from roboterarm_planning.pruefung import ArmGeometry, check_path

SRC = Path(__file__).resolve().parents[2]
DESC = SRC / 'roboterarm_description'
JOINTS = [f'arm_j{i}' for i in range(1, 7)]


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
                                  (0, 35, 0, 90, 90, -20), (-73, 78, 143, 112, 141, 40)])
def test_fixed_poses_keep_3_cm_from_the_l2_housing(geometry, scene, pose):
    """Ruhe, Kamera vorn, Tragen, Bereit und der Vorschlag Tragen am Tisch."""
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
