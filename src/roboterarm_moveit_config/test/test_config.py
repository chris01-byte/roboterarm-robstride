"""Prüft die MoveIt-Einstellung gegen das Armmodell und den Vertrag. Braucht kein ROS und keine Hardware."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
JOINTS = [f'arm_j{i}' for i in range(1, 7)]
LINKS = ['arm_base_link'] + [f'arm_link{i}' for i in range(1, 7)]
LIMITS_DEG = {'arm_j1': (-120, 10), 'arm_j2': (0, 105), 'arm_j3': (-30, 150),
              'arm_j4': (-118, 118), 'arm_j5': (-10, 200), 'arm_j6': (-119, 100)}


def srdf():
    return ET.parse(PKG / 'config' / 'roboterarm.srdf').getroot()


def load(name):
    return yaml.safe_load((PKG / 'config' / name).read_text(encoding='utf-8'))


def test_group():
    chain = srdf().find('group').find('chain')
    assert srdf().find('group').get('name') == 'arm'
    assert (chain.get('base_link'), chain.get('tip_link')) == ('arm_base_link', 'arm_grasp_point')


def test_named_poses_lie_within_the_limits():
    states = {s.get('name'): s for s in srdf().findall('group_state')}
    assert set(states) == {'ruhe', 'kamera_vorn', 'tragen', 'bereit', 'tragen_am_tisch', 'fahren'}
    for state in states.values():
        values = {j.get('name'): math.degrees(float(j.get('value'))) for j in state.findall('joint')}
        assert list(values) == JOINTS
        for name, v in values.items():
            assert LIMITS_DEG[name][0] <= v <= LIMITS_DEG[name][1]
    ruhe = {j.get('name'): float(j.get('value')) for j in states['ruhe'].findall('joint')}
    assert all(v == 0 for v in ruhe.values()), 'Ruhe ist die Nullstellung'


def test_neighbours_are_excluded_and_others_stay_checked():
    pairs = {frozenset((d.get('link1'), d.get('link2'))): d.get('reason') for d in srdf().findall('disable_collisions')}
    for a, b in zip(LINKS, LINKS[1:]):
        assert pairs[frozenset((a, b))] == 'Adjacent'
    assert set(pairs.values()) <= {'Adjacent', 'Never'}
    # diese Paare stoßen in manchen Stellungen zusammen und müssen geprüft bleiben
    for a, b in [('arm_base_link', 'arm_link2'), ('arm_base_link', 'arm_link6'), ('arm_link1', 'arm_link6'),
                 ('arm_link2', 'arm_link6'), ('arm_link3', 'arm_link6')]:
        assert frozenset((a, b)) not in pairs


def test_limits_are_conservative():
    limits = load('joint_limits.yaml')['joint_limits']
    assert sorted(limits) == JOINTS
    for joint in limits.values():
        assert joint['has_velocity_limits'] and 0 < joint['max_velocity'] <= 0.5
        assert joint['has_acceleration_limits'] and 0 < joint['max_acceleration'] <= 1.0
    cart = load('pilz_cartesian_limits.yaml')['cartesian_limits']
    assert cart['max_trans_vel'] <= 0.1


def test_the_power_board_hears_in_time_that_the_arm_is_at_work():
    """Bis zu 0,2 s hält sie ihn noch für frei (contracts/frei.md). Zustellen darf er in der Zeit höchstens die halbe Luft."""
    from roboterarm_planning.erreichbar import LUFT
    weit = load('pilz_cartesian_limits.yaml')['cartesian_limits']['max_trans_acc'] * 0.2 ** 2 / 2
    assert 0 < weit <= LUFT / 2


def test_pilz_rejects_colliding_paths_and_ompl_is_the_fallback():
    pilz = load('pilz_industrial_motion_planner_planning.yaml')
    assert 'default_planning_response_adapters/ValidateSolution' in pilz['response_adapters']
    assert 'default_planning_request_adapters/CheckStartStateCollision' in pilz['request_adapters']
    ompl = load('ompl_planning.yaml')
    assert 'default_planning_response_adapters/ValidateSolution' in ompl['response_adapters']
    assert ompl['totg']['path_tolerance'] <= 0.01, 'die Zeitplanung darf Ecken nur wenig abrunden'


def test_controller_matches_bringup():
    ctrl = load('moveit_controllers.yaml')['moveit_simple_controller_manager']
    assert ctrl['controller_names'] == ['arm_controller'] and ctrl['arm_controller']['joints'] == JOINTS
    bringup = PKG.parent / 'roboterarm_bringup' / 'config' / 'controllers.yaml'
    if bringup.exists():
        assert yaml.safe_load(bringup.read_text())['arm_controller']['ros__parameters']['joints'] == JOINTS


def test_the_arm_may_move_with_every_load_it_can_hold():
    """Unter Last hängt ein Gelenk neben seinem Sollwert, bis der Motor an seiner Momentgrenze steht. MoveIt darf eine Fahrt
    von dort nicht ablehnen, sonst kann der Arm eine schwere Last nicht einmal mehr abstellen. Der Bahnregler bricht erst
    bei mehr ab."""
    motoren = PKG.parent / 'roboterarm_robstride' / 'config' / 'motoren.yaml'
    regler = PKG.parent / 'roboterarm_bringup' / 'config' / 'controllers.yaml'
    if not motoren.exists() or not regler.exists():
        pytest.skip('nur neben den anderen Paketen')
    erlaubt = load('moveit_controllers.yaml')['trajectory_execution']['allowed_start_tolerance']
    gelenke = yaml.safe_load(motoren.read_text(encoding='utf-8'))['joints']
    durchhang = {n: j['limit_torque'] / (j['kp'] * j['gear_ratio']) for n, j in gelenke.items()}
    assert max(durchhang.values()) < erlaubt, durchhang
    grenzen = yaml.safe_load(regler.read_text(encoding='utf-8'))['arm_controller']['ros__parameters']['constraints']
    assert erlaubt < min(grenzen[n]['trajectory'] for n in JOINTS)


def test_srdf_is_up_to_date():
    """Das SRDF entspricht dem, was tools/moveit/srdf_erzeugen.py heute erzeugt."""
    fcl = pytest.importorskip('fcl')
    import subprocess
    import sys
    import tempfile
    root = PKG.parents[1]
    tool = root / 'tools' / 'moveit' / 'srdf_erzeugen.py'
    if not tool.exists() or fcl is None:
        pytest.skip('Werkzeug fehlt')
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / 'neu.srdf'
        subprocess.run([sys.executable, str(tool), str(root / 'src' / 'roboterarm_description'), str(out)],
                       check=True, capture_output=True, timeout=300)
        assert out.read_text(encoding='utf-8') == (PKG / 'config' / 'roboterarm.srdf').read_text(encoding='utf-8')
