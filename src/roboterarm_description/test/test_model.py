"""Prüft das Armmodell gegen die Werte aus der STEP-Datei und gegen contracts/gelenke.md.

Braucht xacro, numpy und pytest. Braucht kein ROS und keine Hardware.
"""
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import xacro
import yaml

PKG = Path(__file__).resolve().parents[1]
PREFIX = 'arm_'
JOINTS = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
LINKS = ['base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6']
# Grenzen in Grad, wie in contracts/gelenke.md
LIMITS_DEG = {'j1': (-120, 10), 'j2': (0, 102), 'j3': (-30, 150),
              'j4': (-118, 118), 'j5': (-10, 200), 'j6': (-119, 100)}
ZERO = dict.fromkeys(JOINTS, 0.0)
# Haltungen aus der Armprüfung, in Grad
POSES_DEG = {
    'ruhe': [0, 0, 0, 0, 0, 0],
    'kamera_vorn': [0, 0, 0, 50, 90, 0],
    'kamera_aussen': [0, 0, 0, 0, 180, 0],
    'fahren': [0, 0, 5, 25, 90, 65],
    'tragen': [0, 0, 0, 90, 90, 0],
    'bereit': [0, 35, 0, 90, 90, -20],
    'tragen_am_tisch': [-55, 88, 134, 107, 161, 41],
}


def rot(axis, angle):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def rpy(r, p, y):
    return rot([0, 0, 1], y) @ rot([0, 1, 0], p) @ rot([1, 0, 0], r)


def frame(element):
    t = np.eye(4)
    if element is not None:
        t[:3, :3] = rpy(*[float(v) for v in element.get('rpy', '0 0 0').split()])
        t[:3, 3] = [float(v) for v in element.get('xyz', '0 0 0').split()]
    return t


class Model:
    def __init__(self):
        xml = xacro.process_file(str(PKG / 'urdf' / 'roboterarm.urdf.xacro')).toxml()
        self.root = ET.fromstring(xml)
        self.links = {e.get('name'): e for e in self.root.findall('link')}
        self.joints = {e.get('name'): e for e in self.root.findall('joint')}

    def fk(self, q):
        """Lage aller Glieder im Rahmen des Fußes, q in Radiant je Gelenkname ohne Vorsatz."""
        pose = {PREFIX + 'base_link': np.eye(4)}
        todo = list(self.joints.values())
        while todo:
            for j in list(todo):
                parent = j.find('parent').get('link')
                if parent not in pose:
                    continue
                t = pose[parent] @ frame(j.find('origin'))
                if j.get('type') == 'revolute':
                    axis = [float(v) for v in j.find('axis').get('xyz').split()]
                    turn = np.eye(4)
                    turn[:3, :3] = rot(axis, q[j.get('name')[len(PREFIX):]])
                    t = t @ turn
                pose[j.find('child').get('link')] = t
                todo.remove(j)
        return pose

    def bodies(self, link):
        """Kollisionskörper eines Glieds: (Art, Lage im Glied, Maße in m)."""
        out = []
        for c in self.links[PREFIX + link].findall('collision'):
            g = c.find('geometry')
            if g.find('box') is not None:
                out.append(('box', frame(c.find('origin')), [float(v) for v in g.find('box').get('size').split()]))
            else:
                cyl = g.find('cylinder')
                out.append(('cylinder', frame(c.find('origin')), [float(cyl.get('radius')), float(cyl.get('length'))]))
        return out


def inside(body, points, tol=0.0):
    """Welche Punkte (im Rahmen des Glieds, m) liegen im Körper."""
    kind, t, dim = body
    local = (points - t[:3, 3]) @ t[:3, :3]
    if kind == 'box':
        return np.all(np.abs(local) <= np.array(dim) / 2 + tol, axis=1)
    return (np.hypot(local[:, 0], local[:, 1]) <= dim[0] + tol) & (np.abs(local[:, 2]) <= dim[1] / 2 + tol)


def stl_points(link):
    raw = (PKG / 'meshes' / 'visual' / f'{link}.stl').read_bytes()
    count = struct.unpack('<I', raw[80:84])[0]
    assert len(raw) == 84 + 50 * count
    rec = np.frombuffer(raw, offset=84, count=count,
                        dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return rec['v'].reshape(-1, 3).astype(float)


def rad(pose_deg):
    return {n: math.radians(v) for n, v in zip(JOINTS, pose_deg)}


@pytest.fixture(scope='module')
def model():
    return Model()


@pytest.fixture(scope='module')
def cad():
    return json.loads((PKG / 'config' / 'cad_reference.json').read_text(encoding='utf-8'))


def origin(pose, link):
    return pose[PREFIX + link][:3, 3]


def test_names_and_order(model):
    revolute = [n for n, j in model.joints.items() if j.get('type') == 'revolute']
    assert revolute == [PREFIX + n for n in JOINTS]
    for n, parent, child in zip(JOINTS, LINKS[:-1], LINKS[1:]):
        j = model.joints[PREFIX + n]
        assert j.find('parent').get('link') == PREFIX + parent
        assert j.find('child').get('link') == PREFIX + child
    for name in ('grasp_point', 'finger_tip', 'camera_nominal'):
        assert PREFIX + name in model.links


def test_limits_match_contract(model):
    for n, (lo, hi) in LIMITS_DEG.items():
        limit = model.joints[PREFIX + n].find('limit')
        assert math.degrees(float(limit.get('lower'))) == pytest.approx(lo, abs=1e-3)
        assert math.degrees(float(limit.get('upper'))) == pytest.approx(hi, abs=1e-3)
        assert 0 < float(limit.get('velocity')) <= 0.5, 'vorläufige Grenze, erst mit A5 anheben'
        assert float(limit.get('effort')) > 0


def test_axes_match_cad(model, cad):
    """In der gezeichneten Stellung liegen alle sechs Achsen dort, wo sie in der STEP-Datei gemessen sind."""
    m = np.array(cad['model']['file_to_arm'])
    pose = model.fk(rad(cad['model']['cad_pose_deg']))
    for n in JOINTS:
        j = model.joints[PREFIX + n]
        t = pose[j.find('child').get('link')]
        axis = t[:3, :3] @ [float(v) for v in j.find('axis').get('xyz').split()]
        want_dir = m @ np.array(cad['joints'][n]['direction'])
        want_point = m @ np.array(cad['joints'][n]['point']) / 1000
        assert abs(abs(axis @ want_dir) - 1) < 1e-9, n
        off = t[:3, 3] - want_point
        assert np.linalg.norm(off - want_dir * (off @ want_dir)) < 2e-5, n


def test_lengths(model, cad):
    pose = model.fk(ZERO)
    j2, j4, j6 = (origin(pose, l) for l in ('link2', 'link4', 'link6'))
    grasp, tip = origin(pose, 'grasp_point'), origin(pose, 'finger_tip')
    z = {n: cad['joints'][n]['point'][2] for n in ('j2', 'j4', 'j6')}
    assert (j2[2] - j4[2]) * 1000 == pytest.approx(z['j2'] - z['j4'], abs=0.02)
    assert (j4[2] - j6[2]) * 1000 == pytest.approx(z['j4'] - z['j6'], abs=0.02)
    assert (j6[2] - grasp[2]) * 1000 == pytest.approx(z['j6'] - cad['gripper']['grasp_point'][2], abs=0.02)
    assert (j6[2] - tip[2]) * 1000 == pytest.approx(z['j6'] - cad['gripper']['tip_z'], abs=0.02)
    # die Maße aus hardware/cad/README.md
    assert (j2[2] - j4[2]) * 1000 == pytest.approx(290.9, abs=0.06)
    assert (j4[2] - j6[2]) * 1000 == pytest.approx(161.8, abs=0.06)
    assert (j6[2] - grasp[2]) * 1000 == pytest.approx(187.2, abs=0.06)
    assert (j6[2] - tip[2]) * 1000 == pytest.approx(206.2, abs=0.06)


def test_zero_pose(model):
    """Null: Arm hängt, Greifer unten, Kamera innen zum Roboter hin, Backen öffnen nach vorn und hinten."""
    pose = model.fk(ZERO)
    grasp = pose[PREFIX + 'grasp_point']
    assert np.all(np.abs(grasp[:2, 3]) < 0.002) and grasp[2, 3] < -0.68
    assert grasp[:3, 2] == pytest.approx([0, 0, -1], abs=1e-6), 'Greifrichtung zeigt nach unten'
    assert abs(grasp[0, 1]) == pytest.approx(1, abs=1e-6), 'Backen öffnen entlang x'
    assert grasp[:3, 0] == pytest.approx([0, 1, 0], abs=1e-6), 'x des Greifpunkts zeigt zur Kameraseite'
    assert origin(pose, 'camera_nominal')[1] > 0.04, 'Kamera sitzt innen, also bei +y'


def test_plus_directions(model):
    """Drehrichtungen wie in contracts/gelenke.md, für den rechten Arm."""

    def grasp(**q):
        return origin(model.fk({**ZERO, **{k: math.radians(v) for k, v in q.items()}}), 'grasp_point')

    assert grasp(j2=90, j1=10)[1] > grasp(j2=90)[1] + 0.05, 'J1 plus dreht nach innen'
    up = grasp(j2=10) - grasp()
    assert up[0] > 0.05 and up[2] > 0, 'J2 plus hebt nach vorn'
    assert grasp(j4=90, j3=10)[1] > grasp(j4=90)[1] + 0.03, 'J3 plus schwenkt den Unterarm nach innen'
    assert grasp(j4=10)[0] > grasp()[0] + 0.03, 'J4 plus hebt den Unterarm nach vorn'
    pose = model.fk({**ZERO, 'j5': math.radians(90)})
    assert origin(pose, 'camera_nominal')[0] > 0.04, 'J5 plus dreht die Kamera von innen nach vorn'
    pose = model.fk({**ZERO, 'j5': math.radians(180)})
    assert origin(pose, 'camera_nominal')[1] < -0.04, 'J5 = 180 Grad: Kamera außen'
    assert grasp(j6=10)[1] > grasp()[1] + 0.02, 'J6 plus kippt zur Kameraseite'


def test_cad_pose_has_camera_at_the_back(model, cad):
    pose = model.fk(rad(cad['model']['cad_pose_deg']))
    assert origin(pose, 'camera_nominal')[0] < -0.04


def test_frames_match_cad(model, cad):
    """Greifpunkt, Fingerspitze und Kamera liegen in der gezeichneten Stellung wie in der STEP-Datei."""
    m = np.array(cad['model']['file_to_arm'])
    pose = model.fk(rad(cad['model']['cad_pose_deg']))
    g = cad['gripper']
    assert origin(pose, 'grasp_point') * 1000 == pytest.approx(m @ np.array(g['grasp_point']), abs=0.02)
    tip = [g['grasp_point'][0], g['grasp_point'][1], g['tip_z']]
    assert origin(pose, 'finger_tip') * 1000 == pytest.approx(m @ np.array(tip), abs=0.02)
    assert origin(pose, 'camera_nominal') * 1000 == pytest.approx(m @ np.array(cad['camera']['glass_center']), abs=0.02)
    view = pose[PREFIX + 'camera_nominal'][:3, 0]
    assert view == pytest.approx(m @ np.array(cad['camera']['view_direction']), abs=1e-4)
    jaw = pose[PREFIX + 'grasp_point'][:3, 1]
    assert abs(jaw @ (m @ np.array(g['jaw_axis']))) == pytest.approx(1, abs=1e-6)


def test_camera_looks_along_the_fingers(model, cad):
    pose = model.fk(ZERO)
    view = pose[PREFIX + 'camera_nominal'][:3, 0]
    approach = pose[PREFIX + 'grasp_point'][:3, 2]
    angle = math.degrees(math.acos(view @ approach))
    want = math.degrees(math.acos(-cad['camera']['view_direction'][2]))
    assert angle == pytest.approx(want, abs=0.05)
    assert 5 < angle < 20


@pytest.mark.parametrize('link', LINKS)
def test_collision_bodies_contain_the_link(model, link):
    points = stl_points(link)
    covered = np.zeros(len(points), bool)
    for body in model.bodies(link):
        covered |= inside(body, points, tol=2e-4)
    assert covered.all(), f'{(~covered).sum()} Punkte von {link} liegen außerhalb der Kollisionskörper'


@pytest.mark.parametrize('link', LINKS)
def test_meshes_are_small(link):
    assert (PKG / 'meshes' / 'visual' / f'{link}.stl').stat().st_size < 1_000_000


@pytest.mark.parametrize('name', sorted(POSES_DEG))
def test_no_contact_between_distant_links(model, name):
    """Glieder, die nicht benachbart sind, berühren sich in den festen Haltungen nicht."""
    pose = model.fk(rad(POSES_DEG[name]))
    for a, link_a in enumerate(LINKS):
        points = stl_points(link_a)
        world = points @ pose[PREFIX + link_a][:3, :3].T + pose[PREFIX + link_a][:3, 3]
        for b, link_b in enumerate(LINKS):
            if abs(a - b) < 2:
                continue
            t = pose[PREFIX + link_b]
            local = (world - t[:3, 3]) @ t[:3, :3]
            for body in model.bodies(link_b):
                assert not inside(body, local).any(), f'{name}: {link_a} ragt in {link_b}'


def test_limits_stay_clear_of_the_cad_contacts():
    """A3: Benachbarte Glieder prüft keine Bahnplanung gegeneinander, dort schützen allein die Grenzen.

    Die Grenze des Treibers liegt 3° hinter dem Vertrag, bei J2 6° (roboterarm_robstride/config/motoren.yaml).
    Auch sie und noch 1° Luft bleiben vor der Stelle, an der sich die Glieder eines Gelenks im CAD berühren
    (tools/cad/grenzen_pruefen.py). Dasselbe gilt gegen das Glied davor: Bei J2 ist das die Basis.
    """
    cad = json.loads((PKG / 'config' / 'grenzen_cad.json').read_text(encoding='utf-8'))
    motors = yaml.safe_load((PKG.parent / 'roboterarm_robstride' / 'config' / 'motoren.yaml').read_text(encoding='utf-8'))
    assert {g['gelenk'] for g in cad['gelenke']} == set(JOINTS)
    for g in cad['gelenke']:
        lo, hi = LIMITS_DEG[g['gelenk']]
        j = motors['joints']['arm_' + g['gelenk']]
        spare = j.get('limit_margin_deg', motors['limit_margin_deg']) + 1
        assert ('uebernaechstes' in g) == (g['gelenk'] != 'j1')
        for b in (g, g.get('uebernaechstes', g)):
            if b['beruehrt_unten'] is None:
                assert b['gedreht'][0] <= lo - spare, b
            else:
                assert lo - spare >= b['beruehrt_unten'], b
            if b['beruehrt_oben'] is None:
                assert b['gedreht'][1] >= hi + spare, b
            else:
                assert hi + spare <= b['beruehrt_oben'], b
