"""Prüft den Rechenweg der Kalibrierung mit künstlichen Daten (Meilenstein B3). Braucht kein ROS und keine Hardware."""
import math

import numpy as np
import pytest

from roboterarm_kalibrierung import aufbau, ausgleich, datei, geo, kuenstlich, lagen
from roboterarm_kalibrierung.modell import _rotation_vectors as geo_many
from roboterarm_planning.pruefung import check_path

JOINTS = [f'arm_j{i}' for i in range(1, 7)]


@pytest.fixture(scope='module')
def setup():
    return aufbau.Setup()


@pytest.fixture(scope='module')
def poses(setup):
    _, q = datei.read_poses(aufbau.share('roboterarm_kalibrierung') / 'config' / 'lagen_wand.yaml')
    return q


def corners_in(setup, q, seat=None, board=None):
    cam = setup.arm.camera(q, seat)
    b = setup.board_pose if board is None else board
    return (geo.inverse(cam) @ b @ np.column_stack([setup.corners, np.ones(len(setup.corners))]).T).T[:, :3]


def test_camera_looks_along_the_fingers(setup):
    cam = setup.arm.camera(np.radians([0, 60, 0, 30, 90, 0]))
    grasp = setup.arm.grasp_point(np.radians([0, 60, 0, 30, 90, 0]))
    assert math.degrees(math.acos(cam[:3, 2] @ grasp[:3, 2])) == pytest.approx(12.0, abs=0.5)
    assert np.linalg.det(cam[:3, :3]) == pytest.approx(1.0)


def test_board_faces_the_robot(setup):
    b = setup.board_pose
    assert b[:3, 2] == pytest.approx([1, 0, 0]), 'z ins Brett, von der Kamera weg'
    assert b[:3, 1] == pytest.approx([0, 0, -1]), 'y nach unten wie gedruckt'
    assert len(setup.corners) == 35


def test_ik_round_trip(setup):
    q = np.radians([-10, 50, 20, 40, 100, -15])
    for frame in ('link6', 'grasp', 'camera'):
        target = {'link6': setup.arm.link6, 'grasp': setup.arm.grasp_point, 'camera': setup.arm.camera}[frame](q)
        found = setup.arm.ik(target, frame=frame, seeds=[q + 0.2])
        assert found is not None
        assert {'link6': setup.arm.link6, 'grasp': setup.arm.grasp_point, 'camera': setup.arm.camera}[frame](found) \
            == pytest.approx(target, abs=1e-5)


def test_many_poses_at_once_are_the_same_as_one_by_one(setup, poses):
    poses = np.array(poses)
    for i, link in enumerate(setup.arm.links(poses)[-1]):
        assert link == pytest.approx(setup.arm.link6(poses[i]), abs=1e-12)
    targets = np.array([setup.arm.grasp_point(q) for q in poses])
    found = setup.arm.ik_many(targets, seeds=np.radians([(0, 35, 0, 90, 90, -20), (0, 60, 0, 0, 90, 0), (0, 80, 0, -70, 90, 0)]))
    solved = np.isfinite(found).all(axis=1)
    assert solved.sum() >= 0.8 * len(poses)
    assert np.all((found[solved] >= setup.arm.lower) & (found[solved] <= setup.arm.upper))
    assert setup.arm.links(found[solved])[-1] @ setup.arm.grasp == pytest.approx(targets[solved], abs=1e-5)
    near = setup.arm.ik_many(targets, seeds=poses[:, None, :] + 0.1)                # each with its own seed
    assert near == pytest.approx(poses, abs=1e-4)


def test_many_poses_say_which_have_no_solution(setup, poses):
    target = setup.arm.grasp_point(poses[0])
    far = target.copy()
    far[0, 3] += 2.0
    found = setup.arm.ik_many([target, far], seeds=[poses[0]])
    assert np.isfinite(found[0]).all() and np.isnan(found[1]).all()
    half = geo.transform(geo.rot([0.0, 0.0, 1.0], math.pi) @ target[:3, :3], target[:3, 3])
    vectors = geo_many(np.array([half[:3, :3] @ target[:3, :3].T, np.eye(3)]))
    assert np.linalg.norm(vectors, axis=1) == pytest.approx([math.pi, 0.0], abs=1e-6)


def test_pose_list(setup, poses):
    """24 Lagen: in den Grenzen, alle Ecken im Bild, frei von Rumpf, Wand, Boden und dem Arm selbst."""
    assert len(poses) == setup.cfg['aufnahme']['lagen']
    skip = {('arm_base_link', b.name) for b in setup.scene.obstacles}
    for q in poses:
        assert np.all(q >= setup.arm.lower + lagen.LIMIT_MARGIN - 1e-6) and np.all(q <= setup.arm.upper - lagen.LIMIT_MARGIN + 1e-6)
        assert setup.camera.visible(corners_in(setup, q)).all()
        assert check_path(setup.geometry, setup.scene, JOINTS, [q], skip=skip, margin=lagen.CLEARANCE) is None
        assert setup.geometry.self_contact(dict(zip(JOINTS, q)), lagen.SELF_PAIRS) is None


def test_poses_differ(setup, poses):
    views = [setup.arm.camera(q) for q in poses]
    angles = [geo.angle_between(a[:3, :3], b[:3, :3]) for i, a in enumerate(views) for b in views[:i]]
    assert np.median(angles) > 25


def test_without_noise_the_errors_come_back_exactly(setup, poses):
    rng = np.random.default_rng(3)
    cfg = dict(setup.cfg, kuenstlich=dict(setup.cfg['kuenstlich'], ecken=0.0, gelenk=0.0, spiel_j2=0.0))
    truth = kuenstlich.draw_truth(setup.arm, setup.board_pose, cfg, rng, b1_deg=0.0)
    views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, poses, cfg, rng, sigma_px=0.0)
    r = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
    assert r.rms_px < 1e-6
    assert np.degrees(r.offsets[1:5]) == pytest.approx(np.degrees(truth.offsets[1:5]), abs=1e-6)
    assert r.seat == pytest.approx(truth.seat, abs=1e-8)
    assert r.board == pytest.approx(truth.board, abs=1e-8)


def test_built_in_errors_are_found_again(setup, poses):
    """B3: Die Rechnung findet eingebaute Fehler in künstlichen Daten wieder."""
    rng = np.random.default_rng(11)
    truth = kuenstlich.draw_truth(setup.arm, setup.board_pose, setup.cfg, rng, b1_deg=0.0)
    truth.offsets[1:5] = np.radians([0.8, -0.6, 0.5, -0.7])
    views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, poses, setup.cfg, rng)
    r = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
    assert r.rms_px < 1.5
    assert np.degrees(np.abs(r.offsets[1:5] - truth.offsets[1:5])).max() < 0.15
    assert np.linalg.norm(r.seat[:3, 3] - truth.seat[:3, 3]) < 0.001
    assert geo.angle_between(r.seat[:3, :3], truth.seat[:3, :3]) < 0.2
    for name, sd in zip(('J2', 'J3', 'J4', 'J5'), r.std['offsets_deg']):
        assert 0 < sd < 0.1, name


def test_j1_and_j6_are_absorbed(setup, poses):
    """J1 verschiebt nur das Brett, J6 nur den Kamerasitz: Beide lassen keinen Restfehler zurück."""
    rng = np.random.default_rng(5)
    cfg = dict(setup.cfg, kuenstlich=dict(setup.cfg['kuenstlich'], ecken=0.0, gelenk=0.0, spiel_j2=0.0))
    truth = kuenstlich.Truth(np.radians([0.7, 0, 0, 0, 0, -0.6]), setup.arm.camera_nominal.copy(), setup.board_pose.copy())
    views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, poses, cfg, rng, sigma_px=0.0)
    r = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
    assert r.rms_px < 1e-5
    assert np.abs(r.offsets[1:5]).max() < 1e-7


def test_grasp_accuracy_after_calibration(setup, poses):
    """Ziel 3 mm zwischen Kamera und Greifer: quer zur Greifrichtung im Mittel unter 1 mm."""
    rng = np.random.default_rng(21)
    pairs = setup.grasp_pairs()
    assert len(pairs) >= 6
    across = []
    for _ in range(6):
        truth = kuenstlich.draw_truth(setup.arm, setup.board_pose, setup.cfg, rng)
        views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, poses, setup.cfg, rng)
        r = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
        a, _ = kuenstlich.grasp_error(setup.arm, truth, r, pairs, r.offsets)
        across.append(a)
    across = np.concatenate(across)
    assert np.sqrt(np.mean(across ** 2)) < 0.001
    assert across.max() < 0.003


def test_calibration_file_keeps_the_old_one(setup, poses, tmp_path):
    rng = np.random.default_rng(2)
    truth = kuenstlich.draw_truth(setup.arm, setup.board_pose, setup.cfg, rng)
    views = kuenstlich.observe(setup.arm, setup.camera, setup.corners, truth, poses, setup.cfg, rng)
    r = ausgleich.solve(setup.arm, setup.camera, setup.corners, views, setup.board_pose)
    path = tmp_path / 'kalibrierung.yaml'
    first, backup = datei.write(r, len(views), path)
    assert backup is None
    second, backup = datei.write(r, len(views), path)
    assert backup is not None and backup.exists() and second.exists()
    data, offsets, seat, board = datei.read(second)
    assert offsets == pytest.approx(r.offsets, abs=1e-6)
    assert seat == pytest.approx(r.seat, abs=1e-6)
    assert data['lagen'] == len(views)


def test_synthetic_images_and_corner_detection(setup):
    """Künstliche Bilder: Die Ecken werden gefunden, ohne Verschiebung und auf 0,2 px genau."""
    cv2 = pytest.importorskip('cv2')
    if not hasattr(cv2, 'aruco'):
        pytest.skip('OpenCV ohne aruco')
    from roboterarm_kalibrierung import bild
    images = bild.BoardImages(setup.board)
    targets = lagen.camera_targets(setup.board_pose, setup.board, setup.camera)
    rng = np.random.default_rng(4)
    errors = []
    for k in rng.choice(len(targets), 6, replace=False):
        cam = targets[k][0]
        ids, uv = images.detect(images.render(setup.camera, cam, setup.board_pose, rng))
        assert len(ids) >= 30, f'nur {len(ids)} Ecken erkannt'
        local = (geo.inverse(cam) @ setup.board_pose @ np.column_stack([setup.corners, np.ones(35)]).T).T[:, :3]
        errors.append(uv - setup.camera.project(local)[ids])
    e = np.vstack(errors)
    assert np.abs(e.mean(axis=0)).max() < 0.05, f'Verschiebung {e.mean(axis=0)} px (OpenCV {cv2.__version__})'
    assert np.sqrt(np.mean(e ** 2)) < 0.2, f'OpenCV {cv2.__version__}'
