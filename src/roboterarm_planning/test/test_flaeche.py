"""Gemessene Abstellfläche: Lage im Rahmen des Arms, Reserve, und wann der Arm sich weigert. Ohne ROS."""
import math

import numpy as np
import pytest
import yaml

from roboterarm_planning import flaeche, szene
from roboterarm_planning.flaeche import Flaeche, Unbrauchbar
from roboterarm_planning.pruefung import _bounds, _distance

GENAU = (0.0, 0.0, 0.0)


def gemessen(abstand=0.28, grad=0.0, hoehe=0.75, fehler=(0.004, math.radians(0.5), 0.001)):
    return abstand, math.radians(grad), hoehe, fehler


@pytest.fixture(scope='module')
def scene():
    return szene.load()


@pytest.fixture(scope='module')
def beide(tmp_path_factory):
    """Das Beispiel mit einem zweiten, spiegelbildlichen Arm wie am HomeMy. Lädt die Szene für einen von beiden."""
    ordner = szene.default_path().parent
    modell = yaml.safe_load((ordner / 'koerper_beispiel.yaml').read_text(encoding='utf-8'))
    x, y, z = modell['arme']['rechts']['fuss']
    modell['arme']['links'] = {'fuss': [x, -y, z], 'gespiegelt': True}
    datei = tmp_path_factory.mktemp('koerper') / 'zwei_arme.yaml'
    datei.write_text(yaml.safe_dump(modell, allow_unicode=True), encoding='utf-8')
    return lambda arm, hub=0.0: szene.load(hub=hub, arm=arm, koerper=datei)


def tisch(scene):
    return next(b for b in scene.obstacles if b.name == 'tisch')


def im_roboter(scene, punkte):
    """Aus dem Rahmen des Arms zurück in den des Roboters."""
    return np.asarray(punkte, float) * [1, -1 if scene.mirrored else 1, 1] + scene.foot


# ---- Quader dürfen gedreht stehen --------------------------------------------------------------------------------------

@pytest.mark.parametrize('grad', [0, 7, -40, 90, 133])
def test_a_turned_box_means_the_same_everywhere(grad):
    """contains, Abstand, Hüllquader und der dickere Quader stimmen mit einem nachgerechneten überein."""
    box = szene.Box('b', (0.4, -0.1, 0.2), (0.5, 0.2, 0.1), math.radians(grad))
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    punkte = np.array(box.center) + np.random.default_rng(abs(grad)).uniform(-0.4, 0.4, (4000, 3))
    d = punkte - box.center
    lokal = np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]])
    aussen = np.linalg.norm(np.maximum(np.abs(lokal) - [0.25, 0.1, 0.05], 0.0), axis=1)
    assert _distance(punkte, box) == pytest.approx(aussen, abs=1e-12)
    assert (box.contains(punkte) == (aussen == 0.0)).all() and box.contains(punkte).any()
    assert (szene.grown(box, 0.03).contains(punkte) == box.contains(punkte, 0.03)).all()
    lo, hi = _bounds(box)
    drin = punkte[box.contains(punkte)]
    assert (drin >= lo - 1e-9).all() and (drin <= hi + 1e-9).all()
    ecken = np.array([[c * x - s * y, s * x + c * y] for x in (-0.25, 0.25) for y in (-0.1, 0.1)]) + box.center[:2]
    assert ecken.min(0) == pytest.approx(lo[:2]) and ecken.max(0) == pytest.approx(hi[:2])


# ---- Lage --------------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize('arm', ['rechts', 'links'])
@pytest.mark.parametrize('hub', [0.0, 0.2])
@pytest.mark.parametrize('grad', [0.0, 4.0, -8.0])
def test_the_surface_lies_where_the_robot_measured_it(beide, arm, hub, grad):
    """Punkte knapp hinter der gemessenen Kante liegen im Block, knapp davor und knapp darüber nicht, für beide Arme."""
    alt = beide(arm, hub)
    assert alt.mirrored is (arm == 'links')
    abstand, hoehe, w = 0.35, 0.91, math.radians(grad)
    neu = Flaeche(abstand, w, hoehe, GENAU).in_szene(alt)
    block, reserve = tisch(neu), flaeche.RESERVE[0]
    entlang, hinein = np.array([-math.sin(w), math.cos(w), 0.0]), np.array([math.cos(w), math.sin(w), 0.0])

    def liegt_drin(tief, seitlich, hoch):
        punkt = np.array([abstand, 0.0, hoch]) + tief * hinein + seitlich * entlang         # im Rahmen des Roboters
        p = punkt - alt.foot
        return bool(block.contains([p * [1, -1 if alt.mirrored else 1, 1]])[0])
    for seitlich in (-0.6, 0.0, 0.6):
        assert liegt_drin(0.001 - reserve, seitlich, hoehe - 0.001)
        assert not liegt_drin(-0.001 - reserve, seitlich, hoehe - 0.001)
        assert liegt_drin(0.2, seitlich, 0.05), 'darunter ist alles zu'
        assert not liegt_drin(0.2, seitlich, hoehe + 0.001)
    assert neu.table_top_z == pytest.approx(hoehe - (1.057 - hub))
    x, y, _ = im_roboter(neu, (neu.table_front_x, 0.0, 0.0))
    assert (np.array([x - abstand, y]) @ hinein[:2]) == pytest.approx(0.0, abs=1e-9), 'geradeaus vor der Schulter ist die Kante'
    assert [b for b in neu.obstacles if b.name != 'tisch'] == [b for b in alt.obstacles if b.name != 'tisch']


def test_a_robot_that_stands_askew_brings_one_arm_closer(beide):
    """Dreht die Kante nach links weg, steht der rechte Arm weiter davor und der linke näher."""
    f = Flaeche(0.30, math.radians(5), 0.75, GENAU)
    rechts, links = (f.in_szene(beide(arm)).table_front_x for arm in ('rechts', 'links'))
    assert rechts == pytest.approx(0.30 + 0.26 * math.tan(math.radians(5))) and links < 0.30 < rechts


def test_the_reserve_follows_the_accuracy(scene):
    """Doppelte Standardabweichung, am Rand des Arbeitsbereichs auch die der Drehung. Zu ungenau: lieber nicht."""
    assert Flaeche(0.28, 0.0, 0.75, GENAU).reserve == flaeche.RESERVE[0]
    f = Flaeche(0.28, 0.0, 0.75, (0.005, math.radians(0.5), 0.001))
    assert f.reserve == pytest.approx(0.010 + 0.35 * 2 * math.radians(0.5))
    vorn = tisch(f.in_szene(scene))
    assert vorn.center[0] - vorn.size[0] / 2 == pytest.approx(0.28 - f.reserve) and f.in_szene(scene).table_front_x == 0.28
    with pytest.raises(Unbrauchbar, match='nur auf 4 cm genau'):
        Flaeche(0.28, 0.0, 0.75, (0.020, 0.0, 0.001)).in_szene(scene)


# ---- Was der Arm ablehnt -----------------------------------------------------------------------------------------------

def test_the_median_of_several_measurements_counts():
    f = flaeche.aus_messungen([gemessen(0.28 + v, 10 * v, 0.75 + v / 10) for v in (0.0, 0.001, -0.002, 0.015, 0.001)])
    assert (f.abstand, f.hoehe) == pytest.approx((0.281, 0.7501)) and f.drehung == pytest.approx(math.radians(0.01))


@pytest.mark.parametrize('messungen, grund', [
    ([], 'misst keine Fläche'),
    ([gemessen()] * 3, 'nur 3-mal'),
    ([gemessen(0.28 + 0.007 * i) for i in range(5)], 'schwankt: Abstand 2.8 cm'),
    ([gemessen(grad=i) for i in range(5)], 'Drehung 4.0 Grad'),
    ([gemessen(hoehe=0.75 + 0.004 * i) for i in range(5)], 'Höhe 1.6 cm'),
    ([gemessen(hoehe=0.30)] * 5, '0.30 m hoch'),
    ([gemessen(hoehe=1.35)] * 5, '1.35 m hoch'),
    ([gemessen(grad=-12)] * 5, '12 Grad schief'),
    ([gemessen(hoehe=math.nan)] * 5, 'keine Zahlen'),
    ([gemessen(fehler=(math.nan, 0.01, 0.001))] * 5, 'wie genau'),
])
def test_it_says_why_a_measurement_is_no_good(messungen, grund):
    with pytest.raises(Unbrauchbar, match=grund):
        flaeche.aus_messungen(messungen)


@pytest.mark.parametrize('abstand', [0.20, 0.95])
def test_too_close_or_too_far_from_the_edge(scene, abstand):
    with pytest.raises(Unbrauchbar, match='vor der Kante'):
        Flaeche(abstand, 0.0, 0.75, GENAU).in_szene(scene)


def test_until_the_camera_has_seen_it_the_surface_counts_as_higher(scene):
    neu = Flaeche(0.28, math.radians(3), 0.78, GENAU).in_szene(scene)
    block, hoeher = tisch(neu), flaeche.vorsicht(neu)
    assert hoeher.name == 'vorsicht' and (hoeher.yaw, hoeher.size[:2], hoeher.center[:2]) == (block.yaw, block.size[:2], block.center[:2])
    assert hoeher.center[2] + hoeher.size[2] / 2 == pytest.approx(neu.table_top_z + 0.020)
    assert hoeher.center[2] - hoeher.size[2] / 2 == pytest.approx(neu.floor_z)
    assert flaeche.UNGEWISS > flaeche.KAMERA, 'mehr, als die Handkamera durchgehen lässt'


def test_the_hand_camera_has_the_last_word(scene):
    neu = Flaeche(0.28, 0.0, 0.78, GENAU).in_szene(scene)
    flaeche.kamera_stimmt(neu, neu.table_top_z + 0.009)
    for daneben, wort in ((0.03, '3.0 cm höher'), (-0.02, '2.0 cm tiefer')):
        with pytest.raises(Unbrauchbar, match=wort):
            flaeche.kamera_stimmt(neu, neu.table_top_z + daneben)
    with pytest.raises(Unbrauchbar):
        flaeche.kamera_stimmt(neu, math.nan)
