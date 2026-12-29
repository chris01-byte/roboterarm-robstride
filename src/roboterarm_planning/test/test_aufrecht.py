"""Wege mit senkrechtem Gegenstand (aufrecht.py), ohne ROS."""
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial import cKDTree

SRC = Path(__file__).resolve().parents[2]
for package in ('roboterarm_planning', 'roboterarm_nachmessen', 'roboterarm_kalibrierung'):
    sys.path.insert(0, str(SRC / package))

from roboterarm_planning import aufrecht, erreichbar, flaeche, griff, griffablauf, karte, szene  # noqa: E402
from roboterarm_planning.koerper_pruefen import JOINTS  # noqa: E402
from roboterarm_planning.pruefung import check_path, clearances, held_surface  # noqa: E402

DOSE = szene.Cylinder('ziel', (0.0, 0.0, 0.0), 0.0325, 0.115)
UNTEN = 0.06


@pytest.fixture(scope='module')
def world():
    from roboterarm_nachmessen import kuenstlich
    return kuenstlich.World()


@pytest.fixture(scope='module')
def huelle(world):
    return aufrecht.Huelle(world.geometry)


def vor(world, abstand, hoehe):
    return flaeche.Flaeche(abstand=abstand, drehung=0.0, hoehe=hoehe).in_szene(world.scene)


def gehalten(neigung=0.0):
    return held_surface(DOSE, UNTEN, pitch=neigung)


def raum(world, scene, huelle, neigung=0.0):
    return aufrecht.Raum(world, scene, aufrecht.Ding.aus(DOSE, UNTEN, neigung), gehalten(neigung), huelle)


def am_tisch(world, neigung=0.0):
    q = np.array(griffablauf.TRAGEN_AM_TISCH)
    return aufrecht.mit_hand(world.arm, q[:4], neigung, q[4])[0]


def pruefen(world, scene, weg, neigung, start, ziel, luft=0.010):
    """Senkrecht, in kleinen Schritten, und nach der unabhängigen Prüfung mit so viel Luft."""
    assert np.degrees(aufrecht.kippt(world.arm, weg, neigung)).max() < 0.1
    assert np.degrees(np.abs(np.diff(weg, axis=0))).max() < 5.0
    np.testing.assert_allclose((weg[0], weg[-1]), (start, ziel), atol=1e-9)
    assert np.all(weg >= world.arm.lower - 1e-6) and np.all(weg <= world.arm.upper + 1e-6)
    traegt = [('arm_grasp_point', 'dose', gehalten(neigung))]
    fuss = {('arm_base_link', b.name) for b in scene.obstacles}
    hit = check_path(world.geometry, scene, JOINTS, weg, skip=fuss, margin=luft, attached=traegt)
    assert hit is None, hit[1:3]


@pytest.mark.parametrize('neigung', (0.0, 0.35, 0.7))
def test_the_hand_keeps_the_object_upright_whatever_the_arm_does(world, neigung):
    arm, rng = world.arm, np.random.default_rng(1)
    q4 = arm.lower[:4] + rng.random((2000, 4)) * (arm.upper[:4] - arm.lower[:4])
    beide = aufrecht.haende(arm, q4, neigung)
    gibt_es = np.isfinite(beide[..., 0])
    assert gibt_es.any(axis=1).mean() > 0.6
    for k in (0, 1):
        q = np.hstack([q4, beide[:, k]])[gibt_es[:, k]]
        assert np.all(q[:, 4:] >= arm.lower[4:] - 1e-6) and np.all(q[:, 4:] <= arm.upper[4:] + 1e-6)
        assert not len(q) or np.degrees(aufrecht.kippt(arm, q, neigung)).max() < 0.01
    # Die Hand eines wirklichen Griffs kommt wieder heraus.
    q = aufrecht.mit_hand(arm, griffablauf.TRAGEN[:4], neigung, math.pi / 2)[0]
    np.testing.assert_allclose(np.degrees(q[4:]), (90.0, -math.degrees(neigung)), atol=1e-3)


def test_the_driving_pose_is_the_one_homemy_asked_for(world):
    np.testing.assert_allclose(np.degrees(aufrecht.fahrhaltung()), (0, 0, 5, 25, 90, 65))
    np.testing.assert_allclose(np.degrees(aufrecht.fahrhaltung(math.radians(40))), (0, 0, 5, 35, 90, 15))
    for grad in range(0, 41, 10):
        n = math.radians(grad)
        assert np.degrees(aufrecht.kippt(world.arm, aufrecht.fahrhaltung(n), n))[0] < 0.01
    # Wie viel Platz am Körper bleibt, prüft jeder Roboter mit seinem Körpermodell (roboterarm_planning.koerper_pruefen).
    ohne_tisch = replace(world.scene, obstacles=tuple(b for b in world.scene.obstacles if b.name != 'tisch'))
    fuss = {('arm_base_link', b.name) for b in ohne_tisch.obstacles}
    assert not clearances(world.geometry, ohne_tisch, JOINTS, aufrecht.fahrhaltung(), 0.010, skip=fuss,
                          attached=[('arm_grasp_point', 'dose', gehalten())])


@pytest.mark.parametrize('grad, wohin', ((0, 'fahren'), (20, 'tragen'), (40, 'tragen')))
def test_away_from_the_table(world, huelle, grad, wohin):
    """Alle sechs Gelenke gleichmäßig gefahren, kippte die Dose dabei um 46 bis 63 Grad."""
    n = math.radians(grad)
    ziel = aufrecht.fahrhaltung(n) if wohin == 'fahren' else aufrecht.mit_hand(world.arm, griffablauf.TRAGEN[:4], n, math.pi / 2)[0]
    start, scene = am_tisch(world, n), vor(world, 0.68, 0.75)
    gleich = start + np.linspace(0, 1, 50)[:, None] * (ziel - start)
    assert np.degrees(aufrecht.kippt(world.arm, gleich, n)).max() > 40
    weg = aufrecht.Wegsuche(raum(world, scene, huelle, n), np.random.default_rng(0)).suchen(start, ziel)
    pruefen(world, scene, weg, n, start, ziel)


@pytest.mark.parametrize('hoehe, tief', ((0.86, 0.18), (0.92, 0.12)))
def test_down_from_a_worktop(world, huelle, hoehe, tief):
    """Über einer Küchenzeile hält der Arm still, bis der Roboter zurück ist. Der gerade Weg nach unten ginge durch die Platte."""
    davor = vor(world, 0.40, hoehe)
    ort = davor.table_front_x + tief, -0.05
    ding = szene.Cylinder('ziel', (*ort, davor.table_top_z + 0.0585), 0.0345, 0.113)
    pruefer = erreichbar.Pruefer(world, raster=0.008)
    griffe = pruefer.strecken(griff.candidates(ort, davor.table_top_z + UNTEN, griffablauf.HOCH_HALTEN))
    g, haltungen = next(pruefer.freie(davor, griffe, ding))
    n = math.radians(g.pitch_deg)
    start, ziel, scene = aufrecht.mit_hand(world.arm, haltungen[-1][:4], n, haltungen[-1][4])[0], aufrecht.fahrhaltung(n), vor(world, 0.68, hoehe)
    suche = aufrecht.Wegsuche(raum(world, scene, huelle, n), np.random.default_rng(0))
    assert suche.geht(start, ziel) is None
    pruefen(world, scene, suche.suchen(start, ziel), n, start, ziel)
    # Ohne den Zwischenhalt findet er auch einen, es dauert nur länger.
    pruefen(world, scene, suche.suchen(start, ziel, sekunden=60.0, ueber=()), n, start, ziel)


def test_it_keeps_out_of_what_nobody_has_seen(world, huelle):
    """Hinter der Kante gilt alles als belegt, bis die Handkamera es gesehen hat."""
    scene = vor(world, 0.42, 0.75)
    start, ziel = aufrecht.fahrhaltung(), aufrecht.mit_hand(world.arm, np.radians([-5.4, 41.2, -0.1, 75.2]), 0.0, math.pi / 2)[0]
    offen = aufrecht.Wegsuche(raum(world, scene, huelle), np.random.default_rng(0)).suchen(start, ziel)
    pruefen(world, scene, offen, 0.0, start, ziel)
    unbekannt = replace(scene, obstacles=scene.obstacles + (karte.Karte(scene),))
    suche = aufrecht.Wegsuche(raum(world, unbekannt, huelle), np.random.default_rng(0))
    begonnen = time.monotonic()
    assert suche.suchen(start, ziel) is None and time.monotonic() - begonnen < 1.0      # Das Ziel selbst liegt darin
    dahinter = aufrecht.mit_hand(world.arm, np.radians([-5.4, 37.7, -0.1, 80.0]), 0.0, math.pi / 2)[0]
    davor = aufrecht.mit_hand(world.arm, np.radians([-60.0, 0.0, 0.0, 70.0]), 0.0, math.pi / 2)[0]
    assert not suche.raum.frei(dahinter)[0]
    pruefen(world, unbekannt, suche.suchen(start, davor), 0.0, start, davor, luft=karte.ZELLE / 2)


def test_a_pose_in_which_the_object_hits_the_arm_itself_is_not_free(world, huelle):
    """Eine Dose kommt dem eigenen Arm nie nahe, eine hohe Flasche schon, wenn der Greifer sie von schräg oben hält."""
    arm, rng, n = world.arm, np.random.default_rng(3), 0.7
    q = aufrecht.mit_hand(arm, arm.lower[:4] + rng.random((400, 4)) * (arm.upper[:4] - arm.lower[:4]), n, math.pi / 2)
    q = q[np.isfinite(q).all(axis=1)]
    flasche = szene.Cylinder('ziel', (0.0, 0.0, 0.0), 0.0375, 0.30)
    haut = held_surface(flasche, UNTEN, 0.008, n)
    frei = aufrecht.Raum(world, replace(world.scene, obstacles=()), aufrecht.Ding.aus(flasche, UNTEN, n), haut, huelle).frei(q)
    eng = []
    for haltung in q:
        lagen = arm.links(haltung)
        hand = lagen[-1][0] @ arm.grasp
        nah = cKDTree(haut @ hand[:3, :3].T + hand[:3, 3])
        eng.append(min(nah.query(huelle.fein[k] @ lagen[k - 1][0][:3, :3].T + lagen[k - 1][0][:3, 3])[0].min() for k in (2, 3, 4, 5)))
    eng = np.array(eng)
    assert (eng < 0.008).sum() > 5 and not frei[eng < 0.008].any()
    assert frei[eng > 0.020].all()


def test_the_timetable_keeps_every_joint_within_its_limits(world, huelle):
    scene = vor(world, 0.68, 0.75)
    weg = aufrecht.Wegsuche(raum(world, scene, huelle), np.random.default_rng(0)).suchen(am_tisch(world), aufrecht.fahrhaltung())
    zeiten, tempo, gas = aufrecht.fahrplan(weg)
    assert zeiten[0] == 0.0 and np.all(np.diff(zeiten) > 0) and 3.0 < zeiten[-1] < 12.0
    assert np.abs(tempo).max() <= aufrecht.TEMPO * 1.001 and np.abs(gas).max() <= aufrecht.BESCHLEUNIGUNG * 1.05
    np.testing.assert_allclose((tempo[0], tempo[-1]), 0.0, atol=1e-9)
    # Fährt er so schnell wie angegeben, kommt er auch dort an.
    gefahren = np.vstack([np.zeros(6), np.cumsum((tempo[1:] + tempo[:-1]) / 2 * np.diff(zeiten)[:, None], axis=0)])
    assert np.degrees(np.abs(weg[0] + gefahren - weg)).max() < 1.0
    # Kein Gelenk könnte schneller: Fast überall ist eines am Anschlag.
    voll = np.maximum(np.abs(tempo).max(axis=1) / aufrecht.TEMPO, np.abs(gas).max(axis=1) / aufrecht.BESCHLEUNIGUNG)
    assert np.mean(voll > 0.9) > 0.8
