"""Wege mit senkrechtem Gegenstand (aufrecht.py), ohne ROS."""
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from scipy import ndimage
from scipy.spatial import cKDTree

SRC = Path(__file__).resolve().parents[2]
for package in ('roboterarm_planning', 'roboterarm_nachmessen', 'roboterarm_kalibrierung'):
    sys.path.insert(0, str(SRC / package))

from roboterarm_planning import aufrecht, erreichbar, flaeche, griff, griffablauf, karte, szene  # noqa: E402
from roboterarm_planning.koerper_pruefen import JOINTS  # noqa: E402
from roboterarm_planning.pruefung import check_path, clearances, held_surface, too_near  # noqa: E402

DOSE = szene.Cylinder('ziel', (0.0, 0.0, 0.0), 0.0325, 0.115)
UNTEN = 0.06


@pytest.fixture(scope='module')
def world():
    from roboterarm_nachmessen import kuenstlich
    return kuenstlich.World()


@pytest.fixture(scope='module')
def schmal():
    """Ohne den breitesten Teil der Glocke: An ihm steht die Hand des Beispielkörpers in der Fahrhaltung nur 6 mm. HomeMYs ist schmaler."""
    from roboterarm_nachmessen import kuenstlich
    world = kuenstlich.World()
    world.scene = replace(world.scene, obstacles=tuple(b for b in world.scene.obstacles if b.name not in ('koerper_glocke_5', 'koerper_glocke_6')))
    return world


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
    assert np.degrees(np.abs(np.diff(weg, axis=0))).max() < 4.01
    assert np.degrees(aufrecht.kippt(world.arm, (weg[1:] + weg[:-1]) / 2, neigung)).max() < 0.1, 'auch dazwischen'
    np.testing.assert_allclose((weg[0], weg[-1]), (start, ziel), atol=1e-9)
    assert np.all(weg >= world.arm.lower - 1e-6) and np.all(weg <= world.arm.upper + 1e-6)
    traegt = [('arm_grasp_point', 'dose', gehalten(neigung))]
    fuss = {('arm_base_link', b.name) for b in scene.obstacles}
    hit = check_path(world.geometry, scene, JOINTS, weg, skip=fuss, attached=traegt)
    assert hit is None, hit[1:3]
    # Luft ist der wirkliche Abstand, wie beim Fahren (ablauf.Looker.near). check_path(margin=…) nimmt einen in jede Richtung
    # größeren Quader, schräg über Eck verlangt das bis zum 1,7-Fachen. Daran scheiterten 2 von 60 Wegen, die 12 mm Luft hatten.
    for q in (weg[0], weg[-1]):
        assert not clearances(world.geometry, scene, JOINTS, q, luft, skip=fuss, attached=traegt)
    eng = too_near(world.geometry, scene, JOINTS, weg, luft, skip=fuss, attached=traegt, step_deg=1.0)
    assert eng is None, eng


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


def test_there_is_a_timetable_for_every_path():
    """Auch mit scharfen Ecken, wenn er auf demselben Weg umkehrt, und mit winzigen Schritten. Einmal kamen 154 500 s heraus."""
    rng = np.random.default_rng(0)
    gerade = np.linspace(0.0, 1.0, 40)[:, None] * [0.8, 0.0, -0.5, 0.3, 0.0, 0.1]
    hin_und_her = np.vstack([gerade, gerade[-2::-1]])
    ecke = np.vstack([gerade, gerade[-1] + gerade[1:, [2, 0, 1, 4, 3, 5]]])
    winzig = np.vstack([gerade[:20], gerade[19] + 1e-4 * gerade[1:5], gerade[20:]])
    zittert = gerade + rng.normal(0.0, 0.002, gerade.shape)
    for weg in (gerade, hin_und_her, ecke, winzig, zittert, gerade[:2], gerade[[0, -1]], gerade[:3], ecke[::3]):
        zeiten, tempo, gas = aufrecht.fahrplan(weg)
        lang = np.abs(np.diff(weg, axis=0)).max(axis=1).sum()
        assert len(zeiten) == len(weg) and np.all(np.diff(zeiten) > 0) and zeiten[-1] < 4.0 + 8.0 * lang / aufrecht.TEMPO
        assert np.abs(tempo).max() <= aufrecht.TEMPO * 1.001 and np.isfinite(gas).all() and not tempo[0].any() and not tempo[-1].any()


def test_moveit_has_nothing_against_the_paths_found(schmal, huelle):
    """MoveIt plant mit gröberen Körpern. Vor der Fläche streifte ihre Hülle oft gerade so die Vorderseite."""
    scene, rng = vor(schmal, 0.42, 0.88), np.random.default_rng(1)
    dicht = erreichbar.Pruefer(schmal, raster=0.004).huelle
    suche, start, n, gefunden = aufrecht.Wegsuche(raum(schmal, scene, huelle, 0.35), rng), aufrecht.fahrhaltung(0.35), 0.35, 0
    arm, fuss = schmal.arm, {('arm_base_link', b.name) for b in scene.obstacles}
    while gefunden < 5:
        ziel = aufrecht.mit_hand(arm, arm.lower[:4] + rng.random(4) * (arm.upper[:4] - arm.lower[:4]), n, math.pi / 2)[0]
        hoch = np.isfinite(ziel).all() and (arm.links(ziel)[-1][0] @ arm.grasp)[2, 3] > scene.table_top_z + 0.15
        suche.raum.anpassen()
        if not hoch or not suche.raum.frei(ziel)[0]:
            continue
        weg = suche.suchen(start, ziel)
        if weg is not None:
            gefunden += 1
            assert check_path(dicht, scene, JOINTS, weg, skip=fuss) is None


@pytest.fixture(scope='module')
def netz(schmal, huelle):
    return netz_vor(schmal, vor(schmal, 0.42, 0.75), huelle, 0)


def netz_vor(schmal, scene, huelle, saat):
    """Ein Wegenetz vor einem Tisch, den noch niemand gesehen hat, dazu eine Haltung über der Platte."""
    k = karte.Karte(scene)
    leer, rng = raum(schmal, scene, huelle, 0.35), np.random.default_rng(saat)
    n = aufrecht.Wegenetz(leer, k, aufrecht.fahrhaltung(0.35), rng)
    arm = schmal.arm
    q = aufrecht.mit_hand(arm, arm.lower[:4] + rng.random((40000, 4)) * (arm.upper[:4] - arm.lower[:4]), 0.35, math.pi / 2)
    q = q[np.isfinite(q).all(axis=1)]
    ort = (arm.links(q)[-1] @ arm.grasp)[:, :3, 3] - [scene.table_front_x, -0.05, scene.table_top_z]
    q = q[np.all(np.abs(ort - [0.11, 0.0, 0.14]) < [0.03, 0.05, 0.03], axis=1)]
    return n, scene, int(n.dazu(q[leer.frei(q)][0])[0])


def neues_bild(netz_, scene, schmal, huelle):
    netz_.neues_bild(raum(schmal, replace(scene, obstacles=scene.obstacles + (netz_.karte,)), huelle, 0.35))


def test_what_the_network_wants_to_see_is_enough(schmal, huelle, netz):
    """Sieht er frei, was auf dem besten Weg noch fehlte, geht er dort entlang, und die unabhängige Prüfung ist einverstanden."""
    n, scene, ziel = netz
    n.karte.zustand[:] = karte.UNBEKANNT
    n.karte.zustand[karte.KANTE:, :, :karte.OBEN] = karte.FREI
    n.karte.bilder += 1
    neues_bild(n, scene, schmal, huelle)
    _, kette, fehlt = n.weg(n.start, [ziel])
    assert kette[0] == n.start and kette[-1] == ziel and fehlt > 1000
    assert n.weg(n.start, [ziel], gesehen=True) is None, 'über der Platte sah noch niemand etwas'
    maske = n.ungesehen(kette)
    assert 1000 < maske.sum() < 0.1 * maske.size
    n.karte.zustand[ndimage.binary_dilation(maske, iterations=2)] = karte.FREI      # die Kamera sieht nie nur einzelne Zellen
    neues_bild(n, scene, schmal, huelle)
    _, kette, fehlt = n.weg(n.start, [ziel], gesehen=True)
    assert fehlt == 0
    weg = n.fertig(kette)
    pruefen(schmal, replace(scene, obstacles=scene.obstacles + (n.karte,)), weg, 0.35, n.q[n.start], n.q[ziel], luft=karte.ZELLE / 2 - 1e-6)


def test_the_network_goes_around_what_was_seen(schmal, huelle, netz):
    n, scene, ziel = netz
    n.karte.zustand[:] = karte.FREI
    neues_bild(n, scene, schmal, huelle)
    _, kette, _ = n.weg(n.start, [ziel])
    vorher = n.fertig(kette)
    hand = (schmal.arm.links(vorher)[-1] @ schmal.arm.grasp)[:, :3, 3]
    mitte = next(z[0] for z, _ in (n.karte.zellen(p[None]) for p in hand[:-1]) if len(z) and z[0][0] > karte.KANTE)
    n.karte.zustand[tuple(slice(max(0, m - 3), m + 4) for m in mitte)] = karte.BELEGT     # dort schwebt jetzt etwas von 3 cm
    n.karte._weg = None
    neues_bild(n, scene, schmal, huelle)
    _, kette, fehlt = n.weg(n.start, [ziel])
    assert fehlt == 0
    voll = replace(scene, obstacles=scene.obstacles + (n.karte,))
    pruefen(schmal, voll, n.fertig(kette), 0.35, n.q[n.start], n.q[ziel])
    n.sperren(*kette[-2:])                                      # MoveIt mag diesen nicht: Dann kommt ein anderer, bis zum nächsten Bild
    assert n.weg(n.start, [ziel])[1][-2:] != kette[-2:]
    neues_bild(n, scene, schmal, huelle)
    assert n.weg(n.start, [ziel])[1][-2:] == kette[-2:]


@pytest.mark.parametrize('saat', range(3))
def test_beside_a_wall_the_network_finds_the_narrow_way(schmal, huelle, saat):
    """Neben einer Wand kommt er vor der Fläche nur mit ganz gebeugtem J4 hoch (Fund der L2-Sitzung, 29.12.2026)."""
    scene = flaeche.mit_seiten(vor(schmal, 0.42, 0.90), (-0.32, 0.80, -0.10))
    n, scene, ziel = netz_vor(schmal, scene, huelle, saat)
    n.karte.zustand[:] = karte.FREI
    neues_bild(n, scene, schmal, huelle)
    bestes = n.weg(n.start, [ziel])
    assert bestes is not None
    pruefen(schmal, scene, n.fertig(bestes[1]), 0.35, n.q[n.start], n.q[ziel])
