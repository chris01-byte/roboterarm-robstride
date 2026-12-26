"""Fahrten lassen 10 mm Luft: Geplant wird mit dickerem Tisch, und ohne passende Bahn bleibt der Arm stehen.

Braucht die ROS-Nachrichten, aber keinen laufenden Knoten: Planung und Abstände stellt der Test selbst.
"""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

from roboterarm_nachmessen import ablauf  # noqa: E402
from roboterarm_planning import erreichbar, griff, griffablauf, karte, szene  # noqa: E402

NAH, FREI = [[0.1] * 6, [0.5] * 6], [[0.2] * 6, [0.5] * 6]
TISCH, BODEN = szene.Box('tisch', (0.5, 0.0, -0.4), (0.5, 1.2, 0.04)), szene.Box('boden', (0.0, 0.0, -1.0), (3.0, 3.0, 0.01))
DOSE = szene.Cylinder('ziel', (0.4, 0.0, -0.3), 0.03, 0.1)


def bahn(positionen, ok=True):
    return SimpleNamespace(ok=ok, positions=positionen, end=positionen[-1], pipeline='ompl', duration=1.0)


@pytest.fixture
def looker(monkeypatch):
    """Looker ohne ROS. bahnen: was die Planung der Reihe nach liefert. gefragt: die zusätzlichen Körper je Planung.
    pilz: ob Pilz dabei gefragt wurde. gefahren: was der Arm wirklich fuhr."""
    monkeypatch.setattr(ablauf, 'too_near', lambda *a, **k: ('arm_link6', 'tisch', 0.003) if a[3] is NAH else None)
    monkeypatch.setattr(ablauf, 'check_path', lambda *a, **k: None)
    monkeypatch.setattr(ablauf, 'clearances', lambda g, s, j, q, margin, **k: {('arm_link6', 'tisch'): 0.003} if q is NAH[0] else {})
    welt = SimpleNamespace(geometry=None, scene=SimpleNamespace(obstacles=[TISCH, BODEN]))
    out = ablauf.Looker(SimpleNamespace(create_subscription=lambda *a: None), None, welt)
    out.joints, out.bahnen, out.gefragt, out.pilz, out.gefahren = [0.0] * 6, [], [], [], []

    def joints(_q, start=None, extra=(), pilz=True):
        out.gefragt.append([b.name for b in extra])
        out.pilz.append(pilz)
        return out.bahnen.pop(0), None
    out.planer = SimpleNamespace(start=lambda q: q, joints=joints, execute=lambda r: out.gefahren.append(r) or 1)
    return out


def test_geplant_wird_mit_dickerem_tisch_und_gegenstand(looker):
    gut = bahn(FREI)
    looker.bahnen = [gut]
    assert looker.drive([0.5] * 6, extra=[DOSE])[0] and looker.gefahren == [gut]
    assert looker.gefragt == [['luft_tisch', 'luft_ziel']]


def test_steht_der_arm_schon_zu_nah_plant_er_ohne_und_nimmt_die_erste_bahn_mit_abstand(looker):
    gut = bahn(FREI)
    looker.bahnen = [bahn([[0.0] * 6], ok=False)] * ablauf.MIT_LUFT + [bahn(NAH), bahn([[0.0] * 6], ok=False), gut, bahn(FREI)]
    assert looker.drive([0.5] * 6)[0] and looker.gefahren == [gut] and len(looker.bahnen) == 1
    assert looker.gefragt == [['luft_tisch']] * ablauf.MIT_LUFT + [[]] * 3


def test_ohne_bahn_mit_abstand_bleibt_der_arm_stehen(looker):
    alle = ablauf.MIT_LUFT + ablauf.OHNE_LUFT
    looker.bahnen = [bahn(NAH)] + [bahn([[0.0] * 6], ok=False)] * (alle - 1)
    ok, text = looker.drive([0.5] * 6)
    assert not ok and looker.gefahren == [] and looker.bahnen == []
    assert text == 'keine Bahn mit 10 mm Abstand, arm_link6 käme bis auf 3 mm an tisch'

    looker.bahnen = [bahn([[0.0] * 6], ok=False)] * alle
    ok, text = looker.drive([0.5] * 6)
    assert not ok and looker.gefahren == [] and text.startswith('kein Weg')


def test_pilz_wird_je_durchgang_nur_einmal_gefragt(looker):
    """Pilz plant für dieselbe Fahrt immer dieselbe Bahn. Ist sie zu knapp, muss OMPL suchen (Griff 39 der Serie, 24.12.2026)."""
    looker.bahnen = [bahn(NAH)] * (ablauf.MIT_LUFT + ablauf.OHNE_LUFT)
    assert not looker.drive([0.5] * 6)[0]
    assert looker.pilz == [True] + [False] * (ablauf.MIT_LUFT - 1) + [True] + [False] * (ablauf.OHNE_LUFT - 1)


def test_ohne_winkel_wird_moveit_gar_nicht_erst_gefragt(looker):
    looker.joints = [float('nan')] * 6
    assert looker.drive([0.5] * 6) == (False, 'der Arm meldet keine Winkel')
    assert looker.gefragt == [] and looker.gefahren == []


def test_ohne_abstand_gilt_nur_die_beruehrung_wie_frueher(looker):
    erste = bahn(NAH)
    looker.bahnen = [erste]
    assert looker.drive([0.5] * 6, margin=0.0)[0] and looker.gefahren == [erste] and looker.gefragt == [[]]


def test_beim_griff_zaehlen_alle_stellungen_vom_vorgriff_nur_das_ende(looker):
    knapp_unterwegs = bahn([[0.3] * 6, NAH[0], [0.4] * 6])
    assert looker.enough_room('Vorgriff', knapp_unterwegs) and not looker.enough_room('Anfahrt', knapp_unterwegs)
    assert not looker.enough_room('Vorgriff', bahn([[0.3] * 6, NAH[0]]))
    assert looker.enough_room('Anheben', bahn(FREI))


def test_mit_der_gemessenen_flaeche_plant_und_prueft_er_ab_sofort(looker):
    """Der alte Tisch darf nirgends übrig bleiben, weder in der Planung noch in der eigenen Prüfung."""
    hoch, bekommen = szene.Box('tisch', (0.8, 0.0, -0.6), (0.8, 2.4, 0.9), 0.05), []
    looker.planer.add = lambda bodies: bekommen.extend(bodies)
    looker.use(SimpleNamespace(obstacles=[BODEN, hoch]))
    assert bekommen == [hoch] and looker.world.scene.obstacles == [BODEN, hoch]
    assert ('arm_base_link', 'tisch') in looker.skip
    looker.bahnen = [bahn(FREI)]
    dicker = []
    joints = looker.planer.joints
    looker.planer.joints = lambda q, extra=(), **k: dicker.extend(extra) or joints(q, extra=extra, **k)
    assert looker.drive([0.5] * 6)[0] and dicker == [szene.grown(hoch, ablauf.ABSTAND)]


@pytest.fixture
def mit_karte(looker):
    """Derselbe Looker vor dem Tisch der Prüfszene. bekommen, entfernt: was MoveIt in die Szene gestellt oder genommen wurde."""
    looker.bekommen, looker.entfernt = [], []
    looker.planer.add = lambda bodies: looker.bekommen.append([b.name for b in bodies])
    looker.planer.remove = lambda names: looker.entfernt.extend(names)
    looker.leer = szene.load()
    looker.karte = karte.Karte(looker.leer)
    looker.use(replace(looker.leer, obstacles=looker.leer.obstacles + (looker.karte,)))
    return looker


def test_die_karte_wird_mit_abstand_geplant_und_geht_mit_der_flaeche(mit_karte):
    assert mit_karte.bekommen == [['tisch', 'karte']] and ('arm_base_link', 'karte') in mit_karte.skip
    mit_karte.bahnen = [bahn(FREI)]
    assert mit_karte.drive([0.5] * 6)[0]
    assert mit_karte.gefragt == [['luft_tisch', 'luft_karte']]
    assert [b.name for b in mit_karte.ohne_karte().obstacles] == [b.name for b in mit_karte.leer.obstacles]
    mit_karte.use(mit_karte.leer)                                       # der Roboter steht woanders
    assert mit_karte.entfernt == ['karte'] and mit_karte.bekommen[-1] == ['tisch']


def test_beim_griff_darf_der_arm_nur_in_keine_gesperrte_zelle(looker, monkeypatch):
    """Den Abstand prüft schon umsehen.py. MoveIts Winkel weichen um ein Haar ab, ein Punkt kann in die Nachbarzelle rutschen."""
    halb = karte.ZELLE / 2
    for koerper, weit, geht in (('karte', halb, True), ('karte', 0.0, False), ('tisch', 0.009, False), ('tisch', 0.010, True)):
        monkeypatch.setattr(ablauf, 'clearances', lambda *a, **k: {('arm_link6', koerper): weit})
        assert looker.enough_room('Anfahrt', bahn(FREI)) is geht, (koerper, weit)


def test_nach_tragen_am_tisch_nur_wenn_dort_platz_ist(mit_karte):
    haut = np.zeros((1, 3))
    gehalten = [('arm_grasp_point', 'ziel_gehalten', haut)]
    platz, gefragt = [False], []
    mit_karte.umsicht = SimpleNamespace(kommt_zurueck=lambda k, q, ding: gefragt.append((k, q, ding)) or platz[0])
    ok, text = mit_karte.tragen_am_tisch(gehalten)
    assert not ok and 'steht etwas' in text and mit_karte.gefahren == []
    assert gefragt[0][0] is mit_karte.karte and gefragt[0][1] is griffablauf.TRAGEN_AM_TISCH and gefragt[0][2] is haut
    platz[0] = True
    mit_karte.bahnen = [bahn(FREI)]
    assert mit_karte.tragen_am_tisch(gehalten)[0] and len(mit_karte.gefahren) == 1
    hoch = replace(mit_karte.world.scene, table_top_z=griffablauf.AM_TISCH_BIS + 0.05)
    mit_karte.use(hoch)
    assert mit_karte.tragen_am_tisch(gehalten) == (False, 'die Fläche ist zu hoch dafür')


@pytest.mark.parametrize('geplant', [True, False])
def test_nach_dem_umsehen_ist_der_griff_geplant_und_der_gegenstand_steht_einzeln(mit_karte, monkeypatch, geplant):
    neu, g = karte.Karte(mit_karte.leer), griff.candidates((0.4, 0.0), -0.2, 0.08)[0]
    winkel = [np.full(6, float(i)) for i in range(erreichbar.HERAN + 3)]
    fuer_moveit = karte.Karte(mit_karte.leer)
    mit_karte.gestellt = []
    mit_karte.planer.add = lambda bodies: (mit_karte.gestellt.extend(bodies), mit_karte.bekommen.append([b.name for b in bodies]))
    fund = SimpleNamespace(karte=neu, fuer_moveit=fuer_moveit, ziel=DOSE, wahl=[(g, winkel)], messung=SimpleNamespace(center=np.array([0.4, 0.0, -0.26])))
    versucht = []

    def plan_grasp(planer, name, center, hoehe, start, check=None, body=None, grasps=None):
        versucht.append((name, hoehe, check, body, grasps))
        return SimpleNamespace(ok=geplant, grasp=grasps[0][0])          # mit dem Weg weiter nach oben, siehe hold

    def erkunden(umsicht, scene, ort, art, fahren, aufnehmen, planen, daneben):
        assert all(b.name != 'karte' for b in scene.obstacles) and (ort, art, daneben) == ((0.4, 0.0), 'dose', 0.02)
        mit_karte.bahnen = [bahn(FREI)]
        assert fahren([0.5] * 6, mit_karte.world.scene) and len(mit_karte.gefragt[-1]) == 2
        fund.plan = planen(fund)
        return fund
    monkeypatch.setattr(ablauf.umsehen, 'Umsicht', lambda world: SimpleNamespace(passt=lambda scene: True))
    monkeypatch.setattr(ablauf.umsehen, 'erkunden', erkunden)
    monkeypatch.setattr(ablauf.griffablauf, 'plan_grasp', plan_grasp)
    assert mit_karte.umsehen((0.4, 0.0), 'dose', 0.03, 0.02) is fund and bool(fund.plan) is geplant
    assert mit_karte.world.scene.obstacles[-1] is neu and ['ziel'] in mit_karte.bekommen
    assert [b for b in mit_karte.gestellt if b.name == 'karte'][-1] is fuer_moveit      # geprüft wird mit der anderen
    (name, hoehe, check, body, [(erster, dort)]), = versucht
    assert (name, hoehe, check, body) == ('ziel', -0.2, mit_karte.enough_room, DOSE) and dort is winkel[erreichbar.HERAN]
    assert erster.lift == pytest.approx((*g.position[:2], -0.17)) and erster.hold == g.lift      # zum Wiegen erst 3 cm
    if geplant:
        assert fund.halten == g.lift and 'ziel' not in mit_karte.entfernt
    else:
        assert mit_karte.entfernt == ['ziel']


def test_nachgestellt_wird_um_so_viel_wie_der_arm_haengt(looker):
    gefragt = []
    looker.planer.trim = lambda q, ist: gefragt.append((list(q), list(ist))) or ''
    looker.joints = np.full(6, 0.28)
    assert looker.nachstellen([0.3] * 6) == (True, 'um 1.1°') and gefragt == [([0.3] * 6, [0.28] * 6)]
    looker.nachstellen([0.3] * 6, [0.29] * 6)
    assert gefragt[-1][1] == [0.29] * 6
    looker.planer.trim = lambda q, ist: 'warum nicht'
    assert looker.nachstellen([0.3] * 6) == (False, 'warum nicht')


def test_zurueck_geht_es_nur_die_letzte_bahn_und_nur_einmal(looker):
    zurueck = []
    looker.planer.drive_back = lambda result: zurueck.append(result) or True
    assert not looker.drive_back()[0]
    looker.bahnen = [bahn(FREI)]
    assert looker.drive([0.5] * 6)[0]
    letzte = looker.last
    assert looker.drive_back()[0] and zurueck == [letzte]
    assert not looker.drive_back()[0] and len(zurueck) == 1


def test_nach_einer_fahrt_des_hubs_werden_die_blicke_neu_ausgesucht(mit_karte, monkeypatch):
    """Dann steht der Körper des Roboters anders zum Arm, und manche Haltung stieße an ihn."""
    gebaut = []

    def umsicht(world):
        gebaut.append(world.scene)
        return SimpleNamespace(passt=lambda scene, wie=world.scene: scene.table_top_z == wie.table_top_z)
    monkeypatch.setattr(ablauf.umsehen, 'Umsicht', umsicht)
    monkeypatch.setattr(ablauf.umsehen, 'erkunden', lambda *a: SimpleNamespace(karte=karte.Karte(mit_karte.leer), fuer_moveit=None))
    for tiefer, wie_oft in ((0.0, 1), (0.0, 1), (0.2, 2)):
        mit_karte.use(replace(mit_karte.leer, table_top_z=mit_karte.leer.table_top_z + tiefer))
        mit_karte.umsehen((0.4, 0.0), 'dose')
        assert len(gebaut) == wie_oft


def test_mehrere_bilder_werden_zu_einem(looker, monkeypatch):
    def bild(*mm):
        return SimpleNamespace(encoding='16UC1', height=1, width=4, step=8, data=np.array(mm, np.uint16).tobytes())
    monkeypatch.setattr(looker, '_fresh', lambda n: [bild(400, 0, 0, 500), bild(410, 0, 300, 502), bild(700, 0, 300, 0)])
    looker.world.arm = SimpleNamespace(camera=lambda q: 'Lage', link6=lambda q: 'Glied')
    looker.world.gripper_filter = lambda glied: glied
    lage, tiefe, anzahl, finger = looker.pictures()
    assert (lage, anzahl, finger) == ('Lage', 3, 'Glied')
    assert np.allclose(tiefe, [[0.410, 0.0, 0.300, 0.501]])
    monkeypatch.setattr(looker, '_fresh', lambda n: [])
    with pytest.raises(RuntimeError, match='kein Tiefenbild'):
        looker.pictures()
