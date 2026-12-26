"""Fahrten lassen 10 mm Luft: Geplant wird mit dickerem Tisch, und ohne passende Bahn bleibt der Arm stehen.

Braucht die ROS-Nachrichten, aber keinen laufenden Knoten: Planung und Abstände stellt der Test selbst.
"""
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

from roboterarm_nachmessen import ablauf  # noqa: E402
from roboterarm_planning import szene  # noqa: E402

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
