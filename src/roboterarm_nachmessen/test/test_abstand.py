"""Fahrten lassen 10 mm Luft: Geplant wird mit dickerem Tisch, und ohne passende Bahn bleibt der Arm stehen.

Braucht die ROS-Nachrichten, aber keinen laufenden Knoten: Planung und Abstände stellt der Test selbst.
"""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip('rclpy')
pytest.importorskip('moveit_msgs')

from roboterarm_nachmessen import ablauf, umsehen  # noqa: E402
from roboterarm_planning import erreichbar, flaeche, griff, griffablauf, karte, szene  # noqa: E402
from roboterarm_planning.planer import Result  # noqa: E402

NAH, FREI = [[0.1] * 6, [0.5] * 6], [[0.2] * 6, [0.5] * 6]
TISCH, BODEN = szene.Box('tisch', (0.5, 0.0, -0.4), (0.5, 1.2, 0.04)), szene.Box('boden', (0.0, 0.0, -1.0), (3.0, 3.0, 0.01))
DOSE = szene.Cylinder('ziel', (0.4, 0.0, -0.3), 0.03, 0.1)


class Bahn(Result):
    positions = end = ok = duration = None


def bahn(positionen, ok=True):
    out = Bahn(None, pipeline='ompl')
    out.ok, out.positions, out.end, out.duration = ok, positionen, positionen[-1], 1.0
    return out


@pytest.fixture
def looker(monkeypatch):
    """Looker ohne ROS. bahnen: was die Planung der Reihe nach liefert. gefragt: die zusätzlichen Körper je Planung.
    pilz: ob Pilz dabei gefragt wurde. gefahren: was der Arm wirklich fuhr. beginn: wo der Arm steht, None: wie er meldet.
    luft: ab welchem Punkt der Arm auf jeder Fahrt frei war. eng: {Punkt: so nah kommt jede Bahn dort dem Tisch, m}."""
    def along(g, s, j, positionen, margin, **k):
        def nah(i):
            return {('arm_link6', 'tisch'): out.eng[i]} if i in out.eng else {}
        dazwischen = {('arm_link6', 'tisch'): 0.003} if positionen is NAH else {}
        return [(0, positionen[0], nah(0)), (0, None, dazwischen), *((i, positionen[i], nah(i)) for i in range(1, len(positionen)))]
    monkeypatch.setattr(ablauf, 'along', along)
    monkeypatch.setattr(ablauf, 'check_path', lambda *a, **k: None)
    monkeypatch.setattr(ablauf, 'clearances', lambda g, s, j, q, margin, **k: {('arm_link6', 'tisch'): 0.003} if q is NAH[0] else {})
    welt = SimpleNamespace(geometry=None, scene=SimpleNamespace(obstacles=[TISCH, BODEN]))
    out = ablauf.Looker(SimpleNamespace(create_subscription=lambda *a: None), None, welt)
    out.joints, out.bahnen, out.gefragt, out.pilz, out.gefahren, out.beginn, out.luft, out.eng = [0.0] * 6, [], [], [], [], None, [], {}

    def joints(_q, start=None, extra=(), pilz=True):
        out.gefragt.append([b.name for b in extra])
        out.pilz.append(pilz)
        geplant = out.bahnen.pop(0)
        out.beginn = geplant.positions[0]
        return geplant, None
    out.planer = SimpleNamespace(start=lambda q: q if out.beginn is None else out.beginn, joints=joints, reference=lambda: None,
                                 execute=lambda r, free_from: out.luft.append(free_from) or out.gefahren.append(r) or 1)
    return out


@pytest.mark.parametrize('eng, ab', [({}, 0), ({0: 0.004}, 1), ({0: 0.004, 1: 0.004}, 2), ({2: 0.004}, None), ({0: 0.015, 2: 0.015}, 0)])
def test_frei_ist_der_arm_ab_dort_wo_er_bis_zum_ende_einen_zentimeter_luft_hat(looker, eng, ab):
    """Der Wächter meldet ihn dort als frei (contracts/frei.md). Endet er zu nah an etwas, ist er es nirgends."""
    looker.eng, looker.bahnen = eng, [bahn([[0.2] * 6, [0.3] * 6, [0.5] * 6])]
    assert looker.drive([0.5] * 6, margin=0.02)[0] and looker.luft == [ab]


def test_vorher_gefragt_sagt_die_pruefung_dasselbe_wie_beim_fahren(looker, monkeypatch):
    """Wer eine Bahn für später plant, fragt vorher. So steht der Arm nicht erst über dem Platz, wenn sie nicht geht."""
    looker.beginn = FREI[0]
    assert looker.touches(bahn(FREI)) == ''
    monkeypatch.setattr(ablauf, 'check_path', lambda *a, **k: (3, 'ziel_gehalten', 'karte', None))
    text = looker.touches(bahn(FREI))
    assert 'karte' in text and 'ziel_gehalten' in text and looker.run(bahn(FREI)) == (False, text) and looker.gefahren == []


def test_eine_bahn_die_niemand_auf_luft_geprueft_hat_ist_arbeit(looker):
    looker.beginn = FREI[0]
    assert looker.run(bahn(FREI))[0] and looker.luft == [None]
    looker.bahnen = [bahn(FREI), bahn(FREI)]
    assert looker.drive([0.5] * 6, margin=0.0)[0] and looker.drive([0.5] * 6, margin=0.005)[0]
    assert looker.luft[1:] == [None, None], 'weniger als ein Zentimeter reicht nicht'


@pytest.mark.parametrize('zur_karte, davon_gesehen, zum_tisch, frei', [
    (None, None, None, True), (None, None, 0.004, False), (0.006, None, None, True), (0.006, 0.006, None, False), (0.001, None, None, False)])
def test_neben_ungesehenem_ist_der_arm_frei_neben_gesehenem_erst_mit_einem_zentimeter(looker, monkeypatch, zur_karte, davon_gesehen,
                                                                                    zum_tisch, frei):
    """In der Karte gilt beides als belegt. Nur aus dem, was niemand gesehen hat, muss er bloß draußen bleiben."""
    gesehenes = SimpleNamespace(name='karte')
    voll = SimpleNamespace(name='karte', nur_belegtes=lambda: gesehenes)
    looker.world.scene = replace(szene.load(), obstacles=(TISCH, voll))

    def clearances(geometry, scene, joints, q, bis, attached=()):
        assert scene.obstacles == (gesehenes,) and bis == ablauf.ABSTAND and attached == ('Dose',)
        return {} if davon_gesehen is None else {('arm_link6', 'karte'): davon_gesehen}
    monkeypatch.setattr(ablauf, 'clearances', clearances)
    nah = {('arm_link6', name): d for name, d in (('karte', zur_karte), ('tisch', zum_tisch)) if d is not None}
    assert looker.air([0.1] * 6, nah, ('Dose',)) == frei


def test_mit_dickerer_karte_genuegt_es_aus_ungesehenem_draussen_zu_bleiben(looker):
    """Nach dem Wegfahren ist alles Gesperrte schon 1 cm dicker. Was jemand gesehen hat, bekommt trotzdem seinen Zentimeter."""
    strecke, alle = [[0.2] * 6, [0.3] * 6, [0.5] * 6], ablauf.MIT_LUFT + ablauf.OHNE_LUFT
    looker.eng = {1: 0.004}
    for ungesehen, nur_gesehenes, geht in ((True, True, True), (True, False, False), (False, True, False)):
        looker.air = lambda q, near, attached=(), ungesehen=ungesehen: ungesehen or not near
        looker.bahnen, looker.gefahren[:] = [bahn(strecke) for _ in range(alle)], []
        assert looker.drive([0.5] * 6, seen_only=nur_gesehenes)[0] is geht and len(looker.gefahren) == geht


def test_wo_der_arm_still_steht_ist_er_nur_mit_luft_frei(looker):
    gesagt = []
    looker.planer.announce = lambda punkte=(): gesagt.append(punkte) or True
    looker.joints = NAH[0]
    assert not looker.frei_hier() and gesagt == []
    looker.joints = FREI[0]
    assert looker.frei_hier() and gesagt == [[FREI[0]]]
    looker.planer.reference = lambda: [0.21] * 6
    assert looker.frei_hier() and gesagt[-1] == [[0.21] * 6], 'dorthin zeigen die Motoren, der Arm hängt ein wenig darunter'
    assert looker.arbeitet() and gesagt[-1] == ()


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


def test_eine_frueher_geplante_bahn_faehrt_er_nur_von_ihrem_anfang(looker):
    """Die geraden Stücke zum Griff sind lange vorher geplant. Steht der Arm dann woanders, fährt er sie nicht."""
    looker.beginn = [0.22] * 6
    ok, text = looker.run(bahn(FREI))
    assert not ok and 'neben dem Anfang' in text and looker.gefahren == []
    looker.beginn = [float('nan')] * 6
    assert not looker.run(bahn(FREI))[0] and looker.gefahren == []
    looker.beginn = [0.205] * 6
    assert looker.run(bahn(FREI))[0] and len(looker.gefahren) == 1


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


def test_die_waende_neben_dem_roboter_plant_moveit_mit_und_sie_gehen_wieder(mit_karte):
    eng = flaeche.mit_seiten(mit_karte.world.scene, (-0.25, 0.6, -0.4))
    mit_karte.use(eng)
    assert mit_karte.bekommen[-1] == ['tisch', 'karte', 'platz_aussen', 'platz_innen', 'platz_hinten'] and mit_karte.entfernt == []
    assert ('arm_base_link', 'platz_aussen') in mit_karte.skip
    mit_karte.bahnen = [bahn(FREI)]
    assert mit_karte.drive([0.5] * 6)[0]
    assert mit_karte.gefragt == [['luft_tisch', 'luft_karte', 'luft_platz_aussen', 'luft_platz_innen', 'luft_platz_hinten']]
    mit_karte.use(mit_karte.leer)
    assert sorted(mit_karte.entfernt) == ['karte', 'platz_aussen', 'platz_hinten', 'platz_innen']


def test_beim_griff_darf_der_arm_nur_in_keine_gesperrte_zelle(looker, monkeypatch):
    """Den Abstand prüft schon umsehen.py. MoveIts Winkel weichen um ein Haar ab, ein Punkt kann in die Nachbarzelle rutschen."""
    halb = karte.ZELLE / 2
    for koerper, weit, geht in (('karte', halb, True), ('karte', 0.0, False), ('tisch', 0.009, False), ('tisch', 0.010, True)):
        monkeypatch.setattr(ablauf, 'clearances', lambda *a, **k: {('arm_link6', koerper): weit})
        assert looker.enough_room('Anfahrt', bahn(FREI)) is geht, (koerper, weit)


def test_nach_tragen_am_tisch_nur_wenn_dort_platz_ist(mit_karte):
    haut = np.zeros((1, 3))
    gehalten = [('arm_grasp_point', 'ziel_gehalten', haut)]
    platz, gefragt, blind = [False], [], [True]
    mit_karte.umsicht = SimpleNamespace(kommt_zurueck=lambda k, q, ding: gefragt.append((k, q, ding)) or platz[0],
                                        blind_zurueck=lambda scene, q: q is griffablauf.TRAGEN_AM_TISCH and blind[0])
    ok, text = mit_karte.tragen_am_tisch(gehalten)
    assert not ok and 'steht etwas' in text and mit_karte.gefahren == []
    assert gefragt[0][0] is mit_karte.karte and gefragt[0][1] is griffablauf.TRAGEN_AM_TISCH and gefragt[0][2] is haut
    platz[0] = True
    assert mit_karte.tragen_am_tisch(gehalten) == (False, umsehen.BLIND) and mit_karte.gefahren == []
    blind[0] = False
    mit_karte.bahnen = [bahn(FREI)]
    assert mit_karte.tragen_am_tisch(gehalten)[0] and len(mit_karte.gefahren) == 1
    hoch = replace(mit_karte.world.scene, table_top_z=griffablauf.AM_TISCH_BIS + 0.05)
    mit_karte.use(hoch)
    assert mit_karte.tragen_am_tisch(gehalten) == (False, 'die Fläche ist zu hoch dafür')


def test_nach_dem_wegfahren_kommt_die_karte_mit(mit_karte):
    """Der Arm nimmt die Karte um die gefahrene Strecke mit. Steht der Roboter gedreht oder vor etwas anderem, gilt sie nicht."""
    haut, gefragt = np.zeros((1, 3)), []
    gehalten = [('arm_grasp_point', 'ziel_gehalten', haut)]
    eigene, fuer_moveit = karte.Karte(mit_karte.leer), karte.Karte(mit_karte.leer)

    def nach_fahrt(k, weg, q, ding):
        gefragt.append((k, weg, tuple(q), ding))
        return eigene, fuer_moveit
    mit_karte.umsicht = SimpleNamespace(nach_fahrt=nach_fahrt, passt=lambda scene: True, ueber_der_kante=lambda *a: -0.10)
    am_griff, gestellt, gefahren_mit, drive = mit_karte.world.scene, [], [], mit_karte.drive
    mit_karte.planer.add = gestellt.extend
    mit_karte.drive = lambda *a, seen_only=False, **k: gefahren_mit.append(seen_only) or drive(*a, seen_only=seen_only, **k)

    def neu(weiter, drehung=0.0, hoeher=0.0):
        schulter = mit_karte.leer.table_front_x + weiter
        return flaeche.Flaeche(schulter + mit_karte.leer.foot[0], drehung, mit_karte.leer.table_top_z - mit_karte.leer.floor_z
                               + hoeher).in_szene(mit_karte.leer, reserve=0.0)
    for weiter, drehung, hoeher, gilt in ((0.32, 0.0, 0.0, True), (0.40, 0.03, 0.01, True), (0.32, 0.07, 0.0, False),
                                          (0.32, 0.0, 0.05, False)):
        mit_karte.use(am_griff)
        mit_karte.beginn = [0.7] * 6
        gefragt.clear(), gestellt.clear(), mit_karte.gefahren.clear(), gefahren_mit.clear()
        mit_karte.bahnen = [bahn(FREI)]
        szene_neu = neu(weiter, drehung, hoeher)
        assert mit_karte.tragen(szene_neu, gehalten)[0] and len(mit_karte.gefahren) == 1
        (k, weg, q, ding), = gefragt
        assert q == (0.7,) * 6 and ding is haut                         # von dort, wo er steht, nicht wohin der Regler zeigt
        assert (k is mit_karte.karte) is gilt
        assert weg == pytest.approx(szene_neu.table_front_x - am_griff.table_front_x) if gilt else weg == 0.0
        if not gilt:
            assert k.gesperrt()[:, :, karte.OBEN:].all() and np.allclose(k.ursprung, karte.Karte(szene_neu).ursprung)
        assert mit_karte.world.scene.obstacles[-1] is eigene            # geprüft wird mit der eigenen
        assert gefahren_mit == [True], 'die Karte ist schon dicker, neben Ungesehenem genügt es, draußen zu bleiben'
        assert gestellt[-1] is fuer_moveit and mit_karte.moveit_map is fuer_moveit
    mit_karte.beginn = [float('nan')] * 6                                # ohne Strom: eine klare Antwort, und niemand wird gefragt
    gefragt.clear()
    assert mit_karte.tragen(neu(0.32), gehalten) == (False, 'der Arm meldet keine Winkel') and gefragt == []
    mit_karte.beginn = [0.7] * 6
    mit_karte.use(mit_karte.leer)                                       # nie umgesehen: hinter der Kante und dicht davor ist alles gesperrt
    gefragt.clear()
    mit_karte.bahnen, mit_karte.gefahren[:] = [bahn(NAH)] * 15, []
    assert not mit_karte.tragen(neu(0.32), gehalten)[0] and mit_karte.gefahren == []
    assert gefragt[0][0].gesperrt()[:, :, karte.OBEN:].all() and gefragt[0][1] == 0.0


def test_nach_dem_wegfahren_steht_die_offene_tuer_noch_da(mit_karte):
    """Mit dem Arm davor kann der Roboter nicht noch einmal messen, was neben ihm steht. Er fuhr gerade, höchstens 1 cm daneben."""
    gehalten = [('arm_grasp_point', 'ziel_gehalten', np.zeros((1, 3)))]
    eigene, gestellt = karte.Karte(mit_karte.leer), []
    mit_karte.umsicht = SimpleNamespace(nach_fahrt=lambda *a: (eigene, eigene), passt=lambda scene: True, ueber_der_kante=lambda *a: -0.10)
    vorher = flaeche.mit_seiten(mit_karte.world.scene, (-0.30, 0.70, -0.40))
    mit_karte.planer.add = gestellt.extend

    def tragen(platz):
        mit_karte.use(vorher)
        mit_karte.beginn, mit_karte.bahnen = [0.7] * 6, [bahn(FREI)]
        gestellt.clear()
        fuss = mit_karte.leer.foot
        neu = flaeche.Flaeche(0.68 + fuss[0], 0.0, mit_karte.leer.table_top_z - mit_karte.leer.floor_z,
                              platz=platz and (platz[0] + fuss[1], platz[1] + fuss[1], platz[2])).in_szene(mit_karte.leer, reserve=0.0)
        assert mit_karte.tragen(neu, gehalten)[0]
        waende = [b for b in gestellt if b.name in (flaeche.AUSSEN, flaeche.INNEN)]
        assert len(waende) == 2 and all(b in mit_karte.world.scene.obstacles for b in waende)
        assert all(b.center[0] + b.size[0] / 2 == pytest.approx(0.68) for b in waende), 'bis zur Kante, die jetzt weiter weg ist'
        return flaeche.seiten(mit_karte.world.scene)
    gefahren = 0.68 - vorher.table_front_x
    assert tragen(None) == pytest.approx((-0.29, 0.69, -0.40 + gefahren)), 'auch was hinten niemand sah, liegt jetzt weiter vorn'
    assert tragen((0.90, -0.50, -0.40)) == pytest.approx((-0.50, 0.90, -0.40)), 'eine neue Messung geht vor'


@pytest.mark.parametrize('ueber, geplant, platz, gerade', [
    (0.040, True, True, True), (-0.015, True, True, True),              # noch darüber, und davor, aber zu knapp
    (-0.030, True, True, False),                                        # frei davor: gleich nach „Tragen“
    (0.040, False, True, False), (0.040, True, False, False)])          # gerade geht es nicht: vielleicht findet er einen freien Weg
def test_was_noch_ueber_der_flaeche_haengt_kommt_erst_gerade_zurueck(mit_karte, monkeypatch, ueber, geplant, platz, gerade):
    haut, gefragt, geprueft = np.zeros((1, 3)), [], []
    gehalten = [('arm_grasp_point', 'ziel_gehalten', haut)]
    mit_karte.umsicht = SimpleNamespace(nach_fahrt=lambda k, *rest: (k, k), passt=lambda scene: True,
                                        ueber_der_kante=lambda k, q, ding: ueber)
    lage = np.eye(4)
    lage[:3, 3] = 0.6, -0.1, 0.05
    mit_karte.world.arm = SimpleNamespace(links=lambda q: [lage[None]] * 6, grasp=np.eye(4))
    strecke = bahn([[0.3] * 6, [0.4] * 6], ok=geplant)

    def pose(position, quaternion, start, linear):
        gefragt.append((position, quaternion, linear))
        mit_karte.beginn = strecke.positions[0]
        return strecke
    mit_karte.planer.pose = pose
    monkeypatch.setattr(ablauf, 'clearances', lambda g, s, j, q, margin, attached=(), **k: geprueft.append(attached) or (
        {} if platz else {('ziel_gehalten', 'tisch'): 0.004}))
    mit_karte.bahnen = [bahn(FREI)]
    assert mit_karte.tragen(mit_karte.leer, gehalten)[0]
    assert (mit_karte.gefahren[0] is strecke) is gerade and len(mit_karte.gefahren) == 1 + gerade
    if ueber < -ablauf.DAVOR:
        assert gefragt == []
        return
    (position, drehung, linear), = gefragt
    assert linear and np.allclose(position, [0.6 - ueber - ablauf.DAVOR, -0.1, 0.05]) and np.allclose(drehung, [0, 0, 0, 1])
    assert all(a is gehalten for a in geprueft) and bool(geprueft) is geplant


@pytest.mark.parametrize('geplant', [True, False])
def test_nach_dem_umsehen_ist_der_griff_geplant_und_der_gegenstand_steht_einzeln(mit_karte, monkeypatch, geplant):
    neu, g = karte.Karte(mit_karte.leer), griff.candidates((0.4, 0.0), -0.2, 0.08)[0]
    winkel = [np.full(6, float(i)) for i in range(erreichbar.HERAN + 3)]
    fuer_moveit = karte.Karte(mit_karte.leer)
    mit_karte.gestellt = []
    mit_karte.planer.add = lambda bodies: (mit_karte.gestellt.extend(bodies), mit_karte.bekommen.append([b.name for b in bodies]))
    fund = SimpleNamespace(karte=neu, fuer_moveit=fuer_moveit, ziel=DOSE, wahl=[(g, winkel)], messung=SimpleNamespace(center=np.array([0.4, 0.0, -0.26])))
    versucht, weg = [], bahn(FREI)

    def plan_grasp(planer, name, center, hoehe, start, check=None, body=None, grasps=None):
        versucht.append((name, hoehe, body, grasps))
        # Der Weg zum Vorgriff wird gleich mit Abstand geplant. Ist es dort überall zu eng, taugt dieser Griff nicht.
        mit_karte.bahnen = [bahn(NAH), weg] if geplant else [bahn(NAH)] * sum(ablauf.GRIFF)
        assert check('Anfahrt', bahn(FREI)) and check('Vorgriff', bahn(FREI)) is geplant and not mit_karte.bahnen
        assert mit_karte.gefragt[-1 if geplant else -6] == ['luft_tisch', 'luft_karte', 'luft_ziel']
        return SimpleNamespace(ok=geplant, grasp=grasps[0][0], steps=[('Vorgriff', None), ('Anfahrt', 'gerade')])

    def erkunden(umsicht, scene, ort, art, fahren, aufnehmen, planen, daneben, neigung, geduldig):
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
    (name, hoehe, body, [(erster, dort)]), = versucht
    assert (name, hoehe, body) == ('ziel', -0.2, DOSE) and dort is winkel[erreichbar.HERAN]
    assert erster.lift == pytest.approx((*g.position[:2], -0.17)) and erster.hold == g.lift      # zum Wiegen erst 3 cm
    assert len(mit_karte.kette) == (3 if geplant else 1) and mit_karte.kette[1:] == ([weg, 'gerade'] if geplant else []), 'so kommt er wieder weg'
    if geplant:
        assert fund.halten == g.lift and 'ziel' not in mit_karte.entfernt
        assert fund.plan.steps == [('Vorgriff', weg), ('Anfahrt', 'gerade')]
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
    looker.planer.drive_back = lambda result, free_from: zurueck.append(result) or looker.luft.append(free_from) or True
    assert not looker.drive_back()[0]
    looker.bahnen = [bahn(FREI)]
    assert looker.drive([0.5] * 6)[0]
    letzte = looker.last
    assert looker.drive_back()[0] and zurueck == [letzte]
    assert not looker.drive_back()[0] and len(zurueck) == 1


@pytest.mark.parametrize('steht, zurueck, versuche', [
    (0.5, 1, [6, 1]),                   # am Vorgriff geht nichts, vom letzten Blick aus schon
    (0.5, 3, [6, 6, 6, 6]),             # nirgends: Dann steht er am Ende, wo das Umsehen begann
    (0.6, 2, [6, 6, 1]),                # die Finger stehen noch um den Gegenstand
    (0.7, 0, [15])])                    # auf diesem Weg steht er nicht
def test_ohne_weg_nach_hause_faehrt_er_den_auf_dem_er_kam(looker, steht, zurueck, versuche):
    """In der Griffserie stand nach dem Loslassen dreimal etwas näher als 10 mm am Arm, und er blieb über dem Tisch, bis jemand half
    (01.01.2027)."""
    def wege(von, bis):
        return bahn([[von] * 6, [bis] * 6])
    looker.kette = [wege(0.0, 0.2), wege(0.2, 0.3), wege(0.3, 0.5), wege(0.5, 0.6)]        # zwei Blicke, Vorgriff, Anfahrt
    punkte, gefahren = [0.6, 0.5, 0.3, 0.2, 0.0], []

    def drive_back(weg, free_from):
        gefahren.append(weg)
        looker.beginn = weg.positions[0]
        return True
    looker.planer.drive_back, looker.beginn = drive_back, [steht] * 6
    stellen = punkte[punkte.index(steht):] if steht in punkte else [steht]
    for n, wo in zip(versuche, stellen):
        looker.bahnen += [bahn([[wo] * 6, [0.0] * 6], ok=n == 1)] * n
    geht, text = looker.zurueck([0.0] * 6)
    assert geht == (versuche[-1] == 1) and not looker.bahnen and len(looker.gefahren) == geht
    erste = looker.kette[:4 if steht == 0.6 else 3]
    assert gefahren == erste[::-1][:zurueck] and ('demselben Weg' in text) == (zurueck > 0)


def test_nach_einer_fahrt_des_hubs_werden_die_blicke_neu_ausgesucht(mit_karte, monkeypatch):
    """Dann steht der Körper des Roboters anders zum Arm, und manche Haltung stieße an ihn."""
    gebaut = []

    def umsicht(world):
        gebaut.append(world.scene)
        return SimpleNamespace(passt=lambda scene, wie=world.scene: scene.table_top_z == wie.table_top_z)
    monkeypatch.setattr(ablauf.umsehen, 'Umsicht', umsicht)
    monkeypatch.setattr(ablauf.umsehen, 'erkunden', lambda *a: SimpleNamespace(karte=karte.Karte(mit_karte.leer), fuer_moveit=None, plan=None))
    for tiefer, wie_oft in ((0.0, 1), (0.0, 1), (0.2, 2)):
        mit_karte.use(replace(mit_karte.leer, table_top_z=mit_karte.leer.table_top_z + tiefer))
        mit_karte.umsehen((0.4, 0.0), 'dose')
        assert len(gebaut) == wie_oft


def test_mehrere_bilder_werden_zu_einem(looker, monkeypatch):
    def bild(*mm):
        return SimpleNamespace(encoding='16UC1', height=1, width=4, step=8, data=np.array(mm, np.uint16).tobytes())
    monkeypatch.setattr(looker, '_fresh', lambda n: [bild(400, 0, 0, 500), bild(410, 0, 300, 502), bild(700, 0, 300, 0)])
    looker.world.arm = SimpleNamespace(camera=lambda q: 'Lage', link6=lambda q: 'Glied')
    beschnitten = []
    looker.world.trim = lambda bild, lage: beschnitten.append(lage) or bild     # der verschmierte Rand muss immer weg
    looker.world.gripper_filter = lambda glied: glied
    lage, tiefe, anzahl, finger = looker.pictures()
    assert beschnitten == ['Lage']
    assert (lage, anzahl, finger) == ('Lage', 3, 'Glied')
    assert np.allclose(tiefe, [[0.410, 0.0, 0.300, 0.501]])
    monkeypatch.setattr(looker, '_fresh', lambda n: [])
    with pytest.raises(RuntimeError, match='kein Tiefenbild'):
        looker.pictures()
