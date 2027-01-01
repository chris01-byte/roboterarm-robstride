"""Einen Platz zum Abstellen suchen, mit dem Gegenstand in der Hand (platz.py), an künstlichen Tiefenbildern. Ohne ROS."""
import math
from dataclasses import replace

import numpy as np
import pytest

pytest.importorskip('roboterarm_planning')
from roboterarm_planning import aufrecht, erreichbar, flaeche, karte, szene  # noqa: E402
from roboterarm_planning.koerper_pruefen import JOINTS  # noqa: E402
from roboterarm_planning.pruefung import along, check_path, fill_in, held_surface  # noqa: E402

from roboterarm_nachmessen import kuenstlich, platz, tiefe, umgebung, umsehen  # noqa: E402

NEIGUNG, UNTEN, RADIUS, HOCH = math.radians(20), 0.06, 0.0325, 0.115
VORN = 0.42                     # m vor der Kante steht der Roboter beim Abstellen


@pytest.fixture(scope='module')
def umsicht():
    """Ohne den breitesten Teil der Glocke: An ihm steht die Hand des Beispielkörpers in der Fahrhaltung nur 6 mm. HomeMYs ist schmaler."""
    world = kuenstlich.World()
    world.scene = replace(world.scene, obstacles=tuple(b for b in world.scene.obstacles if b.name not in ('koerper_glocke_5', 'koerper_glocke_6')))
    return umsehen.Umsicht(world)


@pytest.fixture(scope='module')
def huelle(umsicht):
    return aufrecht.Huelle(umsicht.world.geometry)


def flaeche_vor(world, hoehe=0.75, drehung=0.0, abstand=VORN):
    return flaeche.Flaeche(abstand, math.radians(drehung), hoehe).in_szene(world.scene)


class Versuch:
    """Eine Suche, bei der der Arm sofort dort ist, wohin er soll. Merkt sich alles, was er dabei tat."""

    def __init__(self, umsicht, huelle, scene, dinge=(), wahr=None, zufall=0, **suche):
        self.world, self.scene, self.huelle = umsicht.world, scene, huelle
        koerper = szene.Cylinder('d', (0.0, 0.0, 0.0), RADIUS + 0.002, HOCH)
        self.ding = aufrecht.Ding.aus(koerper, UNTEN, NEIGUNG)
        self.haut = held_surface(koerper, UNTEN, 0.003, NEIGUNG)
        self.q, self.wege, self.zufall = aufrecht.fahrhaltung(NEIGUNG), [], np.random.default_rng(zufall)
        wahr = wahr or [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles if b.name == 'tisch']
        self.zu_sehen = wahr + [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles if b.name == 'boden'] + list(dinge)
        self.suche = platz.Suche(umsicht, scene, self.ding, self.haut, self.q, huelle, zufall=np.random.default_rng(zufall))
        self.platz = self.suche.suchen(self.fahren, self.aufnehmen, **suche)

    def fahren(self, weg, mit_karte):
        assert np.abs(weg[0] - self.q).max() < 1e-9, 'er beginnt, wo der Arm steht'
        self.wege.append((weg, mit_karte))
        self.q = weg[-1]
        return True

    def aufnehmen(self):
        w, lage = self.world, self.world.arm.camera(self.q)
        leiser = tiefe.averaged(w.camera, 3)
        return (lage, w.trim(tiefe.render(leiser, lage, self.zu_sehen, rng=self.zufall, gripper=self.suche.blicke.bild), lage), 3,
                w.gripper_filter(w.arm.link6(self.q)))

    def bleibt_im_gesehenen(self, weg, scene, leer=False):
        """Wie die Prüfung vor jeder Fahrt: Keine Haltung kommt einer ungesehenen Zelle näher als eine halbe. leer: Die Hand hält nichts."""
        fuss, traegt = {('arm_base_link', b.name) for b in scene.obstacles}, () if leer else [('arm_grasp_point', 'ding', self.haut)]
        nah = [d for *_, spot in along(self.world.geometry, scene, JOINTS, weg, 0.01, skip=fuss, attached=traegt)
               for (_, b), d in spot.items() if b == 'karte']
        return min(nah, default=1.0) >= karte.ZELLE / 2 - 1e-6


@pytest.fixture(scope='module')
def leer(umsicht, huelle):
    """Eine leere Fläche, leicht gedreht."""
    return Versuch(umsicht, huelle, flaeche_vor(umsicht.world, 0.75, 2.0))


def test_places_keep_away_from_the_edge_and_start_with_the_best(umsicht):
    scene = flaeche_vor(umsicht.world, drehung=5.0)
    ding = aufrecht.Ding(RADIUS, HOCH, UNTEN)
    tisch = next(b for b in scene.obstacles if b.name == 'tisch')
    hinein = np.array([math.cos(tisch.yaw), math.sin(tisch.yaw)])
    kante = scene.table_front_x * hinein[0]
    frei = np.array(platz.stellen(scene, ding))
    tief = frei @ hinein - kante
    assert len(frei) > 30 and tief.min() >= RADIUS + platz.RAND - 1e-9 and tief.max() < platz.TIEF[1]
    assert abs(tief[0] - platz.AM_LIEBSTEN[0]) < platz.RASTER
    wunsch = (kante + 0.12) * hinein
    nahe = np.array(platz.stellen(scene, ding, wunsch, 0.06))
    weit = np.linalg.norm(nahe - wunsch, axis=1)
    np.testing.assert_allclose(nahe[0], wunsch, atol=1e-9)
    assert np.all(np.diff(weit) > -1e-9) and weit.max() <= 0.06 + 1e-9 and len(nahe) > 8
    assert platz.stellen(scene, ding, (kante - 0.10) * hinein, 0.05) == [], 'vor der Kante steht nichts'


def test_the_object_hides_the_middle_of_every_picture(leer):
    bild = leer.suche.blicke.bild < 1.0
    ohne = leer.world.gripper_depth() < 1.0
    assert not (ohne & ~bild).any() and 0.10 < (bild & ~ohne).mean() < 0.50
    hoch, breit = bild.shape
    assert bild[hoch // 2:, breit // 2].all() and not bild[:hoch // 2, :breit // 5].any()


def test_on_an_empty_surface_it_finds_a_place(leer):
    p = leer.platz
    assert p.stelle is not None and p.grund == '' and 1 <= p.blicke <= platz.BLICKE
    assert not leer.suche._fehlt(p.stelle).any(), 'am Platz ist alles gesehen'
    tisch = next(b for b in leer.scene.obstacles if b.name == 'tisch')
    rand = [(p.stelle.ort[0] + RADIUS * math.cos(a), p.stelle.ort[1] + RADIUS * math.sin(a), leer.scene.table_top_z - 0.005)
            for a in np.linspace(0, 2 * math.pi, 24)]
    assert tisch.contains(rand).all(), 'er steht ganz auf der Platte'
    assert p.hoehe == pytest.approx(leer.scene.table_top_z, abs=0.002)
    g = p.stelle.griff
    assert g.position[2] == pytest.approx(leer.scene.table_top_z + UNTEN) and g.lift[2] - g.position[2] == pytest.approx(platz.HOCH)


def test_every_look_and_the_way_over_the_place_keep_it_upright(leer):
    assert len(leer.wege) == leer.platz.blicke
    for weg, _ in leer.wege + [(leer.platz.weg, None)]:
        assert np.degrees(aufrecht.kippt(leer.world.arm, weg, NEIGUNG)).max() < 0.5
    np.testing.assert_allclose(leer.platz.weg[0], leer.q, atol=1e-6)
    np.testing.assert_allclose(leer.platz.weg[-1], leer.platz.stelle.darueber, atol=1e-6)


def test_the_arm_only_goes_where_the_camera_saw_free_space(leer):
    """Mit der Karte am Ende: Was einmal frei gesehen war, bleibt es. So gilt sie auch für die früheren Fahrten."""
    p, scene = leer.platz, leer.wege[-1][1]
    assert leer.bleibt_im_gesehenen(p.weg, scene)
    vor = umsehen.erreichbar.HERAN + 1
    assert leer.bleibt_im_gesehenen(p.stelle.haltungen[vor - 1:], scene) and leer.bleibt_im_gesehenen(p.stelle.haltungen[:vor], scene, leer=True)


def test_nothing_the_object_comes_through_on_its_way_down_stays_unseen(umsicht, huelle):
    """Vor dem Absetzen prüft der Arm jede Zelle auf dem Weg. Hätte die Suche eine vergessen, bliebe er über dem Platz stehen (31.12.2026)."""
    koerper = szene.Cylinder('d', (0.0, 0.0, 0.0), 0.0365, 0.12)
    scene, ding, haut = flaeche_vor(umsicht.world, 0.85), aufrecht.Ding.aus(koerper, UNTEN, NEIGUNG), held_surface(koerper, UNTEN, pitch=NEIGUNG)
    suche = platz.Suche(umsicht, scene, ding, haut, aufrecht.fahrhaltung(NEIGUNG), huelle, zufall=np.random.default_rng(0))
    suche.netz.neues_bild(suche._raum(suche.mit_karte))
    stellen = [s for s in suche.kandidaten(platz.stellen(scene, ding, None, platz.UMKREIS))[0][:60:4] if not suche._einrichten(s)]
    k, arm = suche.karte, umsicht.world.arm
    assert len(stellen) >= 5
    for s in stellen:
        q = np.array(fill_in(s.haltungen[erreichbar.HERAN:], 0.2))
        zellen = np.unique(k.nummern(k.lokal(umsehen._bewegt(arm.links(q)[-1] @ arm.grasp, haut))), axis=0)
        zellen = zellen[zellen[:, 2] >= karte.OBEN]
        assert s.masken[1][tuple(zellen.T)].all(), f'{np.sum(~s.masken[1][tuple(zellen.T)])} von {len(zellen)} Zellen bei {s.ort}'


def test_after_putting_down_the_empty_hand_finds_the_way_back(leer):
    """Durch gesehenen Raum, und an dem vorbei, was er gerade abgestellt hat."""
    s, stelle = leer.suche, leer.platz.stelle
    steht = szene.Cylinder('ziel', (*stelle.ort, leer.scene.table_top_z + HOCH / 2), RADIUS, HOCH - 0.002)
    weg = s.heimweg(np.asarray(stelle.haltungen[0]), steht)
    np.testing.assert_allclose((weg[0], weg[-1]), (stelle.haltungen[0], aufrecht.fahrhaltung(NEIGUNG)), atol=1e-6)
    assert check_path(leer.world.geometry, replace(leer.scene, obstacles=(steht,)), JOINTS, weg, margin=0.010) is None
    fuss = {('arm_base_link', b.name) for b in s.mit_karte.obstacles}
    nah = [d for *_, spot in along(leer.world.geometry, s.mit_karte, JOINTS, weg, 0.01, skip=fuss) for (_, b), d in spot.items() if b == 'karte']
    assert min(nah, default=1.0) >= karte.ZELLE / 2 - 1e-6


def test_for_moveit_only_its_own_bulk_is_free_in_unseen_space(leer):
    p = leer.platz
    dazu = p.karte.gesperrt() & ~p.fuer_moveit.gesperrt()
    assert dazu.any() and not (dazu & (p.karte.zustand == karte.BELEGT)).any()
    raum = leer.suche.umsicht.raum(p.karte, ((p.weg, leer.suche.haut),))
    assert not (dazu & raum[1]).any(), 'wo der wirkliche Arm hinkommt, ist alles gesehen'


def test_between_other_things_it_touches_nothing(umsicht, huelle):
    scene = flaeche_vor(umsicht.world, 0.80)
    vorn, oben = scene.table_front_x, scene.table_top_z
    dinge = [tiefe.Cylinder('vase', vorn + 0.10, -0.05, oben, 0.05, 0.25), tiefe.Box('paket', (vorn + 0.20, 0.13, oben + 0.06), (0.15, 0.12, 0.12)),
             tiefe.Cylinder('teller', vorn + 0.15, -0.36, oben, 0.10, 0.02)]
    v = Versuch(umsicht, huelle, scene, dinge)
    p = v.platz
    assert p.stelle is not None, p.grund
    wahr = replace(scene, obstacles=tuple(umgebung.koerper(d) for d in dinge))
    getragen, vor = [('arm_grasp_point', 'ding', v.haut)], umsehen.erreichbar.HERAN + 1
    for weg, traegt in (*((w, getragen) for w, _ in v.wege), (p.weg, getragen), (p.stelle.haltungen[vor - 1:], getragen), (p.stelle.haltungen[:vor], ())):
        assert check_path(v.world.geometry, wahr, JOINTS, weg, margin=0.005, attached=traegt) is None
    assert all(math.dist(p.stelle.ort, (d.x, d.y)) > RADIUS + d.radius + 0.005 for d in dinge if isinstance(d, tiefe.Cylinder))


@pytest.mark.parametrize('bis, hoch, eben', [(0.0, 0.0, True), (0.0, 0.008, False), (0.01, 0.008, False), (0.03, 0.008, True), (0.09, 0.008, True),
                                            (0.0, 0.003, True)])
def test_a_place_with_something_flat_under_half_of_it_is_not_level(leer, monkeypatch, bis, hoch, eben):
    """Bis zu dieser Stelle hinter seiner Mitte liegt etwas, so hoch. Liegt es weit genug unter ihm, steht er darauf gerade."""
    s, zufall = leer.suche, np.random.default_rng(1)
    stelle = platz.Stelle((0.50, -0.05), None, None)
    xy = np.array(stelle.ort) + zufall.uniform(-0.08, 0.08, (3000, 2))
    z = leer.scene.table_top_z + np.where(xy[:, 0] < stelle.ort[0] + bis, hoch, 0.0) + zufall.normal(0.0, 0.002, 3000)
    monkeypatch.setattr(s, 'punkte', [(0.35, np.column_stack([xy, z]))])
    assert s._eben(stelle) == eben
    monkeypatch.setattr(s, 'punkte', [(0.35, np.zeros((0, 3)))])
    assert s._eben(stelle), 'was niemand sah, sagt nichts, danach fragt schon die Karte'


@pytest.mark.parametrize('zufall', [1])
def test_it_does_not_stand_half_on_a_phone(umsicht, huelle, zufall):
    """8 mm hoch, das ist für die Karte aus der Ferne noch Platte. Halb darauf stünde er schief."""
    scene = flaeche_vor(umsicht.world, 0.75)
    x, y = scene.table_front_x + platz.AM_LIEBSTEN[0] + 0.02, platz.AM_LIEBSTEN[1] - 0.045
    handy = tiefe.Box('handy', (x, y, scene.table_top_z + 0.004), (0.15, 0.075, 0.008), 0.3 * zufall)
    v = Versuch(umsicht, huelle, scene, [handy], zufall=zufall)
    assert v.platz.stelle is not None, v.platz.grund
    c, s = math.cos(handy.yaw), math.sin(handy.yaw)
    mitte = v.platz.stelle.ort[0] - x, v.platz.stelle.ort[1] - y
    fuss = [(mitte[0] + r * math.cos(a), mitte[1] + r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 48) for r in (0.5 * RADIUS, RADIUS)]
    darauf = np.mean([abs(c * dx + s * dy) < 0.075 and abs(c * dy - s * dx) < 0.0375 for dx, dy in fuss])
    assert darauf < 0.05 or darauf > 0.95, f'{darauf:.0%} von ihm auf dem Handy'


def test_beside_a_wall_it_finds_where_to_look_from_and_where_to_put_it(umsicht, huelle):
    """40 cm neben der Schulter ist eine Wand, und weiter als 10 cm hinter ihr sah niemand nach (Fund der L2-Sitzung, 29.12.2026)."""
    wand = tiefe.Box('wand', (0.1, -0.55, 0.0), (2.2, 0.30, 2.4))
    v = Versuch(umsicht, huelle, flaeche.mit_seiten(flaeche_vor(umsicht.world, 0.85), (-0.40, 0.80, -0.10)), [wand])
    assert v.platz.stelle is not None, v.platz.grund
    wahr, getragen = replace(v.scene, obstacles=(umgebung.koerper(wand),)), [('arm_grasp_point', 'ding', v.haut)]
    for weg in (*(w for w, _ in v.wege), v.platz.weg):
        assert check_path(v.world.geometry, wahr, JOINTS, weg, margin=0.010, attached=getragen) is None


def test_without_room_it_says_so(umsicht, huelle):
    scene = flaeche_vor(umsicht.world, 0.80)
    kiste = tiefe.Box('kiste', (scene.table_front_x + 0.18, -0.05, scene.table_top_z + 0.05), (0.34, 1.0, 0.10))
    v = Versuch(umsicht, huelle, scene, [kiste])
    assert v.platz.stelle is None and v.platz.erreichbar and v.platz.grund


def test_beside_a_round_table_there_is_no_surface(umsicht, huelle):
    """Links und rechts der Berührstelle weicht der Tisch zurück. Dort ist alles frei zu sehen, aber es fehlt die Platte."""
    scene = flaeche_vor(umsicht.world, 0.75)
    tisch = umgebung.runder_tisch(scene, (scene.table_front_x + 0.10, -0.05), 0.60)
    v = Versuch(umsicht, huelle, scene, wahr=tisch)
    assert v.platz.stelle is not None, v.platz.grund
    platte = tisch[0]
    assert math.dist(v.platz.stelle.ort, (platte.x, platte.y)) + RADIUS < platte.radius


def test_where_the_arm_does_not_reach_it_does_not_even_look(umsicht, huelle):
    scene = flaeche_vor(umsicht.world, 0.75, abstand=0.75)
    v = Versuch(umsicht, huelle, scene)
    assert v.platz.stelle is None and not v.platz.erreichbar and v.platz.blicke == 0


@pytest.mark.parametrize('neigung, blicke', [(NEIGUNG, 1), (0.0, 2)], ids=['schräg', 'waagrecht'])
def test_held_level_it_may_look_more_often(umsicht, huelle, monkeypatch, neigung, blicke):
    monkeypatch.setattr(platz, 'BLICKE', 1)
    monkeypatch.setattr(platz, 'BLICKE_WAAGRECHT', 2)
    monkeypatch.setitem(globals(), 'NEIGUNG', neigung)
    v = Versuch(umsicht, huelle, flaeche_vor(umsicht.world, 0.75, 2.0))
    assert v.platz.stelle is None and v.platz.blicke == blicke and f'nach {blicke} Blicken' in v.platz.grund


def test_if_the_rest_cannot_be_planned_it_goes_on(umsicht, huelle):
    """Geht der Weg nicht, versucht er andere. Geht das Absetzen selbst nicht, fragt er nach dieser Stelle nie wieder."""
    gefragt = []

    def planen(p):
        gefragt.append((p.stelle.knoten, len(p.weg)))
        p.bahn = 'geprüft' if len(gefragt) == 1 else None
        return len(gefragt) == 6
    v = Versuch(umsicht, huelle, flaeche_vor(umsicht.world, 0.75, 2.0), planen=planen)
    stellen = [k for k, _ in gefragt]
    assert v.platz.stelle is not None and v.platz.stelle.knoten == stellen[-1] and v.platz.grund == ''
    assert stellen.count(stellen[0]) == 1 and max(stellen.count(k) for k in stellen) <= platz.ANLAEUFE
