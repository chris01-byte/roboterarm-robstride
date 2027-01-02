"""Umsehen vor dem Griff: Wohin sieht der Arm, wann ist er fertig, und wann bleibt er stehen? Ohne ROS."""
import math
from collections import Counter
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from roboterarm_kalibrierung import geo
from roboterarm_nachmessen import blick, kuenstlich, messen, tiefe, umgebung, umsehen
from roboterarm_planning import erreichbar, flaeche, griffablauf, griffmeldung, karte, standplatz, szene
from roboterarm_planning.pruefung import clearances

DOSE = 0.0325, 0.115


@pytest.fixture(scope='module')
def welt():
    world = kuenstlich.World()
    return SimpleNamespace(world=world, umsicht=umsehen.Umsicht(world), scene=world.scene)


def vor(welt, hoehe, tief=0.12, seitlich=-0.05, wahr=None):
    """Szene, wie der Arm sie kennt, und die Stelle des Gegenstands. wahr: andere Höhe der Fläche in Wahrheit."""
    abstand = standplatz.bester(hoehe, tief)
    scene = flaeche.Flaeche(abstand, 0.0, hoehe).in_szene(welt.scene, reserve=0.0)
    return scene, np.array([abstand + tief, seitlich])


def umsehen_mit(welt, scene, ort, dinge, art='dose', gemeldet=None, geht=lambda q: True, wahr=None, daneben=None,
                planen=lambda fund: True, geduldig=True):
    """Umsehen in einer künstlichen Welt. Gibt den Fund zurück und wo der Arm überall war."""
    world, war, rng = welt.world, [], np.random.default_rng(3)
    wahr = wahr or scene
    koerper = umgebung.ohne_eigenen_tisch(wahr, dinge)
    fest = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in koerper if b.name in ('tisch', 'boden')]
    leiser = tiefe.averaged(world.camera, 4)

    def fahren(q, mit_karte):
        assert any(b.name == 'karte' for b in mit_karte.obstacles)      # nie ohne Karte
        if not geht(q):
            return False
        war.append(q)
        return True

    def aufnehmen():
        lage = world.arm.camera(war[-1])
        bild = world.trim(tiefe.render(leiser, lage, fest + dinge, rng=rng, gripper=world.gripper_depth()), lage)
        return lage, bild, 4, world.gripper_filter(world.arm.link6(war[-1]))
    fund = umsehen.erkunden(welt.umsicht, scene, ort if gemeldet is None else gemeldet, art, fahren, aufnehmen, planen,
                             daneben=daneben, geduldig=geduldig)
    return fund, war


def platte(scene):
    return [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles if b.name == 'tisch']


def dose(scene, ort):
    return tiefe.Cylinder('ziel', *ort, scene.table_top_z, *DOSE)


def abstand(welt, scene, haltungen, koerper):
    """Kleinster Abstand des Arms in diesen Haltungen zu Körpern, die es wirklich gibt."""
    nur = replace(scene, obstacles=tuple(koerper))
    fuss = {('arm_base_link', b.name) for b in koerper}
    return min((d for q in haltungen for d in
                clearances(welt.world.geometry, nur, blick.JOINTS, q, 0.10, skip=fuss).values()), default=0.10)


def test_the_stock_of_poses_is_sound(welt):
    q, arm = welt.umsicht.q, welt.world.arm
    assert len(q) > 8000                                                # mit 5300 fand er in 1 von 38 Schrankfächern keinen Blick
    assert np.minimum(q - arm.lower, arm.upper - q).min() > math.radians(3)
    assert not umsehen.sieht_sich_selbst(welt.world, q).any()
    lagen = arm.links(q)[-1] @ arm.camera_nominal
    assert np.allclose(lagen, welt.umsicht.lagen)
    assert lagen[:, 2, 2].max() < -math.sin(math.radians(13))           # jede sieht nach unten


def test_the_stock_fits_only_while_the_lift_stands_still(welt):
    assert welt.umsicht.passt(vor(welt, 0.60)[0]) and welt.umsicht.passt(vor(welt, 0.94)[0])
    assert welt.umsicht.passt(flaeche.mit_seiten(vor(welt, 0.94)[0], (-0.31, 0.62, -0.40))), 'was daneben steht, misst er jedes Mal neu'
    assert not welt.umsicht.passt(szene.load(hub=0.20))


def test_two_maps_never_share_an_answer(welt):
    """Beide haben noch kein Bild, stehen aber an verschiedenen Flächen, vielleicht sogar am selben Platz im Speicher."""
    for hoehe in (0.94, 0.55, 0.80):
        scene, ort = vor(welt, hoehe)
        welt.world.scene = scene                                        # gibt die letzte Karte frei
        k = karte.Karte(scene)
        welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
        welt.umsicht.naechster(k, umsehen.griffraum(k, ort))
        benutzt = welt.umsicht._eng_in[2]
        welt.umsicht._eng_in = None, 0, None
        welt.umsicht.naechster(k, umsehen.griffraum(k, ort))
        assert (benutzt == welt.umsicht._eng_in[2]).all()
        del k


@pytest.mark.parametrize('hoehe', [0.55, 0.75, 0.94])
def test_the_first_view_keeps_the_whole_arm_in_front_of_the_edge(welt, hoehe):
    """Hinter der Kante und 9 cm davor kennt er noch nichts. Trotzdem zeigt ihm der erste Blick schon viel."""
    scene, ort = vor(welt, hoehe)
    k = karte.Karte(scene)
    welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
    maske = umsehen.griffraum(k, ort)
    blicke = welt.umsicht.naechster(k, maske)
    assert blicke and blicke[0][0] > 0.45
    for _, nummer in blicke:
        q = dict(zip(blick.JOINTS, welt.umsicht.q[nummer]))
        weit = max(p[:, 0].max() for link, p in welt.world.geometry.world_points(q).items() if link != 'arm_base_link')
        assert weit < scene.table_front_x - karte.VORN - 0.010


def test_a_view_counts_as_free_only_if_the_exact_arm_keeps_clear(welt):
    """Die Vorauswahl kennt nur 40 Punkte je Glied. Was sie durchlässt, muss die genaue Prüfung noch aussortieren."""
    scene, ort = vor(welt, 0.75)
    k = karte.Karte(scene)
    alles = replace(scene, obstacles=scene.obstacles + (k,))
    welt.world.scene = alles
    welt.umsicht.naechster(k, umsehen.griffraum(k, ort))
    vorauswahl = np.flatnonzero(welt.umsicht._eng_in[2] == 0)
    fuss, zu_nah = {('arm_base_link', b.name) for b in alles.obstacles}, 0
    for n in np.random.default_rng(5).choice(vorauswahl, 240, replace=False):
        eng = min(clearances(welt.world.geometry, alles, blick.JOINTS, welt.umsicht.q[n], 0.02, skip=fuss).values(), default=0.02)
        assert not welt.umsicht.frei(n) or eng > 0.010
        zu_nah += eng <= 0.010
    assert zu_nah > 3


@pytest.mark.parametrize('verdeckt', [1, 2])
def test_a_view_past_the_object_costs_neither_the_measurement_nor_the_grasp(welt, monkeypatch, verdeckt):
    """Auf dem Weg zum Griff schaut er auch an dem Gegenstand vorbei, und ein Finger verdeckt den Tisch daneben. So ein Blick misst
    nichts (messen.BESIDE_IT). Was er vorher gemessen hat, gilt weiter, und beim ersten Blick sieht er einfach noch einmal hin."""
    scene, ort = vor(welt, 0.77)
    echt, gemessen = messen.measure, []

    def measure(*args, **kw):
        r = echt(*args, **kw)
        gemessen.append(messen.Measurement(False, 'kein Tisch daneben zu sehen', table_z=r.table_z) if len(gemessen) + 1 == verdeckt else r)
        return gemessen[-1]
    monkeypatch.setattr(messen, 'measure', measure)
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)], gemeldet=ort + [0.04, -0.03])
    assert len(war) >= verdeckt and not gemessen[verdeckt - 1].ok
    assert fund.wahl and not fund.grund and np.linalg.norm(fund.messung.center[:2] - ort) < 0.005


@pytest.mark.parametrize('hoehe', [0.60, 0.77, 0.90])
def test_on_an_empty_surface_a_few_views_lead_to_a_grasp(welt, hoehe):
    scene, ort = vor(welt, hoehe)
    ding = dose(scene, ort)
    fund, war = umsehen_mit(welt, scene, ort, [ding], gemeldet=ort + [0.04, -0.03])
    assert fund.wahl and not fund.grund and 2 <= fund.blicke <= umsehen.BLICKE and len(war) == fund.blicke
    assert np.linalg.norm(fund.messung.center[:2] - ort) < 0.005 and fund.messung.width == pytest.approx(0.065, abs=0.008)
    assert fund.unbekannt[-1] == 0
    platte = next(b for b in scene.obstacles if b.name == 'tisch')
    assert abstand(welt, scene, war, [platte, umgebung.koerper(ding)]) > 0.010
    g, haltungen = fund.wahl[0]
    assert len(haltungen) == 1 + erreichbar.HERAN + erreichbar.HOCH
    griffpunkt = welt.world.arm.grasp_point(haltungen[erreichbar.HERAN])[:3, 3]
    assert np.linalg.norm(griffpunkt - g.position) < 1e-4
    assert abstand(welt, scene, haltungen, [platte]) > 0.009


def test_foreign_things_are_seen_and_kept_clear_of(welt):
    """Links und rechts vom Gegenstand steht etwas, darüber hängt ein Schrank. Gesagt hat es dem Arm niemand."""
    scene, ort = vor(welt, 0.90, tief=0.14)
    oben, vorn = scene.table_top_z, scene.table_front_x
    fremd = [tiefe.Cylinder('vase', ort[0] - 0.02, ort[1] - 0.17, oben, 0.05, 0.30),
             tiefe.Box('paket', (ort[0] + 0.03, ort[1] + 0.18, oben + 0.10), (0.15, 0.10, 0.20), 0.3),
             tiefe.Box('rueckwand', (vorn + 0.62, 0.0, 0.2), (0.04, 4.0, 2.0)),
             tiefe.Box('haengeschrank', (vorn + 0.43, 0.0, oben + 0.50 + 0.35), (0.35, 4.0, 0.70))]
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort), *fremd])
    assert fund.wahl, fund.grund
    koerper = [umgebung.koerper(b) for b in fremd]
    assert abstand(welt, scene, war, koerper) > 0.010
    for _, haltungen in fund.wahl:
        assert abstand(welt, scene, haltungen, koerper) > 0.010
    drin = np.any([b.contains(fund.karte.mitten(), -0.005) for b in koerper], axis=0)
    assert drin.sum() > 1000 and fund.karte.gesperrt().ravel()[drin].all()


def test_a_bottle_is_gripped_like_a_can(welt):
    """Ihr Bauch steht weit über den schmalen Verschluss hinaus. Hielte der Arm ihn für etwas Fremdes, griffe er sie nie."""
    scene, ort = vor(welt, 0.75)
    fund, _ = umsehen_mit(welt, scene, ort, [tiefe.Bottle('ziel', *ort, scene.table_top_z, 0.033, 0.21, 0.12, 0.014)])
    assert fund.plan, fund.grund
    assert fund.messung.width == pytest.approx(0.066, abs=0.005) and math.dist(fund.messung.center[:2], ort) < 0.003


@pytest.mark.parametrize('hoehe, tief, zufall', [(0.62, 0.12, 1), (0.90, 0.10, 4), (1.02, 0.10, 2)])
def test_he_reaches_into_a_cupboard_like_onto_a_table(welt, hoehe, tief, zufall):
    """Darüber, daneben und dahinter ist alles zu, und im Fach steht noch mehr. Dafür gibt es keine eigene Regel."""
    scene, ort = vor(welt, hoehe, tief)
    schrank = umgebung.fach(np.random.default_rng(zufall), scene, ort, DOSE[0])
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort), *schrank], gemeldet=ort + [0.01, 0.01])
    assert fund.wahl, fund.grund
    koerper = [umgebung.koerper(b) for b in schrank]
    haut = umsehen.held_surface(fund.ziel, 0.06)
    for g, haltungen in fund.wahl:
        assert abstand(welt, scene, [*war, *haltungen], koerper) > 0.010
        # Angehoben und mit stillem Arm kommt er gerade wieder heraus, auch mit dem Gegenstand.
        assert welt.umsicht.kommt_zurueck(fund.karte, haltungen[-1], haut, luft=0.0) or g.pitch_deg


def test_what_the_robot_measures_beside_itself(welt):
    """Die gewürfelte Tür steht außen am Fach, die Wand dort, wo sie soll. Hinter der Kante und neben der Schulter zählt nichts."""
    scene, ort = vor(welt, 0.80, 0.10)
    schrank = umgebung.fach(np.random.default_rng(5), scene, ort, 0.033)
    tuer = umgebung.tuer(scene, ort, schrank)
    wand = next(b for b in schrank if b.name == 'seite_aussen')
    neben = abs(scene.foot[1])
    assert umgebung.platz(scene, schrank) == pytest.approx((neben - 0.80, neben + 0.80)), 'weiter misst der L2 nicht'
    aussen, innen = umgebung.platz(scene, [*schrank, tuer])
    assert aussen == pytest.approx(wand.center[1] + wand.size[1] / 2, abs=0.002) and innen == pytest.approx(neben + 0.80)
    for art in ('wand', 'kuehlschrank'):
        assert umgebung.platz(scene, [umgebung.nebenan(scene, ort, art, 0.30)])[0] == pytest.approx(-0.30, abs=0.002)
    hinten = tiefe.Box('stuhl', (-0.20, -0.30, 0.0), (0.40, 0.40, 1.0), 0.0)
    assert umgebung.platz(scene, [hinten])[0] == pytest.approx(neben - 0.80), 'dort sieht er nichts'


def neben(scene, frei):
    """Dieselbe Szene, und außen neben der Schulter ist nur so viel Platz: (Szene, die offene Tür dort)."""
    tuer = tiefe.Box('tuer', (scene.table_front_x - 0.20, -frei - 0.02, scene.table_top_z), (0.40, 0.02, 1.2), 0.0)
    return flaeche.mit_seiten(scene, (-frei, 1.0, -0.50)), tuer


@pytest.mark.parametrize('hoehe, tief, frei', [(0.75, 0.12, 0.33), (0.90, 0.10, 0.30)])
def test_beside_an_open_cupboard_door_he_stays_in_his_lane(welt, hoehe, tief, frei):
    scene, ort = vor(welt, hoehe, tief, seitlich=-0.15)
    eng, tuer = neben(scene, frei)
    fund, war = umsehen_mit(welt, eng, ort, [dose(scene, ort), tuer])
    assert fund.wahl, fund.grund
    for _, haltungen in fund.wahl:
        assert abstand(welt, scene, [*war, *haltungen], [umgebung.koerper(tuer)]) > 0.010


def test_driving_back_draws_the_elbow_only_through_what_somebody_saw(welt):
    """Er steht beim Griff außen ab und kommt beim Zurückfahren neben die Stelle, an der vorher die Schulter war."""
    scene, ort = vor(welt, 0.62, 0.12)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    m = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), 0.115, 0.065, 0.065, 0.0, scene.table_top_z)
    geht = {}
    for hinten in (None, -0.50, -0.40, -0.21):
        eng = scene if hinten is None else flaeche.mit_seiten(scene, (-0.54, 1.06, hinten))
        wege = umsehen.Wege(welt.umsicht, eng, k, blick.body_of(m, 'dose'), umsehen.griffe(m, 'dose', scene.table_top_z))
        geht[hinten] = {n for n in range(len(wege.strecken)) if wege.geht(n)}
        assert (umsehen.BLIND in wege.gruende) is (len(geht[hinten]) < len(geht[None]))
        wand = next((b for b in eng.obstacles if b.name == flaeche.HINTEN), None)
        for n in geht[hinten] if wand else ():
            arm = welt.umsicht._oberflaeche(wege.strecken[n][1][-1])
            for weg in np.arange(0.0, flaeche.ZURUECK - eng.table_front_x, 0.01):
                assert not wand.contains(arm - [weg, 0.0, 0.0], 0.01).any()
        assert welt.umsicht.blind_zurueck(eng, griffablauf.TRAGEN_AM_TISCH) is (hinten in (-0.40, -0.21))
    assert geht[-0.50] == geht[None] and geht[-0.50] > geht[-0.40] >= geht[-0.21], 'einen halben Meter weit muss jemand gesehen haben'


@pytest.mark.parametrize('hinten, geduldig', [(0.32, True), (0.32, False), (0.50, False)])
def test_if_only_the_view_to_the_rear_is_missing_he_says_that(welt, hinten, geduldig):
    """Fund der Fahr-Sitzung vom 31.12.2026: Der Roboter fuhr aus zu kurzer Entfernung an, und der Arm bat dreimal die Person, vor einem
    leeren Tisch Platz zu machen. Kann der Roboter noch einmal heranfahren, sagt er es gleich."""
    scene, ort = vor(welt, 0.75, tief=0.15, seitlich=-0.115)
    eng = flaeche.mit_seiten(scene, (-0.80, 0.80, -hinten))
    fund, war = umsehen_mit(welt, eng, ort, [dose(scene, ort)], wahr=scene, geduldig=geduldig)
    if hinten == 0.50:
        assert fund.wahl and not fund.blind, fund.grund
    else:
        assert not fund.wahl and fund.blind and fund.grund == umsehen.BLIND and fund.meldung == griffmeldung.ZU_KURZ
        assert len(war) < (umsehen.BLICKE if geduldig else umsehen.NOCH) and 'weiter weg' in griffmeldung.satz(fund.meldung, 'Dose')


def test_in_a_lane_too_narrow_to_look_he_says_so(welt):
    """Nicht „nicht gefunden“: Er hat gar nicht hingesehen."""
    scene, ort = vor(welt, 0.90, 0.10, seitlich=0.0)
    eng, tuer = neben(scene, 0.14)
    fund, war = umsehen_mit(welt, eng, ort, [dose(scene, ort), tuer])
    assert not war and not fund.wahl and fund.grund == 'kein Blick dorthin' and fund.meldung == griffmeldung.ZUGESTELLT


def test_an_object_that_is_walled_in_is_left_alone(welt):
    """Rundherum steht etwas, 2 cm daneben: Der Greifer passt nicht dazwischen, und die Person erfährt es."""
    scene, ort = vor(welt, 0.75)
    oben = scene.table_top_z
    ringsum = [tiefe.Box(f'paket_{i}', (ort[0] + dx, ort[1] + dy, oben + 0.075), groesse) for i, (dx, dy, groesse) in enumerate((
        (-0.075, 0.0, (0.04, 0.20, 0.15)), (0.075, 0.0, (0.04, 0.20, 0.15)),
        (0.0, -0.075, (0.19, 0.04, 0.15)), (0.0, 0.075, (0.19, 0.04, 0.15))))]
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort), *ringsum])
    assert not fund.wahl and fund.grund
    assert fund.meldung == griffmeldung.ZUGESTELLT
    assert 'Platz machen' in griffmeldung.satz(fund.meldung, 'Dose')
    assert abstand(welt, scene, war, [umgebung.koerper(b) for b in ringsum]) > 0.010


def test_what_is_wider_than_the_gripper_opens_is_left_alone(welt):
    scene, ort = vor(welt, 0.75)
    fund, war = umsehen_mit(welt, scene, ort, [tiefe.Cylinder('ziel', *ort, scene.table_top_z, 0.050, 0.115)])
    assert not fund.wahl and fund.messung is None and 'breiter' in fund.grund and fund.meldung == griffmeldung.ZUGESTELLT
    assert len(war) <= umsehen.BLICKE


def test_nothing_there_and_out_of_reach_have_their_own_reasons(welt):
    scene, ort = vor(welt, 0.75)
    fund, war = umsehen_mit(welt, scene, ort, [])
    assert not fund.wahl and fund.messung is None and fund.meldung == griffmeldung.NICHT_GEFUNDEN
    assert 1 <= len(war) <= 2, 'ist die Stelle frei gesehen, sucht er nicht weiter'
    assert fund.ort(scene) is None
    weit = np.array([scene.table_front_x + 0.42, -0.10])
    fund, war = umsehen_mit(welt, scene, weit, [dose(scene, weit)])
    assert not fund.wahl and fund.meldung == griffmeldung.NICHT_ERREICHBAR and len(war) <= 3, 'auch etwas näher käme er nicht hin'
    wirklich = [weit[0] + scene.foot[0], weit[1] + scene.foot[1], 0.75]
    assert np.allclose(fund.ort(scene), wirklich, atol=0.010), 'der Roboter erfährt, wohin er neu anfahren soll'


@pytest.mark.parametrize('stelle', [(0.12, -0.05), (0.19, 0.05), (0.26, -0.25), (0.26, 0.15)])
def test_an_empty_spot_is_called_empty_and_not_blocked(welt, stelle):
    """Aus der Ferne hielt er das Rauschen der Platte für Dinge, sah zehnmal hin und sagte, die Stelle sei zugestellt (02.01.2027)."""
    scene, _ = vor(welt, 0.75)
    ort = np.array([scene.table_front_x + stelle[0], stelle[1]])
    daneben = dose(scene, ort + [0.10, -0.15])                          # steht woanders, als die OAK meldet
    for dinge in ([], [daneben]):
        fund, war = umsehen_mit(welt, scene, ort, dinge)
        assert not fund.wahl and fund.meldung == griffmeldung.NICHT_GEFUNDEN and len(war) <= 3, (fund.grund, len(war))


def test_what_he_only_saw_from_afar_is_forgotten_when_nothing_is_there(welt, monkeypatch):
    """Eine Spiegelung, oder jemand hat ihn inzwischen weggenommen: Aus der Nähe ist dort nichts."""
    scene, ort = vor(welt, 0.75)
    wirklich, blicke = messen.measure, []

    def erster_blick_luegt(points, *a, **k):
        blicke.append(1)
        if len(blicke) > 1:
            return wirklich(points, *a, **k)
        mitte = np.array([*ort, scene.table_top_z])
        return messen.Measurement(True, '', mitte, 0.115, 0.065, 0.065, 0.0, scene.table_top_z, 500, {'deckel': 200, 'gesehen': mitte[:2]})
    monkeypatch.setattr(messen, 'measure', erster_blick_luegt)
    fund, war = umsehen_mit(welt, scene, ort, [])
    assert not fund.wahl and fund.messung is None and fund.meldung == griffmeldung.NICHT_GEFUNDEN and 2 <= len(war) <= 4, (fund.grund, len(war))


def test_measured_from_afar_it_is_not_given_up_while_it_might_be_in_reach(welt):
    """Aus 53 cm maß er eine 60 mm lange Schachtel als 71 mm, fand dafür keinen Griff und gab auf. 20 cm davor passte alles (02.01.2027)."""
    scene, oben = vor(welt, 0.75)[0], welt.scene.table_top_z
    k, ort = karte.Karte(scene), np.array([scene.table_front_x + 0.12, 0.15])
    welt.world.scene = scene

    def gemessen(x, y, breite, lang):
        return messen.Measurement(True, '', np.array([x, y, oben]), 0.10, breite, lang, math.radians(176), oben, 1000, {})

    def wege(m):
        return umsehen.Wege(welt.umsicht, scene, k, blick.body_of(m, 'schachtel'), umsehen.griffe(m, 'schachtel', oben))
    wahr, falsch = gemessen(*ort, 0.040, 0.060), gemessen(*(ort + [0.007, 0.003]), 0.044, 0.071)
    assert wege(wahr).erreichbar
    if not wege(falsch).erreichbar:
        assert umsehen.knapp_erreichbar(wege(falsch), falsch, 'schachtel', oben, None, 0.0065)
    weit = gemessen(scene.table_front_x + 0.42, -0.10, 0.040, 0.060)
    assert not umsehen.knapp_erreichbar(wege(weit), weit, 'schachtel', oben, None, 0.020)


def test_when_almost_everything_is_seen_a_few_more_looks_are_worth_it(welt, monkeypatch):
    """Nach zehn Blicken fehlten noch 6 von 45000 Zellen, und er gab auf (02.01.2027)."""
    scene, ort = vor(welt, 0.75, 0.24, -0.10)
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    assert fund.wahl and len(war) > 2
    monkeypatch.setattr(umsehen, 'BLICKE', len(war) - 1)
    monkeypatch.setattr(umsehen, 'FAST', 10 ** 6)
    noch, war_noch = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    assert noch.wahl and len(war_noch) == len(war)
    monkeypatch.setattr(umsehen, 'FAST', 0)
    auf, war_auf = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    assert not auf.wahl and len(war_auf) == len(war) - 1


def test_a_box_wants_a_steeper_look_than_a_can(welt):
    """Flach aus der Nähe ist die Oberseite einer Schachtel nur ein paar Bildpunkte hoch, und hinten verwischt sie. Aus 23 cm und 15° lag sie
    5 mm daneben, obwohl der Arm höchstens 2 erwartete (02.01.2027)."""
    scene, ort = vor(welt, 0.75)
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + 0.05), 0.036, 0.10)
    oben = np.array([*ort, scene.table_top_z + 0.10])

    def von(weit, grad, art):
        strahl = np.array([-math.cos(math.radians(grad)), 0.0, math.sin(math.radians(grad))])
        return float(umsehen.messfehler(ziel, oben + weit * strahl, umsehen.JE_M.get(art, 0.0))[0])
    assert von(0.23, 15, 'dose') < umsehen.GENAU < von(0.23, 15, 'schachtel') < umsehen.UNGENAU
    assert von(0.23, 30, 'schachtel') < umsehen.GENAU and von(0.60, 40, 'schachtel') == von(0.60, 40, 'dose'), 'weit weg zählt nur das Rauschen'
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
    flach = {}
    for art in ('dose', 'schachtel'):
        welt.umsicht.vergessen(art)
        nummern = np.arange(len(welt.umsicht.q))
        gut = nummern[welt.umsicht._im_bild(umsehen.Bedarf(k, np.zeros(k.form, bool)), welt.umsicht.lagen[nummern], ziel, umsehen.GENAU)]
        weg = welt.umsicht.lagen[gut][:, :3, 3] - oben
        weit = np.linalg.norm(weg, axis=1)
        flach[art] = float(np.degrees(np.arcsin(weg[:, 2] / weit))[weit > 0.22].min())
    assert flach['dose'] < 14 and flach['schachtel'] > 16, flach
    welt.umsicht.vergessen()


def test_a_spot_counts_as_empty_only_when_it_was_seen(welt):
    scene, ort = vor(welt, 0.75)
    k = karte.Karte(scene)
    assert not umsehen.leer_gesehen(k, ort, 0.08), 'noch niemand hat hingesehen'
    k.zustand[:] = karte.FREI
    assert umsehen.leer_gesehen(k, ort, 0.08)
    ding = szene.Cylinder('etwas', (*ort, scene.table_top_z + 0.04), 0.02, 0.08)
    for wert in (karte.UNBEKANNT, karte.BELEGT):
        k.zustand[ding.contains(k.mitten()).reshape(k.form)] = wert
        assert not umsehen.leer_gesehen(k, ort, 0.08)


def test_a_wrong_height_shows_at_the_first_view(welt):
    """Die Fläche ist 3 cm höher als gemessen. Beim ersten Blick steht der Arm noch vor der Kante und merkt es dort."""
    scene, ort = vor(welt, 0.75)
    wahr = flaeche.Flaeche(scene.table_front_x, 0.0, 0.78).in_szene(welt.scene, reserve=0.0)
    war = []
    with pytest.raises(flaeche.Unbrauchbar, match='höher'):
        umsehen_mit(welt, scene, ort, [dose(wahr, ort)], wahr=wahr, geht=lambda q: war.append(q) or True)
    assert len(war) == 1
    assert abstand(welt, wahr, war, [next(b for b in wahr.obstacles if b.name == 'tisch')]) > 0.010


def test_a_view_that_cannot_be_reached_is_replaced_as_long_as_there_are_others(welt, monkeypatch):
    scene, ort = vor(welt, 0.75)
    gefragt, naechster = [], welt.umsicht.naechster

    def merken(k, maske, nah=None, ohne=(), von=None, anzahl=3, **mehr):
        nummern = {int(np.flatnonzero((welt.umsicht.q == np.array(q)).all(axis=1))[0]) for q in gefragt}
        assert nummern <= {int(n) for n in ohne}                        # was schon dran war, wird gar nicht erst angeboten
        gut = naechster(k, maske, nah, ohne, von, anzahl, **mehr)
        assert not {int(n) for _, n in gut} & {int(n) for n in ohne}
        return gut
    monkeypatch.setattr(welt.umsicht, 'naechster', merken)

    def geht(q):
        gefragt.append(tuple(q))
        return len(gefragt) > 4                                         # zu den ersten vier Blicken findet MoveIt keinen Weg
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)], geht=geht)
    assert fund.wahl and len(war) == len(gefragt) - 4
    assert len(set(gefragt)) == len(gefragt)
    gefragt.clear()
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)], geht=lambda q: False)
    assert not war and not fund.wahl and fund.grund == 'kein Blick dorthin'


def test_if_there_is_no_other_view_he_tries_the_refused_ones_again(welt, monkeypatch):
    """Neben einer offenen Tür gibt es oft nur einen guten Blick, und MoveIt findet erst beim zweiten oder dritten Mal hin."""
    scene, ort = vor(welt, 0.75)
    _, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    nur, naechster, gefragt = {tuple(q) for q in war}, welt.umsicht.naechster, Counter()

    def wenige(k, maske, nah=None, ohne=(), von=None, anzahl=3, **mehr):
        return [(z, n) for z, n in naechster(k, maske, nah, ohne, von, 30, **mehr) if tuple(welt.umsicht.q[n]) in nur][:anzahl]
    monkeypatch.setattr(welt.umsicht, 'naechster', wenige)

    def geht(q, erst=umsehen.GEDULD):
        gefragt[tuple(q)] += 1
        return gefragt[tuple(q)] >= erst
    fund, noch = umsehen_mit(welt, scene, ort, [dose(scene, ort)], geht=geht)
    assert fund.wahl and {tuple(q) for q in noch} == nur
    gefragt.clear()
    fund, noch = umsehen_mit(welt, scene, ort, [dose(scene, ort)], geht=lambda q: geht(q, 99))
    assert not noch and fund.grund == 'kein Blick dorthin' and max(gefragt.values()) <= 1 + umsehen.GEDULD


def test_only_what_is_seen_whole_gets_measured(welt):
    """Am Bildrand, hinter den Fingern oder hinter einer Vase wäre ein Gegenstand scheinbar schmaler."""
    world, scene = welt.world, vor(welt, 0.75)[0]
    ziel = szene.Cylinder('ziel', (0.45, 0.0, scene.table_top_z + 0.0575), *DOSE)
    leer, greifer = np.zeros((world.camera.height, world.camera.width)), world.gripper_depth()
    oben = [0.45, 0.0, scene.table_top_z + DOSE[1]]

    def ganz(ziel_punkt, davor=leer):
        return umsehen.ganz_zu_sehen(world.camera, world.look_at(ziel_punkt, 0.25, 50, 180), davor, ziel, 0.004)
    assert ganz(oben)
    assert not ganz([0.45, 0.24, oben[2]])                              # halb aus dem Bild
    # so gedreht, dass die Dose im Bild genau auf einem Finger liegt
    v, u = np.argwhere(greifer < 1.0)[len(np.argwhere(greifer < 1.0)) // 2]
    strahl = world.camera.rays()[v, u] / np.linalg.norm(world.camera.rays()[v, u])
    lage = world.look_at(oben, 0.25, 50, 180)
    gedreht = lage.copy()
    gedreht[:3, :3] = lage[:3, :3] @ geo.rot(np.cross(strahl, [0.0, 0.0, 1.0]), math.acos(strahl[2]))
    p = gedreht[:3, :3].T @ (np.array(oben) - gedreht[:3, 3])
    assert np.allclose(p[:2] / p[2] * world.camera.fx + [world.camera.cx, world.camera.cy], [u, v], atol=1.0)
    assert not umsehen.ganz_zu_sehen(world.camera, gedreht, greifer, ziel, 0.004)
    vase = tiefe.render(world.camera, lage, [tiefe.Cylinder('v', 0.36, 0.03, scene.table_top_z, 0.02, 0.20)], noise=False)
    assert not umsehen.ganz_zu_sehen(world.camera, lage, vase, ziel, 0.004)
    assert not umsehen.ganz_zu_sehen(world.camera, lage, -vase, ziel, 0.004), 'auch nicht hinter ihrem verwischten Rand'
    for ab in (15, 30, 60):                                             # Sein eigener Rand verdeckt ihn nicht, wie flach er auch hinsieht
        lage = world.look_at(oben, 0.20, ab, 180)
        selbst = world.trim(tiefe.render(world.camera, lage, [dose(scene, (0.45, 0.0)), *platte(scene)], rng=np.random.default_rng(ab)), lage)
        assert umsehen.ganz_zu_sehen(world.camera, lage, selbst, ziel, 0.004), ab


def unsicher(welt, k, orte, ziel):
    return welt.umsicht._unsicher(k, np.reshape(orte, (-1, 3)), umsehen.Bedarf(k, k.zustand == karte.UNBEKANNT), ziel)


def test_a_line_of_sight_through_the_unseen_counts_as_blocked(welt):
    """Links steht eine Flasche, rechts war noch niemand. Nur von vorn ist der Blick auf den Gegenstand sicher frei."""
    scene, ort = vor(welt, 0.75, tief=0.15, seitlich=0.0)
    k = karte.Karte(scene)
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + DOSE[1] / 2), *DOSE)
    hinten, quer = (k.mitten()[:, 0] - scene.table_front_x).reshape(k.form), k.mitten()[:, 1].reshape(k.form)
    k.zustand[quer < 0.10] = karte.FREI
    k.zustand[np.hypot(hinten - 0.08, quer + 0.10) < 0.04] = karte.BELEGT
    k.zustand[hinten > 0.20] = karte.UNBEKANNT                          # hinter ihm liegt sein Schatten, der stört nicht
    vorn, links, rechts = unsicher(welt, k, [np.array(ziel.center) + [-0.30, y, 0.15] for y in (0.0, -0.20, 0.35)], ziel)
    assert vorn < 0.1 and links > 0.3 and rechts > 0.9, (vorn, links, rechts)


def test_he_prefers_the_view_that_is_sure_to_show_the_object(welt, monkeypatch):
    """Genau dort, wo er am liebsten hindurchsähe, war noch niemand. Es könnte etwas im Bild stehen, also sieht er anders hin."""
    scene, ort = vor(welt, 0.85, tief=0.14)
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + DOSE[1] / 2), *DOSE)

    def blicke(k):
        welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
        try:
            gefunden = welt.umsicht.naechster(k, np.zeros(k.form, bool), nah=ziel)
        finally:
            welt.world.scene = welt.scene
        assert gefunden
        return [welt.umsicht.lagen[n][:3, 3] for _, n in gefunden]
    frei, k = karte.Karte(scene), karte.Karte(scene)
    frei.zustand[...] = k.zustand[...] = karte.FREI
    frei.bilder = k.bilder = 1
    weg = blicke(frei)[0][:2] - ziel.center[:2]
    davor = ziel.center[:2] + 0.06 * weg / np.hypot(*weg)
    k.zustand[(np.hypot(*(k.mitten()[:, :2] - davor).T) < 0.015).reshape(k.form)] = karte.UNBEKANNT
    mit = unsicher(welt, k, blicke(k), ziel).max()
    monkeypatch.setattr(umsehen, 'UNSICHER', 0.0)
    ohne = blicke(k)
    monkeypatch.undo()
    assert mit < 0.1 and unsicher(welt, k, ohne, ziel).max() > 0.3


def test_a_near_look_is_as_good_as_asked_for(welt):
    """Gefragt sind Blicke, die ihn genau genug messen, nicht noch einer, der es kaum besser macht."""
    scene, ort = vor(welt, 0.75, tief=0.14)
    ziel, k = szene.Cylinder('ziel', (*ort, scene.table_top_z + DOSE[1] / 2), *DOSE), karte.Karte(scene)
    k.zustand[...] = karte.FREI
    k.bilder = 1
    welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
    for genau in (0.004, umsehen.GENAU, 0.002):
        blicke = welt.umsicht.naechster(k, np.zeros(k.form, bool), nah=ziel, genau=genau)
        assert blicke and max(umsehen.messfehler(ziel, welt.umsicht.lagen[n][:3, 3])[0] for _, n in blicke) <= genau
    assert welt.umsicht.naechster(k, np.zeros(k.form, bool), nah=ziel, genau=0.00001) == []


def test_flat_and_distant_looks_measure_worse(welt):
    """Aus 42 cm und 17 Grad abwärts lag eine Dose 8 mm daneben. So ein Blick reicht zum Suchen, nicht zum Greifen."""
    ziel = szene.Cylinder('ziel', (0.45, 0.0, -0.25), *DOSE)
    oben = np.array([0.45, 0.0, -0.25 + DOSE[1] / 2])

    def fehler(weit, grad):
        strahl = np.array([-math.cos(math.radians(grad)), 0.0, math.sin(math.radians(grad))])
        return float(umsehen.messfehler(ziel, oben + weit * strahl)[0])
    assert fehler(0.42, 17) > 0.005 > umsehen.GENAU > fehler(0.42, 40) > fehler(0.25, 40)
    assert umsehen.GENAU > fehler(0.33, 25), 'an der Küchenzeile und im Fach kommt er oft nicht steiler hin'


def test_he_grasps_only_what_was_measured_from_a_good_look(welt, monkeypatch):
    """Jeder Blick auf den Gegenstand ist zu ungenau: Dann greift er nicht und sagt, woran es liegt."""
    scene, ort = vor(welt, 0.75)
    monkeypatch.setattr(umsehen, 'GENAU', 0.0002)
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    assert not fund.wahl and fund.messung is not None and len(war) > 3
    assert 'ungenau' in fund.grund and fund.meldung == griffmeldung.ZUGESTELLT


def test_a_neighbour_is_not_grasped_in_place_of_the_reported_object(welt):
    """Der Gegenstand ist auf 1,5 cm gemeldet, dort steht nichts. 9 cm daneben steht eine andere Dose, die bleibt stehen."""
    scene, ort = vor(welt, 0.75)
    fund, _ = umsehen_mit(welt, scene, ort, [dose(scene, ort + [0.0, 0.09])], daneben=0.015)
    assert not fund.wahl and fund.messung is None and fund.meldung == griffmeldung.NICHT_GEFUNDEN
    fund, _ = umsehen_mit(welt, scene, ort, [dose(scene, ort + [0.0, 0.02])], daneben=0.015)
    assert fund.wahl and math.dist(fund.messung.center[:2], ort + [0.0, 0.02]) < 0.005


def test_a_grasp_through_space_that_stays_unseen_comes_last(welt):
    scene, ort = vor(welt, 0.75, tief=0.14)
    mass = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), DOSE[1], 0.065, 0.065, 0.0, scene.table_top_z, 1000)
    k = karte.Karte(scene)
    k.zustand[...] = karte.FREI
    wege = umsehen.Wege(welt.umsicht, scene, k, blick.body_of(mass, 'dose'), umsehen.griffe(mass, 'dose', scene.table_top_z))
    alle = [w[1] for w in wege.moegliche(k, 8)]
    nur = {(a, b): np.argwhere(wege._raeume[a][1] & ~wege._raeume[b][1]) for a in alle for b in alle if a != b}
    a, b = next((a, b) for a, b in nur if len(nur[a, b]) and len(nur[b, a]) > 150)
    wege.ohne.update(set(alle) - {a, b})
    k.zustand[tuple(nur[a, b][0])] = karte.UNBEKANNT                    # dem einen fehlt eine Zelle, dem anderen zwei
    k.zustand[tuple(nur[b, a][:2].T)] = karte.UNBEKANNT
    assert [w[:2] for w in wege.moegliche(k, 8)] == [(1, a), (2, b)]
    vergeblich = np.zeros(k.form, int)
    vergeblich[tuple(nur[a, b][0])] = 1
    assert [w[:2] for w in wege.moegliche(k, 8, vergeblich)] == [(2, b), (1, a)]
    assert [w[1] for w in wege.moegliche(k, 1, vergeblich)] == [b]
    # Fehlt dem anderen viel mehr, sieht er lieber noch einmal hin. Erst nach dem zweiten Blick umsonst nicht mehr.
    k.zustand[tuple(nur[b, a][:150].T)] = karte.UNBEKANNT
    assert [w[:2] for w in wege.moegliche(k, 8, vergeblich)] == [(1, a), (150, b)]
    assert [w[1] for w in wege.moegliche(k, 8, 2 * vergeblich)] == [b, a]


def test_only_what_a_look_should_have_shown_counts_as_looked_for_in_vain(welt):
    k = karte.Karte(welt.scene)
    maske, hier, anderswo = np.zeros(k.form, bool), (karte.KANTE + 20, 100, karte.OBEN + 20), (karte.KANTE + 20, 20, karte.OBEN + 20)
    maske[hier] = maske[anderswo] = True
    bedarf = umsehen.Bedarf(k, maske)
    lage = welt.world.look_at(k.ort([hier])[0], 0.25, 60, 180)
    sichtbar = bedarf.sichtbar(welt.world.camera, lage)
    assert {tuple(int(v) for v in n) for n in bedarf.nummer[sichtbar]} == {hier} and bedarf.zeigt(welt.world.camera, lage) == 0.5
    umsonst = bedarf.umsonst(sichtbar)
    assert umsonst[hier] and umsonst[hier[0] + 2, hier[1], hier[2]] and not umsonst[anderswo]
    k.zustand[hier] = karte.FREI
    assert not bedarf.umsonst(sichtbar).any()
    assert not bedarf.umsonst(np.zeros(len(bedarf.nummer), bool)).any()         # ein Blick, der nichts davon zeigen sollte


def test_the_robot_itself_stands_in_the_way_of_a_look(welt):
    """Hinter dem Kasten des L2 ist nichts zu sehen. Der Arm hielt solche Blicke für die besten und sah achtmal umsonst hin."""
    l2 = next(b for b in welt.scene.obstacles if b.name == 'koerper_l2_gehaeuse')
    k = karte.Karte(welt.scene)
    dort = np.array(l2.center) + [0.09, 0.125, -0.093]
    zelle = tuple(int(v) for v in k.nummern(k.lokal(dort))[0])
    maske = np.zeros(k.form, bool)
    maske[zelle[0] - 1:zelle[0] + 2, zelle[1] - 1:zelle[1] + 2, zelle[2]] = True
    assert maske.sum() == 9 and zelle[0] > karte.KANTE
    davor, darueber = welt.world.look_at(dort, 0.35, 35, 244), welt.world.look_at(dort, 0.30, 75, 180)
    ohne, mit = umsehen.Bedarf(k, maske), umsehen.Bedarf(k, maske, welt.umsicht.im_weg)
    assert ohne.zeigt(welt.world.camera, davor) == 1.0 and mit.zeigt(welt.world.camera, davor) == 0.0
    assert mit.zeigt(welt.world.camera, darueber) == 1.0                        # von oben geht es am Kasten vorbei


def test_he_remembers_where_a_look_showed_nothing(welt, monkeypatch):
    """Vor dem Gegenstand steht etwas, von dem die Kamera nie einen Wert bekommt, etwa Glas."""
    scene, ort = vor(welt, 0.75, tief=0.14)
    sehen, moegliche, gemerkt = karte.Karte.sehen, umsehen.Wege.moegliche, []
    p = karte.Karte(scene).mitten() - [scene.table_front_x, ort[1], scene.table_top_z]
    glas = (np.abs(p[:, 0] - 0.06) < 0.02) & (np.abs(p[:, 1] - 0.02) < 0.02) & (p[:, 2] < 0.10)

    def ohne_wert(self, *args):
        sehen(self, *args)
        self.zustand[glas.reshape(self.form)] = karte.UNBEKANNT

    def merken(self, k, anzahl, vergeblich):
        gemerkt.append(float(vergeblich.ravel()[glas].mean()))
        return moegliche(self, k, anzahl, vergeblich)
    monkeypatch.setattr(karte.Karte, 'sehen', ohne_wert)
    monkeypatch.setattr(umsehen.Wege, 'moegliche', merken)
    fund, _ = umsehen_mit(welt, scene, ort, [dose(scene, ort)])
    assert not fund.wahl and gemerkt[0] == 0.0 and gemerkt[-1] > 0.4, (fund.unbekannt, gemerkt)


def test_if_moveit_finds_no_way_he_looks_again_and_asks_again(welt):
    """Nach einem Blick war es für die Bahn zum Vorgriff zu eng. Mit dem nächsten kennt er mehr freien Raum."""
    scene, ort = vor(welt, 0.75)
    gefragt = []

    def erst_beim_zweiten_mal(fund):
        gefragt.append((fund.blicke, fund.wahl[0][0]))
        return len({blicke for blicke, _ in gefragt}) > 1
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)], planen=erst_beim_zweiten_mal)
    assert fund.wahl and fund.plan and fund.blicke == gefragt[0][0] + 1 == len(war)
    gefragt.clear()
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort)], planen=lambda fund: gefragt.extend(g for g, _ in fund.wahl))
    assert not fund.wahl and fund.grund == 'kein Weg zum Griff' and fund.meldung == griffmeldung.ZUGESTELLT
    oft = [sum(g is h for h in gefragt) for g in gefragt]
    assert max(oft) == 2, 'denselben Griff lehnt MoveIt höchstens zweimal ab'


def test_a_half_seen_object_is_looked_for_where_it_was_seen(welt, monkeypatch):
    """Der Kreis durch einen halb verdeckten Becherrand ging 12 cm daneben. Dort suchte der Arm weiter und fand nichts."""
    scene, ort = vor(welt, 0.75)
    gemessen, ganz, naechster, gesucht = messen.measure, umsehen.ganz_zu_sehen, umsehen.Umsicht.naechster, []

    def halb(*args):
        m = gemessen(*args)
        return replace(m, center=m.center - [0.0, 0.12, 0.0]) if m.ok and not gesucht else m

    def merken(self, k, maske, nah=None, *args, **mehr):
        gesucht.extend([] if nah is None else [nah.center[:2]])
        return naechster(self, k, maske, nah, *args, **mehr)
    monkeypatch.setattr(umsehen.messen, 'measure', halb)
    monkeypatch.setattr(umsehen, 'ganz_zu_sehen', lambda *args: math.dist(args[3].center[:2], ort) < 0.06 and ganz(*args))
    monkeypatch.setattr(umsehen.Umsicht, 'naechster', merken)
    fund, _ = umsehen_mit(welt, scene, ort, [dose(scene, ort)], gemeldet=ort + [0.0, 0.07])
    assert math.dist(gesucht[0], ort) < 0.04, 'er sucht, wo die Punkte lagen'
    assert fund.wahl and math.dist(fund.messung.center[:2], ort) < 0.003


def test_the_way_back_belongs_to_the_grasp(welt):
    """Ein Brett ragt zwischen Kante und Gegenstand herein, so hoch, dass nur der angehobene Arm daran hängen bliebe."""
    scene, ort = vor(welt, 0.75, tief=0.20)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + 0.0585), 0.0345, 0.113)
    m = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), 0.115, 0.065, 0.065, 0.0, scene.table_top_z)
    wege = umsehen.Wege(welt.umsicht, scene, k, ziel, umsehen.griffe(m, 'dose', scene.table_top_z))
    alle = wege.moegliche(k, 4)
    assert alle and all(fehlt == 0 for fehlt, *_ in alle)
    hoch = [g for _, _, g, _, _ in alle if g.lift[2] - g.position[2] > 0.07]
    tief = [g for _, _, g, _, _ in alle if g.lift[2] - g.position[2] < 0.05]
    assert hoch and tief                                                # erst 8 cm, dann 4 cm
    _, _, g, haltungen, _ = alle[0]
    haut = umsehen.held_surface(ziel, 0.06)
    assert welt.umsicht.kommt_zurueck(k, haltungen[-1], haut)
    # Die Sperre liegt über der Bahn beim Heranfahren, aber in der Höhe des angehobenen Greifers
    zellen, _ = k.zellen(welt.umsicht.rueckweg(k, haltungen[-1], haut))
    hoechste = zellen[zellen[:, 0] < 5, 2].max()
    k.zustand[karte.KANTE + 2:karte.KANTE + 4, :, hoechste - 1:hoechste + 3] = karte.BELEGT
    k._weg = None
    assert not welt.umsicht.kommt_zurueck(k, haltungen[-1], haut)
    neu = wege.moegliche(k, 4)
    assert all(g.lift[2] - g.position[2] < 0.05 for _, _, g, _, _ in neu if g.pitch_deg == alle[0][2].pitch_deg)


def test_the_way_out_ends_in_front_of_the_doors_not_at_the_edge(welt):
    """Vor der Kante stehen Griffe. Beim Zurückfahren zählt der Weg, bis der Arm auch daran vorbei ist."""
    scene, ort = vor(welt, 0.75, tief=0.14)
    k = karte.Karte(scene)
    pruefer, g = erreichbar.Pruefer(welt.world), umsehen.griffe(
        messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), 0.115, 0.065, 0.065, 0.0, scene.table_top_z), 'dose', scene.table_top_z)
    q = next(haltungen[-1] for _, haltungen, grund in pruefer.strecken(g) if not grund)
    beginn = scene.table_front_x - karte.VORN                           # dort beginnt der Streifen
    vorn = welt.umsicht._oberflaeche(q)[:, 0].max()
    assert welt.umsicht.ueber_der_kante(k, q) == pytest.approx(vorn - beginn) and vorn > beginn + 0.15
    weg = welt.umsicht.rueckweg(k, q).reshape(-1, len(welt.umsicht._oberflaeche(q)), 3)
    assert weg[-1][:, 0].max() < beginn and weg[-3][:, 0].max() > beginn, 'so weit und nicht viel weiter'
    k.zustand[:] = karte.FREI
    assert welt.umsicht.kommt_zurueck(k, q)
    mitte = k.lokal(weg[-20][weg[-20][:, 0].argmax()])[0]               # ein Griff genau dort, wo er zuletzt durch den Streifen kommt
    zelle = k.nummern(np.array([[-0.04, mitte[1], mitte[2]]]))[0]
    k.zustand[tuple(zelle)] = karte.BELEGT
    k._weg = None
    assert not welt.umsicht.kommt_zurueck(k, q)


def test_after_the_drive_back_the_arm_still_knows_what_it_saw(welt):
    """Der Roboter ist zurückgefahren, der Gegenstand hängt noch über der Fläche. Die Gasse, durch die er kam, bleibt frei, alles
    andere wird um 1 cm dicker. MoveIts Hülle darf in Ungesehenes ragen, aber in nichts, was dort wirklich steht."""
    scene, ort = vor(welt, 0.92, tief=0.16)
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + 0.0585), 0.0345, 0.113)
    m = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), 0.115, 0.065, 0.065, 0.0, scene.table_top_z)
    alles_frei = karte.Karte(scene)
    alles_frei.zustand[:] = karte.FREI
    wege = umsehen.Wege(welt.umsicht, scene, alles_frei, ziel, umsehen.griffe(m, 'dose', scene.table_top_z))
    _, _, g, haltungen, _ = wege.moegliche(alles_frei, 1)[0]
    q, haut = haltungen[-1], umsehen.held_surface(ziel, 0.06)

    def raum(k, luft, huelle=False):
        return k.raum(k.zellen(welt.umsicht.rueckweg(k, q, haut, huelle))[0], luft)
    k = karte.Karte(scene)                                              # nur die Gasse ist frei gesehen, dicht daneben steht etwas
    gasse = raum(k, umsehen.LUFT_UNGESEHEN)
    k.zustand[gasse] = karte.FREI
    daneben = raum(k, 0.015) & ~raum(k, 0.010)
    k.zustand[daneben] = karte.BELEGT
    weg = 0.10
    eigene, moveit = welt.umsicht.nach_fahrt(k, weg, q, haut)
    neu = k.verschoben(weg)
    assert np.allclose(eigene.ursprung, neu.ursprung) and np.allclose(moveit.ursprung, neu.ursprung)
    rest, frei = raum(neu, umsehen.LUFT_UNGESEHEN), ~eigene.gesperrt()
    assert rest.any() and rest.sum() < gasse.sum()                      # er hängt noch darüber, aber nicht mehr so weit
    platte = np.zeros(k.form, bool)
    platte[karte.KANTE:, :, :karte.OBEN] = True                         # darin gilt nicht die Karte, sondern die Fläche
    assert (frei & gasse & rest).any() and not (frei & ~gasse & ~platte).any()
    assert not (~frei & gasse & rest).any()                             # weiter gerade zurück ginge es
    hinten = gasse & ~raum(neu, umsehen.LUFT_UNGESEHEN + 0.015)         # wo er schon war, zählt der größere Abstand
    assert hinten.any() and (~frei & hinten).any()
    huelle = raum(neu, karte.ZELLE, huelle=True)
    offen = ~moveit.gesperrt() & ~frei                                  # nur das bekommt MoveIt zusätzlich
    assert offen.any() and not (offen & ~huelle).any()
    assert not (~moveit.gesperrt() & (neu.zustand == karte.BELEGT)).any()
    # Ohne Karte ist alles gesperrt, auch die Gasse
    blind, _ = welt.umsicht.nach_fahrt(karte.Karte(scene), 0.0, q, haut)
    assert blind.gesperrt()[:, :, karte.OBEN:].all() and blind.gesperrt()[:karte.KANTE].all()


def test_a_view_past_the_end_of_the_table_counts_for_nothing(welt):
    """Über einen frei stehenden Tisch hinweg ist nur der ferne Boden, und ohne Messwert dahinter wird davor nichts frei."""
    scene, ort = vor(welt, 0.75, tief=0.26)
    k = karte.Karte(scene)
    maske = np.zeros(k.form, bool)
    x, z = karte.KANTE + round(0.30 / karte.ZELLE), karte.OBEN + round(0.155 / karte.ZELLE)
    maske[x:x + 3, 95:105, z:z + 3] = True
    bedarf = umsehen.Bedarf(k, maske)
    lage = np.eye(4)
    ab = math.radians(28)
    lage[:3, :3] = np.column_stack([[0, -1, 0], [-math.sin(ab), 0, -math.cos(ab)], [math.cos(ab), 0, -math.sin(ab)]])
    lage[:3, 3] = k.ort([[0, 100, karte.OBEN + round(0.34 / karte.ZELLE)]])[0]
    assert bedarf.zeigt(welt.world.camera, lage) > 0.8
    k.grund[round(0.60 / karte.GRUND)] = -1                             # bei 60 cm kam bei einem früheren Blick nichts
    assert umsehen.Bedarf(k, maske).zeigt(welt.world.camera, lage) < 0.1


def test_the_underside_of_a_tabletop_is_not_the_floor(welt):
    """Der Prüftisch ist nur eine Platte. Dicht unter ihrer Kante wird nur frei, was vor dem Boden zu sehen ist, und der ist 75 cm tiefer.

    Hält der Arm die Unterseite der Platte für den Boden, erwartet er dort von überall etwas zu sehen und sieht immer wieder umsonst hin:
    an drei von zehn Plätzen der Griffserie, bis ihm die Blicke ausgingen (01.01.2027).
    """
    k = karte.Karte(welt.scene)
    assert k.boden == pytest.approx(welt.scene.table_top_z - 0.75)
    assert karte.Karte(vor(welt, 0.90)[0]).boden == pytest.approx(k.boden)          # eine gemessene Fläche reicht bis zu ihm hinunter
    maske = np.zeros(k.form, bool)
    maske[2:6, 95:105, karte.OBEN - 2:karte.OBEN] = True
    dort = k.ort(np.argwhere(maske)).mean(axis=0)
    bedarf = umsehen.Bedarf(k, maske)
    assert bedarf.zeigt(welt.world.camera, welt.world.look_at(dort, 0.35, 60, 180)) == 0.0
    assert bedarf.zeigt(welt.world.camera, welt.world.look_at(dort, 0.15, 80, 180)) > 0.9


def test_what_the_edge_shows_counts_for_the_space_in_front_of_it(welt):
    """Den Streifen vor der Kante sieht er von oben nur vor dem fernen Boden. Es genügt, wenn er gleich dahinter freien Raum sieht."""
    scene, _ = vor(welt, 0.90)
    k = karte.Karte(scene)
    maske = np.zeros(k.form, bool)
    maske[4:10, 95:105, karte.OBEN + 2:karte.OBEN + 5] = True
    lage = welt.world.look_at([scene.table_front_x + 0.08, k.ort([[0, 100, 0]])[0][1], scene.table_top_z], 0.30, 50, 180)
    bedarf = umsehen.Bedarf(k, maske)
    assert bedarf.zeigt(welt.world.camera, lage) > 0.8
    anzahl = len(bedarf.zellen)                                         # und wenn nur sie selbst zählten?
    bedarf.auch, bedarf.stelle, bedarf.niedrig = bedarf.auch[:anzahl], bedarf.stelle[:anzahl], bedarf.niedrig[:anzahl]
    assert bedarf.zeigt(welt.world.camera, lage) < 0.3


def schmal(welt):
    """Ein Fach neben einer offenen Tür, 30 cm Platz: seine Karte und die Zellen, die der erste Blick zeigen soll."""
    welt.umsicht.vergessen()
    scene = flaeche.mit_seiten(flaeche.Flaeche(0.41, 0.0, 0.83).in_szene(welt.scene, reserve=0.0), (-0.30, 1.0, -0.50))
    k = karte.Karte(scene)
    welt.world.scene = replace(scene, obstacles=scene.obstacles + (k,))
    return k, umsehen.griffraum(k, (0.46, -0.21))


def test_a_new_look_never_shows_the_arm_itself(welt, monkeypatch):
    """Sonst hielte er sich selbst für ein Hindernis. Im Vorrat ist das schon aussortiert, bei neuen Haltungen noch nicht."""
    k, maske = schmal(welt)
    vorrat = len(welt.umsicht.q)
    welt.umsicht.naechster(k, maske, fein=True)
    grenze = np.median(welt.umsicht.q[vorrat:, 5])
    k, maske = schmal(welt)
    monkeypatch.setattr(umsehen, 'sieht_sich_selbst', lambda world, q: q[:, 5] > grenze)
    welt.umsicht.naechster(k, maske, fein=True)
    assert len(welt.umsicht.q) > vorrat and welt.umsicht.q[vorrat:, 5].max() <= grenze


def test_where_the_stock_has_no_look_he_finds_a_new_one(welt):
    """Ein schmales Fach neben einer offenen Tür: Keine der 12900 Haltungen passt, aber ganz in der Nähe gibt es welche."""
    umsicht, arm = welt.umsicht, welt.world.arm
    k, maske = schmal(welt)
    vorrat = len(umsicht.q)
    assert umsicht.naechster(k, maske) == [] and len(umsicht.q) == vorrat
    blicke = umsicht.naechster(k, maske, fein=True)
    assert blicke and blicke[0][0] > 0.25 and min(n for _, n in blicke) >= vorrat
    neu = umsicht.q[vorrat:]
    assert np.minimum(neu - arm.lower, arm.upper - neu).min() > math.radians(3.9)
    assert not umsehen.sieht_sich_selbst(welt.world, neu).any() and umsicht.lagen[vorrat:, 2, 2].max() < 0.0
    for _, n in blicke:
        assert umsicht.frei(n) and np.allclose(umsicht.lagen[n], arm.camera(umsicht.q[n]))
    assert [n for _, n in umsicht.naechster(k, maske)] == [n for _, n in blicke], 'beim nächsten Mal kennt er sie'
    bekannt = {tuple(q) for q in umsicht.q}                             # Lehnt MoveIt sie ab, müssen andere her
    andere = umsicht.naechster(k, maske, ohne=range(vorrat, len(umsicht.q)), fein=True)
    assert andere and not {tuple(umsicht.q[n]) for _, n in andere} & bekannt
    umsicht.vergessen()
    assert len(umsicht.q) == len(umsicht.punkte) == len(umsicht.lagen) == vorrat and max(umsicht._am_koerper, default=0) < vorrat


@pytest.mark.parametrize('nr', [4, 9, 23])
def test_between_closed_doors_he_looks_before_he_reaches_through(welt, nr):
    """Neben, über und unter dem Fach stehen geschlossene Türen und Schubladen mit Griffen bis 9 cm vor der Kante."""
    rng = np.random.default_rng(nr)
    scene, ort = vor(welt, (0.62, 0.80, 0.95)[nr % 3], 0.12)
    schrank = umgebung.fach(rng, scene, ort, DOSE[0])
    fronten = umgebung.fronten(rng, scene, ort, schrank)
    vorn = min((b.center[0] - b.size[0] / 2 for b in map(umgebung.koerper, fronten)))
    assert vorn < scene.table_front_x - 0.03
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort), *schrank, *fronten], gemeldet=ort + [0.01, -0.01])
    assert fund.wahl, fund.grund
    koerper = [umgebung.koerper(b) for b in fronten]
    for _, haltungen in fund.wahl:
        assert abstand(welt, scene, [*war, *haltungen], koerper) > 0.010
        # Auch wenn der Roboter mit stillem Arm gerade zurückfährt, streift er nichts.
        weg = welt.umsicht.rueckweg(fund.karte, haltungen[-1])
        assert not any(b.contains(weg, 0.009).any() for b in koerper)


@pytest.mark.parametrize('durchmesser, versetzt', [(0.60, 0.0), (0.90, 0.08), (1.40, -0.08), (1.20, 0.28)])
def test_at_a_round_table_the_line_in_front_of_it_is_enough(welt, durchmesser, versetzt):
    """Der Roboter meldet die Gerade, die den Tisch vorn berührt (contracts/flaeche.md, Regel 11). Dass der Tisch daneben
    zurückweicht und dort Stühle stehen, weiß der Arm nicht."""
    scene, ort = vor(welt, 0.75, 0.14)
    rund = umgebung.runder_tisch(scene, ort, durchmesser, versetzt)
    stuehle = umgebung.stuehle(np.random.default_rng(round(100 * durchmesser)), scene, rund)
    fund, war = umsehen_mit(welt, scene, ort, [dose(scene, ort), *rund, *stuehle], gemeldet=ort + [0.01, -0.01])
    assert fund.wahl, fund.grund
    koerper = [umgebung.koerper(b) for b in rund + stuehle]
    for _, haltungen in fund.wahl:
        assert abstand(welt, scene, [*war, *haltungen], koerper) > 0.010


def test_a_round_table_lies_behind_its_line(welt, monkeypatch):
    """So soll der Roboter ihn melden, auch wenn er etwas schief davor steht: Ein Punkt berührt die Gerade, der Rest liegt dahinter."""
    for grad in (-3.0, 0.0, 5.0):
        scene = flaeche.Flaeche(0.30, math.radians(grad), 0.75).in_szene(welt.scene, reserve=0.0)
        platte, fuss = rund = umgebung.runder_tisch(scene, (0.42, -0.05), 0.90, versetzt=0.06)
        winkel = np.linspace(0.0, 2 * math.pi, 3601)
        rand = np.column_stack([platte.x + platte.radius * np.cos(winkel), platte.y + platte.radius * np.sin(winkel),
                                np.full(len(winkel), scene.table_top_z)])
        x = karte.Karte(scene).lokal(rand)[:, 0]
        assert abs(x.min()) < 1e-3 and (x > -1e-6).all()
        assert platte.base + platte.height == pytest.approx(scene.table_top_z) and fuss.base == pytest.approx(scene.floor_z)
        assert rund == umgebung.vorhanden(umgebung.als_text(rund))
        assert {b.name for b in scene.obstacles} - {b.name for b in umgebung.ohne_eigenen_tisch(scene, rund)} == {'tisch'}
        assert umgebung.ohne_eigenen_tisch(scene, [dose(scene, (0.4, 0.0))]) == list(scene.obstacles)
    monkeypatch.setenv(umgebung.FREMDES_ENV, umgebung.als_text(rund))
    gezeichnet = [b.name for b in kuenstlich.World().fixed]                         # auch die Kamera sieht nur den runden
    assert 'tisch' not in gezeichnet and {'tisch_platte', 'tisch_fuss', 'boden'} <= set(gezeichnet)


def test_once_the_camera_has_seen_the_surface_a_view_without_it_changes_nothing(welt, monkeypatch):
    """Spätere Blicke zeigen oft nur den Rand der Platte oder eine Stuhllehne. Bis dahin muss er jede andere Höhe melden."""
    scene, ort = vor(welt, 0.75, 0.14)
    gefragt, messe = [], messen.measure

    def mitschreiben(*args, **mehr):
        gefragt.append((args[7], messe(*args, **mehr)))
        return gefragt[-1][1]
    monkeypatch.setattr(messen, 'measure', mitschreiben)
    fund, _ = umsehen_mit(welt, scene, ort, [dose(scene, ort)], gemeldet=ort + [0.01, -0.01])
    assert fund.wahl and len(gefragt) >= 2
    gesehen = False
    for sicher, messung in gefragt:
        assert sicher is gesehen
        gesehen = gesehen or bool(messung.table_z)
    assert gesehen


def test_what_only_the_coarse_hull_touches_may_stay_unseen(welt):
    """MoveIts Finger sind größer als die wirklichen. Eine einzige ungesehene Zelle dort hielt den Arm am leeren Tisch auf."""
    scene, ort = vor(welt, 0.75)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    ziel = szene.Cylinder('ziel', (*ort, scene.table_top_z + 0.0585), 0.0345, 0.113)
    m = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), 0.115, 0.065, 0.065, 0.0, scene.table_top_z)
    wege = umsehen.Wege(welt.umsicht, scene, k, ziel, umsehen.griffe(m, 'dose', scene.table_top_z))
    _, n, g, haltungen, _ = wege.moegliche(k, 1)[0]
    wege.ohne = set(range(len(wege.strecken))) - {n}
    _, gesehen, nur_huelle = wege._raeume[n]
    assert nur_huelle.any() and not (nur_huelle & gesehen).any()
    # Auch um den gehaltenen Gegenstand. Er sitzt nicht auf den mm so im Greifer wie geplant, und genau über Eck stieß er an.
    griffpunkt = welt.world.arm.links(haltungen[-1])[-1] @ welt.world.arm.grasp
    haut = umsehen.held_surface(ziel, g.position[2] - scene.table_top_z, 0.008, math.radians(g.pitch_deg))
    ueber_eck = k.raum(k.zellen(umsehen._bewegt(griffpunkt, haut))[0], karte.ZELLE) & ~gesehen
    assert ueber_eck.any() and not (ueber_eck & ~nur_huelle).any()

    def mit(maske, wert):
        neu = k.kopie(k.gesperrt())
        zelle = tuple(np.argwhere(maske)[maske.sum() // 2])
        neu.zustand[zelle] = wert
        neu._weg = None
        return neu, zelle
    huelle, zelle = mit(nur_huelle, karte.UNBEKANNT)
    assert wege.moegliche(huelle, 1)[0][0] == 0                         # der Griff geht
    assert huelle.gesperrt()[zelle] and not wege.fuer_moveit(huelle, [n]).gesperrt()[zelle]     # nur MoveIt sieht sie frei
    nah, zelle = mit(gesehen, karte.UNBEKANNT)
    assert wege.moegliche(nah, 1)[0][0] == 1 and wege.fuer_moveit(nah, [n]).gesperrt()[zelle]   # am Arm selbst nicht
    voll, _ = mit(wege._raeume[n][0] & nur_huelle, karte.BELEGT)
    assert wege.moegliche(voll, 1) == [], 'dort steht etwas, und MoveIt lehnte es ab'
    # Der wirkliche Arm bleibt mit seiner genauen Oberfläche 5 mm von allem weg, was in der Hülle ungesehen sein darf.
    alle = k.kopie(nur_huelle)
    q = np.array(umsehen.fill_in(haltungen, 2.0))
    glieder = welt.world.arm.links(q)
    haut = np.vstack([umsehen._bewegt(glieder[i - 1], p) for i, p in welt.umsicht.fein.items()])
    assert alle.distance(haut).min() > 0.004


def test_a_box_pushed_away_while_the_jaws_close_needs_room_behind_it(welt):
    scene, ort = vor(welt, 0.75, tief=0.14)
    spec = scene.objects['schachtel']
    m = messen.Measurement(True, '', np.array([*ort, scene.table_top_z]), spec['hoehe'], 0.04, 0.06, 0.0, scene.table_top_z)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    ziel = blick.body_of(m, 'schachtel')
    alle = [g for g in umsehen.griffe(m, 'schachtel', scene.table_top_z) if g.pitch_deg == 0]
    flach = [g for g in alle if umsehen.rueckt(g) == 0.0]
    schraeg = [g for g in alle if umsehen.rueckt(g) == umsehen.RUECKT]
    assert flach and schraeg and len(flach) + len(schraeg) == len(alle)
    assert max(g.width - g.side for g in flach) < umsehen.SCHRAEG < min(g.width - g.side for g in schraeg)
    for gruppe, geht in ((flach, True), (schraeg, False)):
        wege = umsehen.Wege(welt.umsicht, scene, k, ziel, gruppe)
        offen = wege.moegliche(k, 1)
        assert offen
        _, n, g, *_ = offen[0]
        # etwas Schmales, 16 mm hinter der Hülle, von der Hand aus gesehen
        dahinter = np.array([*ort, scene.table_top_z + 0.03]) + g.rotation[:, 2] * (ziel.radius + 0.016)
        voll = karte.Karte(scene)
        voll.zustand[:] = karte.FREI
        voll.zustand[tuple(voll.zellen([dahinter])[0].T)] = karte.BELEGT
        wege.ohne = set(range(len(gruppe))) - {n}
        assert bool(wege.moegliche(voll, 1)) is geht


def test_environments_are_reproducible_and_leave_the_object_alone(welt):
    scene, ort = vor(welt, 0.85, tief=0.15)
    arten = set()
    for n in range(40):
        dinge = umgebung.wuerfeln(np.random.default_rng(n), scene, ort, DOSE[0])
        assert dinge == umgebung.wuerfeln(np.random.default_rng(n), scene, ort, DOSE[0])
        assert dinge == umgebung.vorhanden(umgebung.als_text(dinge))
        ring = np.array([[ort[0] + 0.05 * math.cos(w), ort[1] + 0.05 * math.sin(w), scene.table_top_z + 0.01]
                         for w in np.linspace(0, 6.2, 24)])
        for d in dinge:
            arten.add(d.name.split('_')[0])
            assert not umgebung.koerper(d).contains(ring).any()
    assert arten >= set(umgebung.DINGE) | {'rueckwand', 'haengeschrank', 'hochschrank'}
    assert umgebung.vorhanden('') == []


def test_a_cupboard_is_closed_all_around_and_open_in_front(welt):
    scene, ort = vor(welt, 0.85, tief=0.15)
    vorn, oben = scene.table_front_x, scene.table_top_z
    arten = set()
    for n in range(40):
        dinge = umgebung.fach(np.random.default_rng(n), scene, ort, DOSE[0])
        assert dinge == umgebung.fach(np.random.default_rng(n), scene, ort, DOSE[0]) == umgebung.vorhanden(umgebung.als_text(dinge))
        waende, drin = [umgebung.koerper(d) for d in dinge[:4]], [umgebung.koerper(d) for d in dinge[4:]]
        arten |= {b.name.split('_')[0] for b in drin}

        def zu(x, y, z):
            return any(b.contains([[vorn + x, y, oben + z]])[0] for b in waende)
        assert not zu(0.01, ort[1], 0.05) and not zu(0.15, ort[1] - 0.10, 0.05) and not zu(0.15, ort[1] + 0.10, 0.05)
        assert zu(0.01, ort[1], 0.45) and zu(0.01, ort[1] - 0.72, 0.05) and zu(0.01, ort[1] + 0.72, 0.05)
        assert any(zu(x, ort[1], 0.05) for x in np.arange(0.27, 0.42, 0.01)), 'hinten ist eine Wand'
        assert min(b.center[0] - b.size[0] / 2 for b in waende) == pytest.approx(vorn), 'die Fronten schließen mit der Kante ab'
        davor = np.array([[x, ort[1], oben + 0.05] for x in np.arange(vorn, ort[0], 0.01)])
        assert not any(b.contains(davor).any() for b in drin), 'nichts steht genau vor dem Gegenstand'
    assert arten == set(umgebung.IM_FACH)


def test_a_turned_environment_is_the_same_seen_from_elsewhere(welt):
    scene, ort = vor(welt, 0.80)
    dinge = umgebung.wuerfeln(np.random.default_rng(8), scene, ort, DOSE[0])
    neu = umgebung.gedreht(dinge, ort, 0.3)
    p = np.random.default_rng(2).uniform(-0.5, 0.5, (4000, 3)) + [*ort, scene.table_top_z + 0.2]
    dreh = np.array([[math.cos(0.3), -math.sin(0.3), 0], [math.sin(0.3), math.cos(0.3), 0], [0, 0, 1]])
    dort = (p - [*ort, 0]) @ dreh.T + [*ort, 0]
    drin = [umgebung.koerper(d).contains(p) for d in dinge]
    assert sum(d.any() for d in drin) >= 3
    assert all((a == umgebung.koerper(d).contains(dort)).all() for a, d in zip(drin, neu))
    zurueck = umgebung.gedreht(neu, ort, -0.3)
    assert np.allclose([umgebung.koerper(d).center for d in zurueck], [umgebung.koerper(d).center for d in dinge])
