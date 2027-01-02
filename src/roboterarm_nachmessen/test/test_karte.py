"""Die Karte der Umgebung: Frei ist nur, was die Kamera frei gesehen hat. Ohne ROS."""
import math
from dataclasses import replace

import numpy as np
import pytest

from roboterarm_nachmessen import kuenstlich, tiefe, umgebung
from roboterarm_planning import flaeche, karte, szene
from roboterarm_planning.erreichbar import LUFT
from roboterarm_planning.pruefung import check_path, clearances

KANTE, HOEHE = 0.40, 0.75
A, O = karte.KANTE, karte.OBEN      # Nummern der ersten Zelle hinter der Kante und der untersten über der Fläche
JOINTS = [f'arm_j{i}' for i in range(1, 7)]


@pytest.fixture(scope='module')
def world():
    return kuenstlich.World()


def tisch(world, drehung=0.0):
    return flaeche.Flaeche(KANTE, drehung, HOEHE).in_szene(world.scene, reserve=0.0)


def blick_auf(world, scene, dinge, ziel, abstand=0.40, ab=45, seite=180, bilder=4, **mehr):
    """Karte, Kameralage und Bild nach einem Blick. Hinten steht eine Wand, damit überall etwas zu messen ist."""
    k = mehr.pop('auf', None) or karte.Karte(scene)
    x, y, z = ziel
    lage = world.look_at([x, y, scene.table_top_z + z], abstand, ab, seite)
    koerper = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles if b.name in ('tisch', 'boden')]
    kamera, laut = replace(tiefe.averaged(world.camera, 4), max_range=mehr.pop('weit', 3.0)), mehr.pop('rauschen', True)
    wand = [tiefe.Box('wand', (KANTE + 1.2, 0.0, 0.3), (0.05, 6.0, 4.0))]
    bild = tiefe.render(kamera, lage, koerper + wand + dinge, rng=np.random.default_rng(1), noise=laut)
    bild = world.trim(bild, lage) if laut else bild
    k.sehen(world.camera, lage, bild, bilder)
    return k, lage, bild


def zustand(k, scene, x, y, z):
    """Zustand der Zelle x hinter der Kante, y neben der Schulter, z über der Fläche (Fläche ohne Drehung)."""
    nummer, drin = k.zellen([[KANTE + x, y, scene.table_top_z + z]])
    assert drin and len(nummer) == 1
    return int(k.zustand[tuple(nummer[0])])


def test_at_first_everything_is_blocked_but_where_the_robot_came_from(world):
    scene = tisch(world)
    k = karte.Karte(scene)
    oben = scene.table_top_z
    assert k.gesperrt()[:, :, O:].all() and k.gesperrt()[:A].all()
    assert k.contains([[KANTE + 0.05, 0.0, oben + 0.05], [KANTE + 0.9, 0.0, oben + 0.05], [KANTE + 0.1, 1.5, oben + 0.05],
                       [KANTE + 0.1, 0.0, oben + 0.7]]).all()          # auch neben, hinter und über der Karte
    # Vor der Kante können Türen, Schubladen und ihre Griffe stehen, auch neben und über der Karte und etwas unter der Fläche.
    assert k.contains([[KANTE - 0.05, 0.0, oben + 0.05], [KANTE - 0.085, 0.0, oben - 0.045], [KANTE - 0.05, 1.5, oben + 0.05],
                       [KANTE - 0.05, 0.0, oben + 0.7]]).all()
    assert not k.contains([[KANTE - 0.095, 0.0, oben + 0.05], [0.0, -0.4, oben - 0.2]]).any()      # von dort kam der Roboter
    # In der Platte und tief unter der Kante gilt nicht die Karte, sondern die Fläche mit ihrer Front (flaeche.FRONT).
    assert not k.contains([[KANTE + 0.05, 0.0, oben - 0.02], [KANTE - 0.05, 0.0, oben - 0.06]]).any()


def test_what_the_camera_saw_through_is_free(world):
    scene = tisch(world)
    k, _, _ = blick_auf(world, scene, [], (KANTE + 0.15, 0.0, 0.05), abstand=0.42)
    assert zustand(k, scene, 0.15, 0.0, 0.05) == karte.FREI
    assert zustand(k, scene, 0.15, 0.0, 0.01) == karte.UNBEKANNT, 'von so weit weg könnte dort etwas Flaches liegen'
    k, lage, _ = blick_auf(world, scene, [], (KANTE + 0.15, 0.0, 0.05), abstand=0.28)
    for z in (0.003, 0.01, 0.02, 0.05, 0.10):
        assert zustand(k, scene, 0.15, 0.0, z) == karte.FREI
    assert zustand(k, scene, 0.15, 0.0, 0.45) == karte.UNBEKANNT        # darüber sah sie nicht hin
    frei = k.mitten()[~k.gesperrt().ravel()]
    frei = frei[frei[:, 0] > KANTE]                                     # davor gilt vor_der_oeffnung, auch neben der Kamera
    hinein = (frei - lage[:3, 3]) @ lage[:3, 2]
    assert hinein.min() > 0                                             # nie hinter der Kamera


def test_an_object_and_its_shadow_stay_blocked(world):
    scene = tisch(world)
    x, y = KANTE + 0.12, 0.0
    vase = tiefe.Cylinder('vase', x, y, scene.table_top_z, 0.04, 0.20)
    k, _, _ = blick_auf(world, scene, [vase], (x, y, 0.08), ab=35)
    assert karte.BELEGT in [zustand(k, scene, x, 0.0, 0.10) for x in (0.075, 0.080, 0.085)]     # vorn getroffen, auf eine Zelle genau
    assert zustand(k, scene, 0.20, 0.0, 0.05) == karte.UNBEKANNT        # dahinter sieht niemand etwas
    assert zustand(k, scene, 0.05, 0.0, 0.05) == karte.FREI
    drin = umgebung.koerper(vase).contains(k.mitten(), -0.003)
    assert k.gesperrt().ravel()[drin].all()
    # ein zweiter Blick von der Seite klärt den Schatten
    k, _, _ = blick_auf(world, scene, [vase], (x + 0.05, y, 0.05), ab=40, seite=250, auf=k)
    assert zustand(k, scene, 0.20, 0.0, 0.05) == karte.FREI
    assert k.gesperrt().ravel()[drin].all()


def test_no_value_means_unknown_not_free(world):
    """Weiter als 1 m misst die Kamera nicht. Steht hinter einer Zelle nichts Messbares, bleibt sie gesperrt."""
    scene = tisch(world)
    ziel = KANTE + 0.10, 0.0, 0.30
    nah, _, bild = blick_auf(world, scene, [], ziel, ab=5, weit=1.0)
    fern, _, _ = blick_auf(world, scene, [], ziel, ab=5, weit=3.0)
    assert (bild == 0).mean() > 0.3
    assert zustand(nah, scene, 0.10, 0.0, 0.30) == karte.UNBEKANNT
    assert zustand(fern, scene, 0.10, 0.0, 0.30) == karte.FREI


def test_narrow_gaps_are_filled_with_the_nearest_neighbour_and_wide_ones_are_not():
    bild = np.full((60, 80), 0.50)
    bild[:, 40:] = 0.30
    bild[:, 38:42] = 0.0                                                # wie an der Kante eines Gegenstands
    bild[20:35, 5:20] = 0.0                                             # ein Loch, etwa eine Glasscheibe
    bild[46:54, 60:68] = 0.0                                            # 8 Bildpunkte: bei 0,30 m 7 mm, bei 0,20 m 5 mm
    nah = bild.copy()
    nah[:, 42:][nah[:, 42:] > 0] = 0.20
    voll = karte._luecken_fuellen(bild, 331.5)
    assert np.allclose(voll[10, 38:42], 0.30)
    assert np.all(voll[50, 60:68] == 0.0) and np.allclose(karte._luecken_fuellen(nah, 331.5)[50, 60:68], 0.20)
    assert np.all(voll[24:31, 9:16] == 0.0)
    assert np.array_equal(voll[bild > 0], bild[bild > 0])


def test_a_flat_board_seen_from_afar_is_not_taken_for_the_table_top(world):
    """Aus 0,7 m rauscht ein Bildpunkt um mehr, als ein Brett dick ist."""
    scene = tisch(world)
    brett = tiefe.Box('brett', (KANTE + 0.25, 0.0, scene.table_top_z + 0.01), (0.25, 0.30, 0.02), 0.2)
    k, _, _ = blick_auf(world, scene, [brett], (KANTE + 0.25, 0.0, 0.0), abstand=0.70, ab=35)
    drin = umgebung.koerper(brett).contains(k.mitten(), -0.002)
    assert drin.sum() > 3000 and k.gesperrt().ravel()[drin].all()


def test_a_wrong_height_does_not_turn_noise_into_things(world):
    """Der Roboter misst die Fläche auf wenige mm. Was die Handkamera selbst als Platte sieht, gilt für dieses Bild."""
    scene = tisch(world)
    gemessen = replace(scene, table_top_z=scene.table_top_z - 0.006)
    brett = tiefe.Box('brett', (KANTE + 0.10, 0.08, scene.table_top_z + 0.01), (0.06, 0.06, 0.02))
    eben = (np.array([0.0, 0.0, 1.0]), scene.table_top_z)
    falsch, richtig = [], []
    for ebene, aus in ((None, falsch), (eben, richtig)):
        k = karte.Karte(gemessen)
        lage = world.look_at([KANTE + 0.12, 0.0, scene.table_top_z], 0.30, 55, 180)
        koerper = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles if b.name in ('tisch', 'boden')]
        bild = world.trim(tiefe.render(tiefe.averaged(world.camera, 4), lage, koerper + [brett], rng=np.random.default_rng(1)), lage)
        k.sehen(world.camera, lage, bild, 4, ebene=ebene)
        belegt = k.mitten()[(k.zustand == karte.BELEGT).ravel()]
        belegt = belegt[belegt[:, 0] > KANTE]                   # davor ist es die Vorderseite der Platte
        am_brett = brett_abstand(belegt, brett) < 0.012
        aus += [int((~am_brett).sum()), int(am_brett.sum()), float(k.platte[A:A + 40, 80:160].mean())]
    assert falsch[0] > 50 and richtig[0] == 0, 'neben dem Brett liegt nichts'
    assert richtig[1] > 100, 'das Brett sieht er weiter'
    assert richtig[2] > falsch[2], 'und mehr von der Platte'


def brett_abstand(p, b):
    return np.linalg.norm(np.maximum(np.abs(p - b.center) - np.array(b.size) / 2, 0.0), axis=1)


def test_a_near_view_outweighs_hits_from_afar(world):
    """Das Rauschen aus der Ferne legt Treffer bis 1 cm vor eine Fläche. Aus der Nähe verschwinden sie wieder."""
    scene = tisch(world)
    x = KANTE + 0.153                                                   # 3 mm hinter einer Zellgrenze
    paket = tiefe.Box('paket', (x + 0.05, 0.0, scene.table_top_z + 0.06), (0.10, 0.20, 0.12))
    k, _, _ = blick_auf(world, scene, [paket], (x, 0.0, 0.06), abstand=0.65, ab=30, bilder=1)
    davor = replace(umgebung.koerper(paket), center=(x - 0.008, 0.0, scene.table_top_z + 0.07), size=(0.006, 0.12, 0.06))
    gleich_davor = davor.contains(k.mitten())
    fern = (k.zustand.ravel()[gleich_davor] == karte.BELEGT).sum()
    k, _, _ = blick_auf(world, scene, [paket], (x, 0.0, 0.06), abstand=0.25, ab=30, auf=k)
    nah = (k.zustand.ravel()[gleich_davor] == karte.BELEGT).sum()
    assert fern > 5 and nah <= fern / 4


def test_hits_from_afar_do_not_block_what_a_near_view_saw_through(world):
    """Umgekehrt genauso: Ging ein naher Blick dicht vor etwas Bekanntem hindurch, macht das Rauschen eines fernen dort nichts mehr zu.

    Steht weiter davor etwas Neues, zählt es auch aus der Ferne.
    """
    scene = tisch(world)
    x = KANTE + 0.153
    paket = tiefe.Box('paket', (x + 0.05, 0.0, scene.table_top_z + 0.06), (0.10, 0.20, 0.12))
    davor = replace(umgebung.koerper(paket), center=(x - 0.008, 0.0, scene.table_top_z + 0.07), size=(0.006, 0.12, 0.06))
    k, _, _ = blick_auf(world, scene, [paket], (x, 0.0, 0.06), abstand=0.25, ab=30)
    dort = davor.contains(k.mitten()) & (k.zustand.ravel() == karte.FREI)
    assert dort.sum() > 100
    k, _, _ = blick_auf(world, scene, [paket], (x, 0.0, 0.06), abstand=0.65, ab=30, bilder=1, auf=k)
    assert not (k.zustand.ravel()[dort] == karte.BELEGT).any()
    neu = tiefe.Box('neu', (x - 0.06, 0.0, scene.table_top_z + 0.06), (0.03, 0.03, 0.12))
    k, _, _ = blick_auf(world, scene, [paket, neu], (x, 0.0, 0.06), abstand=0.65, ab=30, bilder=1, auf=k)
    assert (k.zustand.ravel()[umgebung.koerper(neu).contains(k.mitten())] == karte.BELEGT).sum() > 20


def test_nothing_floats_but_what_is_attached_stays(world):
    scene = tisch(world)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    stehen, schweben = [], []

    def ungesehen(x, y, z, bleibt):
        teil = tuple(slice(*v) for v in (x, y, z))
        k.zustand[teil] = karte.UNBEKANNT
        (stehen if bleibt else schweben).append(teil)
    ungesehen((A + 20, A + 22), (50, 52), (O + 20, O + 22), False)
    ungesehen((A + 20, A + 22), (70, 72), (O, O + 12), True)            # steht auf der Fläche
    ungesehen((A + 30, A + 32), (50, 52), (O + 20, O + 22), True)       # hängt an etwas Belegtem
    k.zustand[A + 32:A + 35, 50:53, O + 20:O + 23] = karte.BELEGT
    ungesehen((A + 8, A + 22), (20, 34), (O + 20, O + 34), True)        # schwebt, ist aber zu groß, um es zu glauben
    ungesehen((0, 1), (30, 32), (O + 20, O + 22), False)                # vorn grenzt es an den Roboter, nicht an etwas
    ungesehen((A - 8, A - 6), (90, 92), (0, 4), True)                   # kommt von unten: ein Griff, eine Stuhllehne
    ungesehen((A - 1, A), (100, 102), (O - 6, O - 4), True)             # sitzt an der Vorderseite der Platte
    ungesehen((A - 8, A - 6), (110, 112), (O - 6, O - 4), False)
    k._inseln()
    sperre = k.gesperrt()
    assert all(sperre[teil].all() for teil in stehen) and not any(sperre[teil].any() for teil in schweben)


def test_a_crumb_of_hits_that_floats_is_noise(world):
    """Aus den wirklichen Bildern: Neben jedem zweiten Ding lagen Krümel aus 1 bis 9 Zellen in der Luft, und einer genügte, um jeden
    Griff zu versperren (31.12.2026)."""
    k = karte.Karte(tisch(world))
    k.zustand[:] = karte.FREI
    weg, bleibt = [], []

    def getroffen(x, y, z, aus):
        teil = tuple(slice(v, v + n) for v, n in (x, y, z))
        k.zustand[teil] = karte.BELEGT
        aus.append(teil)
    getroffen((A + 20, 1), (50, 1), (O + 20, 1), weg)
    getroffen((A + 20, 2), (60, 2), (O + 20, 3), weg)                   # 12 Zellen
    getroffen((A + 20, 2), (70, 2), (O + 20, 4), bleibt)                # 16 sind schon etwas
    getroffen((A + 20, 1), (80, 1), (O, 2), bleibt)                     # steht auf der Fläche
    getroffen((A + 20, 1), (90, 1), (O + 20, 1), bleibt)                # hängt an Ungesehenem, das unten aufsteht
    k.zustand[A + 21, 90, O:O + 20] = karte.UNBEKANNT
    k._inseln()
    sperre = k.gesperrt()
    assert all(sperre[teil].all() for teil in bleibt) and not any(sperre[teil].any() for teil in weg)


def nichts_sehen(world, k):
    """Ein Bild ohne einen einzigen Wert: Es ändert nichts, aber die Karte sieht sich danach wieder an, was sie hat."""
    k.sehen(world.camera, world.look_at([KANTE + 0.1, 0.0, 0.0], 0.3, 20, 180), np.zeros((world.camera.height, world.camera.width)), 4)


def test_a_crumb_beside_unseen_space_counts_as_unseen_itself(world):
    """Aus 65 cm legte das Rauschen vier Zellen hinter den Rand eines Bechers. Dort lagen sie danach in seinem Schatten, kein Blick konnte sie
    widerlegen, und für jeden Griff stand etwas im Weg (02.01.2027). Gesperrt bleiben sie, aber nur wie alles, was niemand gesehen hat."""
    k = karte.Karte(tisch(world))
    k.zustand[:] = karte.FREI
    k.zustand[A + 21:, 40:60, O:O + 30] = karte.UNBEKANNT               # der Schatten
    krume, wand = (slice(A + 20, A + 21), slice(50, 52), slice(O + 20, O + 22)), (slice(A + 20, A + 21), slice(30, 40), slice(O, O + 10))
    k.zustand[krume] = k.zustand[wand] = karte.BELEGT
    nichts_sehen(world, k)
    assert (k.zustand[krume] == karte.UNBEKANNT).all() and k.gesperrt()[krume].all()
    assert (k.zustand[wand] == karte.BELEGT).all(), 'was größer ist, bleibt ein Ding'
    # Kommt mit dem nächsten Bild daneben mehr dazu, zählt alles zusammen.
    k.zustand[A + 20, 52:57, O + 20:O + 22] = karte.BELEGT
    nichts_sehen(world, k)
    assert (k.zustand[A + 20, 50:57, O + 20:O + 22] == karte.BELEGT).all()


def test_up_to_a_smeared_rim_the_way_is_free_but_nothing_is_there(world):
    """Negativ heißt: Hier verwischt eine Kante (tiefe.trim). Als Ding zählt das nicht, aber bis dorthin war nichts im Weg."""
    scene = tisch(world)
    lage = world.look_at([KANTE + 0.15, 0.0, scene.table_top_z + 0.10], 0.30, 10, 180)
    wand = np.full((world.camera.height, world.camera.width), 0.40)
    zustaende = {}
    for name, bild in (('Wert', wand), ('Rand', -wand), ('nichts', 0.0 * wand)):
        k = karte.Karte(scene)
        k.sehen(world.camera, lage, bild, 4)
        zustaende[name] = [zustand(k, scene, x, 0.0, 0.10) for x in (0.10, 0.25)]
        assert (k.zustand[A:] == karte.BELEGT).any() == (name == 'Wert')
    assert zustaende['Wert'][0] == zustaende['Rand'][0] == karte.FREI
    assert zustaende['Rand'][1] == zustaende['nichts'][0] == zustaende['nichts'][1] == karte.UNBEKANNT


def test_beside_something_known_a_look_through_the_middle_of_a_cell_is_enough(world, monkeypatch):
    """Sein verwischter Rand ragt in jedes Bild dieser Zellen. Aus keiner Richtung wären sie je ganz frei zu sehen."""
    scene = tisch(world)
    vase = tiefe.Cylinder('vase', KANTE + 0.15, 0.0, scene.table_top_z, 0.04, 0.25)

    def frei_daneben():
        k, _, _ = blick_auf(world, scene, [vase], (KANTE + 0.15, 0.0, 0.12), abstand=0.25, ab=20)
        p, hoch = k.mitten(), scene.table_top_z + 0.12
        assert k.gesperrt().ravel()[umgebung.koerper(vase).contains(p, -0.004)].all()
        weg = np.hypot(p[:, 0] - vase.x, p[:, 1] - vase.y) - vase.radius
        ring = (np.abs(p[:, 2] - hoch) < 0.04) & (p[:, 0] < vase.x) & (weg > 0.008) & (weg < 0.012)
        assert ring.sum() > 200
        return (k.zustand.ravel()[ring] == karte.FREI).mean()
    mit = frei_daneben()
    sehen = karte.Karte._durchgesehen
    monkeypatch.setattr(karte.Karte, '_durchgesehen', lambda self, *a: (lambda frei, mitte, *rest: (frei, mitte & False, *rest))(*sehen(self, *a)))
    assert mit > 0.8 and frei_daneben() < 0.5
    monkeypatch.undo()
    # Steht daneben nichts Bekanntes, reicht die Mitte nicht: Dann weiß niemand, was am Rand der Zelle ist.
    k, leer = karte.Karte(scene), np.zeros((world.camera.height, world.camera.width))
    k.mitte[A + 20, 100, O + 20] = True
    k.sehen(world.camera, world.look_at([KANTE + 0.1, 0.0, scene.table_top_z + 0.1], 0.3, 20, 180), leer, 4)
    assert k.zustand[A + 20, 100, O + 20] == karte.UNBEKANNT


def test_the_layer_on_the_edge_follows_the_one_behind_it(world):
    """Die Kante stimmt nur auf 1 cm, und am Tisch vorbei sieht die Kamera auf den fernen Boden, also nichts."""
    k = karte.Karte(tisch(world))
    k.zustand[A + 1:, 40:80, O:O + 20] = karte.FREI
    k.zustand[A, 58:62, O + 4:O + 8] = karte.BELEGT
    k._inseln()
    vorn = k.zustand[A, :, O:]
    assert (vorn[40:80, 0:20] == karte.FREI).sum() == 40 * 20 - 16 and (vorn[58:62, 4:8] == karte.BELEGT).all()
    assert (vorn[:40] == karte.UNBEKANNT).all() and (vorn[:, 20:] == karte.UNBEKANNT).all()


def test_in_front_of_an_opening_there_is_no_door(world):
    """Der Streifen vor der Kante ist frei, wo gleich dahinter freier Raum zu sehen war. Sonst nur, wo jemand hinsah."""
    k = karte.Karte(tisch(world))
    k.zustand[A:, 40:80, O:O + 20] = karte.FREI
    k.zustand[A - 6, 60, O + 10] = karte.BELEGT                         # eine Stange quer vor dem Fach
    k.zustand[A - 3, 45, O] = karte.BELEGT                              # so niedrig ist es noch die Platte selbst
    k._inseln()
    davor = k.zustand[:A, :, O:]
    nah = np.zeros(davor.shape, bool)
    nah[A - 6 - 4:A - 6 + 5, 56:65, 6:15] = True                        # 2 cm rundherum kennt er vielleicht nur einen Teil
    hier = np.zeros(davor.shape, bool)
    hier[:, 40:80, :20] = True
    assert (davor[hier & ~nah] == karte.FREI).sum() == (hier & ~nah).sum() - 1
    assert (davor[nah] != karte.FREI).all() and (davor[~hier] == karte.UNBEKANNT).all()
    assert (k.zustand[:A, :, :O] == karte.UNBEKANNT).all()              # unter der Fläche sagt das Fach nichts


@pytest.mark.parametrize('vorstand', [0.03, 0.09])
def test_a_closed_door_and_its_handle_in_front_of_the_edge_stay_blocked(world, vorstand):
    """Unter dem Boden eine Schublade mit Griff, daneben eine geschlossene Tür: Beides steht vor der Kante."""
    scene = tisch(world)
    oben = scene.table_top_z
    lade = tiefe.Box('lade', (KANTE - 0.011, 0.0, oben - 0.16), (0.022, 0.80, 0.30))
    griff = tiefe.Box('griff', (KANTE - vorstand + 0.006, 0.0, oben - 0.03), (0.012, 0.16, 0.012))
    tuer = tiefe.Box('tuer', (KANTE - 0.011, 0.25, oben + 0.20), (0.022, 0.30, 0.44))
    dinge = [lade, griff, tuer]
    k, _, _ = blick_auf(world, scene, dinge, (KANTE + 0.05, 0.0, 0.0), abstand=0.45, ab=40)
    k, _, _ = blick_auf(world, scene, dinge, (KANTE - 0.04, 0.0, 0.0), abstand=0.30, ab=60, auf=k)
    for d in dinge:
        drin = umgebung.koerper(d).contains(k.mitten(), -0.002)
        assert drin.sum() > 20 and k.gesperrt().ravel()[drin].all(), d.name
        assert (k.zustand.ravel()[umgebung.koerper(d).contains(k.mitten(), 0.003)] == karte.BELEGT).sum() > 20, d.name
    assert zustand(k, scene, -0.05, 0.0, 0.02) == karte.FREI            # vor dem Fach ist nichts
    assert zustand(k, scene, -0.05, 0.25, 0.10) == karte.FREI           # und vor der Tür hat er hingesehen


def test_what_the_robot_leaves_out_the_arm_looks_at_itself():
    """Der L2 des HomeMy meldet nichts, was höchstens so weit vor der Kante steht. Beginnt die Karte erst dahinter, sieht dort niemand
    nach. Tiefer unter der Fläche gilt alles als belegt, dort zählt der Zentimeter Luft mit."""
    assert karte.VORN >= umgebung.AN_DER_KANTE
    assert flaeche.FRONT_VOR + LUFT >= umgebung.AN_DER_KANTE


def test_the_robot_itself_is_no_foreign_thing_in_front_of_the_edge(world):
    """Der Kasten des L2 ragt vor der Kante in die Karte hinein. Als fremdes Ding sperrte er um sich herum alles, und der Arm kam nicht durch."""
    scene = world.scene
    l2 = next(b for b in scene.obstacles if b.name == 'koerper_l2_gehaeuse')
    dort = np.array(l2.center) + [l2.size[0] / 2, 0.0, 0.0]
    assert karte.VORN - (scene.table_front_x - dort[0]) > 0.03                    # er ragt wirklich hinein
    lage, rng = world.look_at(dort, 0.35, 15, -75), np.random.default_rng(1)
    fest = [tiefe.Box(b.name, b.center, b.size, b.yaw) for b in scene.obstacles]
    fremd = tiefe.Box('fremd', tuple(dort + [0.02, -0.12, 0.0]), (0.03, 0.03, 0.06))

    def davor(*dinge, roboter=True):
        k = karte.Karte(scene)
        k.roboter = k.roboter if roboter else []
        k.sehen(world.camera, lage, world.trim(tiefe.render(tiefe.averaged(world.camera, 4), lage, fest + list(dinge), rng=rng), lage), 4)
        return k, (k.zustand[:A, :, O:] == karte.BELEGT).sum()
    assert davor(roboter=False)[1] > 30                                         # so war es
    k, belegt = davor()
    assert belegt == 0
    drin = l2.contains(k.mitten(), 0.005).reshape(k.form)
    assert drin.any() and not (k.zustand[drin] == karte.FREI).any()             # aber frei wird dadurch nichts
    assert davor(fremd)[1] > 20                                                 # und ein fremdes Ding daneben bleibt eines


def test_the_measured_object_is_taken_out_and_its_neighbour_is_not(world):
    scene = tisch(world)
    x, oben = KANTE + 0.12, scene.table_top_z
    dose, tasse = tiefe.Cylinder('dose', x, 0.0, oben, 0.0325, 0.115), tiefe.Cylinder('tasse', x, 0.0925, oben, 0.04, 0.09)
    k, _, _ = blick_auf(world, scene, [dose, tasse], (x, 0.03, 0.05), abstand=0.30, ab=50)
    ziel = szene.Cylinder('ziel', (x, 0.0, oben + 0.0585), 0.0345, 0.113)
    frei = k.ohne(ziel)
    assert k.gesperrt().ravel()[ziel.contains(k.mitten())].any()
    assert not frei.gesperrt().ravel()[ziel.contains(k.mitten())].any()
    drin = umgebung.koerper(tasse).contains(k.mitten(), -0.005)
    assert drin.sum() > 100 and frei.gesperrt().ravel()[drin].all()     # 2 cm daneben, bleibt gesperrt
    assert k.gesperrt().sum() > frei.gesperrt().sum()                   # die erste Karte ist unverändert


def test_a_crumb_in_the_shadow_of_the_object_belongs_to_it(world):
    """Was von seinem verrauschten Rand übrig bleibt, wenn er selbst aus der Karte kommt, ist kein Nachbar. Ein größeres Stück schon."""
    scene = tisch(world)
    x, oben = KANTE + 0.15, scene.table_top_z
    ziel = szene.Cylinder('ziel', (x, 0.0, oben + 0.05), 0.033, 0.095)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    mitten = k.mitten().reshape(*k.form, 3)
    k.zustand[ziel.contains(k.mitten()).reshape(k.form)] = karte.BELEGT
    weg = np.linalg.norm(mitten[..., :2] - [x, 0.0], axis=-1) - 0.033
    dahinter, hoch = (mitten[..., 0] > x + 0.02) & (weg > 0.013) & (weg < 0.020), mitten[..., 2] - oben
    krume = dahinter & (np.abs(mitten[..., 1] - 0.02) < 0.004) & (np.abs(hoch - 0.08) < 0.006)
    ding = dahinter & (np.abs(mitten[..., 1] + 0.02) < 0.012) & (hoch > 0.0) & (hoch < 0.06)
    assert 0 < krume.sum() <= karte.KRUEMEL < ding.sum()
    k.zustand[krume | ding] = karte.BELEGT
    neu = k.ohne(ziel)
    assert (neu.zustand[krume] == karte.FREI).all() and (neu.zustand[ding] == karte.BELEGT).all()


def test_distance_and_thicker_map_agree(world):
    scene = tisch(world, math.radians(7))
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    rng = np.random.default_rng(4)
    for i in rng.integers((0, 0, O), k.form, (12, 3)):
        k.zustand[tuple(i)] = karte.BELEGT
    k._weg = None
    punkte = k.mitten()[rng.permutation(np.flatnonzero(k._zustaendig(k.lokal(k.mitten()))))[:400]]
    gesperrt = k.mitten()[k.gesperrt().ravel()]
    genau = np.linalg.norm(punkte[:, None] - gesperrt[None], axis=2).min(axis=1)
    wirklich = k.distance(punkte)
    assert np.allclose(wirklich[genau > 1e-6], np.maximum(genau - karte.ZELLE / 2, 1e-6)[genau > 1e-6], atol=1e-5)
    dick, platte = k.dicker(0.02), np.zeros(k.form, bool)
    platte[A:, :, :O] = True                                            # darin ist die Karte nie zuständig
    assert np.array_equal(dick.gesperrt(), (k._entfernung() <= 0.02) & ~platte)
    assert szene.grown(k, 0.02).name == 'luft_karte' and k.name == 'karte'


def test_looking_up_many_points_agrees_with_the_independent_check(world):
    """sperre ist schnell und fürs Suchen. Sie sagt überall gesperrt, wo die Prüfung vor der Fahrt es sagt, und kaum irgendwo sonst."""
    rng, k = np.random.default_rng(0), karte.Karte(tisch(world, 0.05))
    k.zustand[:] = np.where(rng.random(k.form) < 0.03, karte.BELEGT, karte.FREI)
    k.zustand[A:, :, :O] = karte.FREI
    p = rng.uniform((-0.3, -1.0, -1.1), (1.2, 1.0, 0.8), (200000, 3))
    zu = k.distance(p) < karte.ZELLE / 2 + 1e-9
    schnell, ueber_eck = k.sperre()(p), k.sperre(ueber_eck=True)(p)
    assert not (zu & ~schnell).any() and (schnell & ~zu).mean() < 0.02 and not (schnell & ~ueber_eck).any()


def test_what_is_still_to_be_seen_around_a_point(world):
    k = karte.Karte(tisch(world))
    ort = k.ort(np.array([[A + 20, 100, O + 10]]))
    um = k.ungesehen_um(k.stellen(ort))
    assert um.sum() == 27 and um[A + 19:A + 22, 99:102, O + 9:O + 12].all()
    k.zustand[A + 20] = karte.FREI
    assert k.ungesehen_um(k.stellen(ort)).sum() == 18
    assert not k.ungesehen_um(k.stellen(ort - [KANTE, 0.0, 0.0])).any(), 'vor der Karte ist nichts mehr zu sehen'


def test_the_thicker_map_reaches_out_in_front(world):
    """Vorn ist die Karte zu Ende, das Gesperrte darin aber nicht dünner. Ohne das fuhr MoveIt bis dicht an sie heran."""
    scene = tisch(world)
    k = karte.Karte(scene)
    k.zustand[:] = karte.FREI
    k.zustand[0:3, 100, O + 20] = karte.BELEGT
    k.zustand[6:9, 150, O + 20] = karte.BELEGT                          # weiter hinten: Davor ist genug Platz in der Karte
    k._quader = None
    y, y2 = (k.ort([[0, n, 0]])[0][1] for n in (100, 150))
    z, vorn = scene.table_top_z + 0.1025, KANTE - karte.VORN

    def davor(m, quer, weit):
        return any(b.contains([[vorn - weit, quer, z]])[0] for b in m.quader())
    assert not davor(k, y, 0.001) and davor(k.dicker(0.010), y, 0.009) and not davor(k.dicker(0.010), y, 0.011)
    assert not davor(k.dicker(0.010), y2, 0.001)
    drueber = scene.table_top_z + karte.HOCH + 0.05                     # auch die Sperre rund um die Karte
    assert [any(b.contains([[vorn - 0.009, y, drueber]])[0] for b in m.quader()) for m in (k, k.dicker(0.010))] == [False, True]


@pytest.mark.parametrize('grad', [0, 6])
def test_boxes_cover_every_blocked_cell_and_no_free_one(world, grad):
    scene = tisch(world, math.radians(grad))
    dinge = [tiefe.Cylinder('vase', KANTE + 0.15, -0.05, scene.table_top_z, 0.04, 0.22)]
    k, _, _ = blick_auf(world, scene, dinge, (KANTE + 0.12, 0.0, 0.05))
    quader = k.quader()
    voll = np.zeros(k.form, int)
    for b in quader[:-4]:                                               # die letzten vier sind die Sperre rundherum
        mitte, halb = k.lokal(b.center)[0], np.array(b.size) / 2
        assert b.yaw == pytest.approx(math.radians(grad))
        von, bis = (np.round((mitte + s * halb - k.ecke) / karte.ZELLE, 6) for s in (-1, 1))
        assert np.array_equal(von, np.round(von)) and np.array_equal(bis, np.round(bis))
        voll[tuple(slice(int(a), int(b)) for a, b in zip(von, bis))] += 1
    assert np.array_equal(voll > 0, k.gesperrt()) and voll.max() == 1   # jede Zelle genau einmal
    aussen = [[0.8, 0.0, 0.1], [0.2, -1.0, 0.1], [-0.05, 1.0, 0.1], [-0.05, 0.0, 0.7]]
    c, s = math.cos(k.yaw), math.sin(k.yaw)
    assert all(any(b.contains([[KANTE + c * x - s * y, s * x + c * y, scene.table_top_z + z]])[0] for b in quader) for x, y, z in aussen)


def test_the_map_works_as_a_body_of_the_scene(world):
    """check_path und clearances behandeln sie wie jeden Körper: gesperrt heißt Kollision."""
    scene = tisch(world)
    k = karte.Karte(scene)
    ruhe, drueber = [0.0] * 6, [math.radians(v) for v in (0, 60, 0, 0, 90, 0)]
    nur = replace(scene, obstacles=(k,))
    fuss = {('arm_base_link', 'karte')}
    assert check_path(world.geometry, nur, JOINTS, [ruhe], skip=fuss) is None
    hit = check_path(world.geometry, nur, JOINTS, [ruhe, drueber], skip=fuss)
    assert hit is not None and hit[2] == 'karte'
    assert min(clearances(world.geometry, nur, JOINTS, drueber, 0.05, skip=fuss).values()) == 0.0
    k.zustand[:] = karte.FREI
    k._weg = None
    assert check_path(world.geometry, nur, JOINTS, [drueber], skip=fuss) is None or \
        world.arm.grasp_point(np.array(drueber))[0, 3] > KANTE + karte.TIEF


@pytest.mark.parametrize('grad', [0.0, 8.0])
def test_the_map_stays_at_the_surface_when_the_robot_drives_back(world, grad):
    """Der Roboter fährt zurück: Alles rückt im Rahmen des Arms gleich weit weg, und der Rest ist weiter gesperrt."""
    scene = tisch(world, math.radians(grad))
    k = karte.Karte(scene)
    k.zustand[10:A + 40, 60:140, :50] = karte.FREI
    k.mitten(), k.quader(), k.distance([[0.5, 0.0, 0.0]])              # was sie sich gemerkt hat, darf nicht mitkommen
    weg = np.array([0.31, 0.0, 0.0])
    neu = k.verschoben(weg[0])
    punkte = np.random.default_rng(4).uniform([0.2, -0.7, scene.table_top_z - 0.05], [1.0, 0.5, scene.table_top_z + 0.4], (4000, 3))
    assert np.allclose(neu.distance(punkte + weg), k.distance(punkte)) and np.ptp(k.distance(punkte)) > 0.05
    assert np.allclose(neu.mitten(), k.mitten() + weg)
    for alt, versetzt in zip(k.quader(), neu.quader()):
        assert np.allclose(np.array(versetzt.center), alt.center + weg) and versetzt.size == alt.size and versetzt.yaw == alt.yaw
    neu.zustand[:] = karte.FREI
    assert (k.zustand == karte.UNBEKANNT).any()                         # die alte bleibt, wie sie war


def test_cells_of_a_volume(world):
    scene = tisch(world)
    k, oben = karte.Karte(scene), scene.table_top_z
    nummern, drin = k.zellen([[KANTE + 0.05, 0.0, oben + 0.05], [KANTE - 0.0875, 0.0, oben - 0.0475], [KANTE - 0.2, 0.0, oben],
                              [KANTE + 0.05, 0.0, oben - 0.1], [KANTE - 0.05, 0.0, oben - 0.06]])
    assert drin and len(nummern) == 2 and tuple(nummern[1][[0, 2]]) == (0, 0)       # die drei anderen gehen die Karte nichts an
    assert not k.zellen([[KANTE + 0.05, 0.0, oben + 0.8]])[1]           # über der Karte ist nichts mehr bekannt
    assert not k.zellen([[KANTE - 0.05, 0.9, oben + 0.1]])[1]           # und neben ihr auch nicht
    alle = np.stack(np.meshgrid(*[np.arange(-5, 6)] * 3), axis=-1).reshape(-1, 3)
    luecke = np.linalg.norm(np.maximum(np.abs(alle) - 1, 0) * karte.ZELLE, axis=1)      # zwischen den Zellen, nicht den Mitten
    for luft, anzahl in ((0.005, 27), (0.010, None)):                   # bei 5 mm genau die 26 Nachbarn, auch die über Eck
        weg = np.argwhere(k.raum(nummern[:1], luft)) - nummern[0]
        soll = alle[luecke < luft - 1e-9]
        assert {tuple(w) for w in weg} == {tuple(s) for s in soll} and len(weg) == (anzahl or len(soll))
    ohne_ecken = np.argwhere(k.raum(nummern[:1], 0.005, ueber_eck=False)) - nummern[0]
    assert {tuple(w) for w in ohne_ecken} == {tuple(a) for a in alle if np.abs(a).max() <= 1 and np.abs(a).sum() < 3}
    assert (np.argwhere(k.raum(nummern[:1], 0.0)) == nummern[0]).all()


@pytest.mark.parametrize('tief, zu_ende', [(0.60, True), (1.40, False)])
def test_the_map_learns_where_the_table_ends(tief, zu_ende):
    """Der Arm kennt nur die Kante. Wo ein Blick auf die Platte treffen müsste und nichts kommt, ist sie zu Ende."""
    welt = kuenstlich.World()
    scene = flaeche.Flaeche(0.28, 0.0, 0.75).in_szene(welt.scene, reserve=0.0)
    platte = next(b for b in scene.obstacles if b.name == 'tisch')
    vorn = platte.center[0] - platte.size[0] / 2
    wahr = [tiefe.Box('tisch', (vorn + tief / 2, *platte.center[1:]), (tief, *platte.size[1:]), 0.0),
            tiefe.Box('boden', (0.0, 0.0, scene.table_top_z - 0.80), (6.0, 6.0, 0.10), 0.0)]
    k = karte.Karte(scene)
    assert not k.ohne_grund().any()
    lage = np.eye(4)
    ab = math.radians(48)
    lage[:3, :3] = np.column_stack([[0, -1, 0], [-math.sin(ab), 0, -math.cos(ab)], [math.cos(ab), 0, -math.sin(ab)]])
    lage[:3, 3] = vorn - 0.10, -0.05, scene.table_top_z + 0.38
    k.sehen(welt.camera, lage, welt.trim(tiefe.render(welt.camera, lage, wahr, rng=np.random.default_rng(1)), lage), 3)

    def da(x):
        feld, drin = k.grundfeld([[vorn + x, -0.05, scene.table_top_z]])
        assert drin.all()
        return bool(k.ohne_grund()[tuple(feld[0])])
    assert not da(0.30) and not da(0.55), 'dort liegt die Platte'
    assert da(0.68) is zu_ende and da(1.20) is zu_ende, 'was dahinter kommt, hat er noch nicht gesehen, aber es ist auch keine'
