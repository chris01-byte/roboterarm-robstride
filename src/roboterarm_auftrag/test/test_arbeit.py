"""Was der Arm annimmt, ablehnt und nach einem Fehler tut (arbeit.py). Ohne MoveIt, Kamera und Greifer, braucht ROS."""
import json
import math
import time
from types import SimpleNamespace

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from roboterarm_auftrag import arbeit, ausgang  # noqa: E402
from roboterarm_auftrag.arbeit import (AM_DING, AM_TISCH, HAELT, IN_FAHRHALTUNG, IN_RUHE, UNTERWEGS, Arbeit, Ende,  # noqa: E402
                                       Gehalten)
from roboterarm_interfaces.action import Abstellen, Haltung, Holen  # noqa: E402
from roboterarm_interfaces.msg import Ergebnis  # noqa: E402
from roboterarm_planning import aufrecht, flaeche, griffablauf, griffmeldung, szene  # noqa: E402
from roboterarm_planning.planer import Abgebrochen  # noqa: E402
from std_msgs.msg import String  # noqa: E402

BEREIT = {'verbunden': True, 'freigegeben': True, 'referenziert': True, 'haelt': False, 'verloren': False}


class Planer:
    """Merkt sich, was er sollte. Fährt nichts."""

    def __init__(self):
        self.abbruch, self.getan, self.soll = None, [], [0.0] * 6

    def reference(self):
        return self.soll

    def start(self, q):
        return list(q)

    def check_abbruch(self):
        if self.abbruch is not None and self.abbruch():
            raise Abgebrochen('zurückgenommen')

    def __getattr__(self, name):
        return lambda *a, **k: self.getan.append((name, *a)) or SimpleNamespace(ok=True, positions=[[0.0] * 6], end=[0.0] * 6)


class Looker:
    def __init__(self, node):
        from roboterarm_nachmessen import kuenstlich
        self.node, self.planer, self.world, self.joints, self.moveit_map, self.huelle = node, Planer(), kuenstlich.World(), np.zeros(6), None, None
        self.fahrten, self.antworten, self.suche, self.eng = [], [], None, None

    def _faehrt(self, name, ziel=None):
        self.planer.check_abbruch()
        geht = self.antworten.pop(0) if self.antworten else True
        self.fahrten.append(name)
        if geht and ziel is not None:
            self.joints = np.array(ziel, float)
        return geht, 'Text'

    def drive(self, q, **_):
        return self._faehrt('frei', q)

    def aufrecht(self, q, *_, **__):
        return self._faehrt('aufrecht', q)

    def run(self, bahn, **_):
        return self._faehrt('gerade')

    def heim(self, traegt=(), luft=0.0, steht=None):
        return self._faehrt('heim', self.suche)

    def eng_hier(self, traegt, abstand=0.01):
        return self.eng if self.eng is None or self.eng[2] < abstand else None

    def tragen(self, scene, traegt, luft, ding):
        return self._faehrt('tragen', aufrecht.fahrhaltung(ding.neigung))

    def tragen_am_tisch(self, traegt, luft, ding):
        return self._faehrt('am tisch', griffablauf.TRAGEN_AM_TISCH)

    def nachstellen(self, q, winkel=None):
        return True, ''

    def spin(self, _):
        self.planer.check_abbruch()
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def stand(self):
        return SimpleNamespace(winkel=tuple(self.joints), momente=(0.0,) * 6)

    def use(self, scene, moveit_map=None):
        self.world.scene, self.moveit_map = scene, moveit_map

    def frei_hier(self, **_):
        return True


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def a(monkeypatch):
    """Ein Arm, der hängt, freigegeben ist und nichts hält, 28 cm vor einem Tisch."""
    node = rclpy.create_node('pruefung')
    monkeypatch.setattr(arbeit, 'GEDULD_S', 0.0)
    arm = Arbeit(Looker(node))
    arm.waechter = {'zustand': 'geregelt'}
    arm.greifer.status, arm.greifer.gehoert = dict(BEREIT), time.monotonic() + 1000
    arm.vor = 0.28
    arm.leser = SimpleNamespace(messen=lambda warten, platz=True: flaeche.Flaeche(arm.vor, 0.0, 0.75))
    yield arm
    node.destroy_node()


def dose(name='Dose', neigung=0.0):
    koerper = szene.Cylinder('ziel', (0.4, 0.0, -0.25), 0.0325, 0.115)
    return Gehalten(name, 'dose', koerper, aufrecht.Ding.aus(koerper, 0.06, neigung), np.zeros((1, 3)), 0.065, (0.0,) * 6)


def holen(form='dose', rahmen='base_footprint', z=0.75):
    ziel = Holen.Goal(gegenstand='Dose', form=form)
    ziel.ort.header.frame_id = rahmen
    ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z = 0.38, -0.31, z
    return ziel


@pytest.mark.parametrize('waechter, greifer, grund, im_text', [
    ({'zustand': 'aus'}, {}, ausgang.NICHT_FREIGEGEBEN, 'freigeben'),
    ({'zustand': 'haelt', 'grund': 'J4 antwortet nicht'}, {}, ausgang.STOERUNG, 'J4 antwortet nicht'),
    ({'zustand': 'geregelt'}, {'freigegeben': False}, ausgang.NICHT_FREIGEGEBEN, 'Greifer'),
    ({'zustand': 'geregelt'}, {'verbunden': False}, ausgang.STOERUNG, 'USB')])
def test_without_a_person_nothing_moves(a, waechter, greifer, grund, im_text):
    a.waechter = waechter
    a.greifer.status.update(greifer)
    for art, ziel in (('holen', holen()), ('abstellen', Abstellen.Goal()), ('haltung', Haltung.Goal())):
        e = a.ausfuehren(art, ziel)
        assert (e.grund, e.weiter) == (grund, ausgang.PERSON) and im_text in e.text
    assert a.looker.fahrten == []


def test_without_a_trajectory_controller_it_is_not_released(a):
    a.planer.soll = None
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.NICHT_FREIGEGEBEN


@pytest.mark.parametrize('ziel, grund', [(holen(form='kugel'), ausgang.UNGUELTIG), (holen(rahmen=''), ausgang.UNGUELTIG),
                                         (holen(rahmen='gibt_es_nicht'), ausgang.UNGUELTIG), (holen(z=0.90), ausgang.KEINE_FLAECHE)])
def test_an_order_it_cannot_understand(a, ziel, grund):
    a.nachsehen()
    e = a.ausfuehren('holen', ziel)
    assert e.grund == grund and e.fahren == ausgang.UEBERALL and a.looker.fahrten == []


def test_a_place_in_another_frame_is_converted(a):
    from tf2_ros import StaticTransformBroadcaster
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = 'base_footprint', 'odom'
    t.transform.translation.x, t.transform.rotation.z, t.transform.rotation.w = 1.0, math.sin(math.pi / 4), math.cos(math.pi / 4)
    sender = StaticTransformBroadcaster(a.node)
    sender.sendTransform(t)
    np.testing.assert_allclose(a.im_roboter(holen(rahmen='odom').ort), (1.31, 0.38, 0.75), atol=1e-6)
    np.testing.assert_allclose(a.im_roboter(holen().ort), (0.38, -0.31, 0.75), atol=1e-6)


def test_what_it_holds_decides_what_it_accepts(a):
    assert a.ausfuehren('abstellen', Abstellen.Goal()).grund == ausgang.HAND_LEER
    a.gehalten, a.wo = dose(), IN_FAHRHALTUNG
    a.looker.joints = aufrecht.fahrhaltung()
    e = a.ausfuehren('holen', holen())
    assert (e.grund, e.fahren, e.in_der_hand) == (ausgang.HAND_VOLL, ausgang.UEBERALL, True)
    assert a.looker.fahrten == []


@pytest.mark.parametrize('grund, kommt_zurueck', [(griffmeldung.ZUGESTELLT, True), (griffmeldung.NICHT_GEFUNDEN, True), (griffmeldung.LEER, True),
                                                  (ausgang.STOERUNG, False), (griffmeldung.VERLOREN, False)])
def test_after_a_failure_with_an_empty_hand_it_goes_home_by_itself(a, monkeypatch, grund, kommt_zurueck):
    def scheitert(ziel):
        a.kennt_umgebung, a.wo, a.looker.joints = True, UNTERWEGS, np.full(6, 0.5)
        raise Ende(grund, ort=(0.40, -0.30, 0.75))
    monkeypatch.setattr(a, 'holen', scheitert)
    e = a.ausfuehren('holen', holen())
    assert e.grund == grund and (e.fahren == ausgang.UEBERALL) == kommt_zurueck and (a.looker.fahrten == ['frei']) == kommt_zurueck
    if grund in griffmeldung.ERGEBNISSE:
        assert a.melder._letzte is not None and json.loads(a.melder._letzte.data)['ort']['x'] == 0.4


def test_with_the_fingers_around_the_object_it_first_goes_straight_back(a):
    a.kennt_umgebung, a.wo, a.looker.joints = True, AM_DING, np.full(6, 0.5)
    a._griff = SimpleNamespace(pre=(0.3, 0.0, -0.2), quaternion=(0, 0, 0, 1))
    a._ziel = szene.Cylinder('ziel', (0.4, 0.0, -0.25), 0.03, 0.1)
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert e.grund == ausgang.EINGENOMMEN and a.looker.fahrten == ['gerade', 'frei'] and a.wo == IN_RUHE


def test_after_a_restart_it_does_not_move_through_unknown_surroundings(a):
    a.looker.joints = np.full(6, 0.5)
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.fahren) == (ausgang.STOERUNG, ausgang.STEHEN) and 'absenken' in e.text and a.looker.fahrten == []
    a.greifer.status['haelt'] = True                            # was er hält, weiß er dann auch nicht
    a.wo, a.looker.joints = IN_RUHE, np.zeros(6)
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.HAND_VOLL


def test_it_searches_for_the_way_home_more_than_once(a):
    a.kennt_umgebung, a.wo, a.looker.joints, a.looker.antworten = True, UNTERWEGS, np.full(6, 0.5), [False, False, True]
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN
    a.wo, a.looker.joints, a.looker.antworten = UNTERWEGS, np.full(6, 0.5), [False] * 9
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.fahren) == (ausgang.KEIN_WEG, ausgang.STEHEN)


def test_at_the_table_it_only_gets_ready_for_driving_straight_back(a):
    a.gehalten, a.wo, a.looker.joints = dose(), HAELT, np.full(6, 0.5)
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.weiter, e.fahren, e.in_der_hand) == (ausgang.ZU_NAH, ausgang.ANDERS_STEHEN, ausgang.ZURUECK, True)
    assert a.wo == AM_TISCH and a.looker.fahrten == ['am tisch']
    e = a.ausfuehren('haltung', Haltung.Goal())                 # noch einmal am selben Ort: Er bleibt so
    assert (e.grund, e.fahren) == (ausgang.ZU_NAH, ausgang.ZURUECK) and a.looker.fahrten == ['am tisch']
    a.vor = 0.68
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.fahren, e.in_der_hand) == (ausgang.EINGENOMMEN, ausgang.UEBERALL, True) and a.wo == IN_FAHRHALTUNG
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN and a.looker.fahrten == ['am tisch', 'tragen']


def test_called_off_it_keeps_what_it_has_and_moveit_hears_the_truth_next_time(a, monkeypatch):
    a.gehalten, a.wo, a.looker.joints, a.vor = dose(), AM_TISCH, np.array(griffablauf.TRAGEN_AM_TISCH), 0.68
    e = a.ausfuehren('haltung', Haltung.Goal(), lambda: True)
    assert (e.grund, e.in_der_hand, e.weiter) == (griffmeldung.ABGEBROCHEN, True, ausgang.NOCHMAL) and a.gehalten is not None
    assert a.planer.abbruch is None and a.looker.fahrten == []
    a.planer.getan.clear()
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN
    assert [g[0] for g in a.planer.getan[:3]] == ['remove', 'allow', 'attach']


def test_if_the_object_slips_out_the_arm_stops_and_a_person_has_to_look(a):
    a.gehalten, a.wo, a.looker.joints, a.vor = dose(), AM_TISCH, np.array(griffablauf.TRAGEN_AM_TISCH), 0.68

    def rutscht(*_, **__):
        a.greifer.status.update(haelt=False, verloren=True)
        a.planer.check_abbruch()
    a.looker.tragen = rutscht
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.weiter, e.fahren, e.in_der_hand) == (griffmeldung.VERLOREN, ausgang.PERSON, ausgang.STEHEN, False)
    assert a.gehalten is None and ('remove', ['ziel']) in a.planer.getan
    # Der alte Verlust bricht den nächsten Auftrag nicht wieder ab.
    a.kennt_umgebung = True
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN


@pytest.mark.parametrize('fehler', [RuntimeError('Planungsszene nicht übernommen'), NameError('ein Tippfehler')])
def test_a_program_that_fails_still_knows_what_it_holds(a, monkeypatch, fehler):
    def kaputt(ziel):
        raise fehler
    monkeypatch.setattr(a, 'haltung', kaputt)
    a.gehalten, a.wo = dose(), HAELT
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.weiter, e.in_der_hand) == (ausgang.STOERUNG, ausgang.PERSON, True) and str(fehler) in e.text
    monkeypatch.undo()
    assert a.ausfuehren('holen', holen()).grund in (ausgang.HAND_VOLL, ausgang.NICHT_FREIGEGEBEN) and a.gehalten is not None


def test_the_program_ends_even_with_an_order_running():
    """Sonst bliebe es nach einem Fehler hängen, und niemand startete es neu."""
    from rclpy.action import ActionClient
    from roboterarm_auftrag.annahme import Annahme
    annahme, node = Annahme(lambda: (0, False, ''), 'annahme_zu'), rclpy.create_node('kunde')
    kunde = ActionClient(node, Haltung, 'arm/haltung')
    assert kunde.wait_for_server(timeout_sec=5.0)
    kunde.send_goal_async(Haltung.Goal())
    ende = time.time() + 5.0
    while annahme.laeuft is None and time.time() < ende:
        rclpy.spin_once(node, timeout_sec=0.05)
    anfang = time.time()
    annahme.schliessen()
    assert annahme.laeuft is not None and time.time() - anfang < 4.0
    node.destroy_node()


@pytest.fixture
def am_ziel(a):
    """Mit einer Dose in der Fahrhaltung, 42 cm vor der Fläche. Bei der Suche nach einem Platz fährt er in blick."""
    a.gehalten, a.wo, a.looker.joints, a.vor, a.blick = dose(), IN_FAHRHALTUNG, aufrecht.fahrhaltung(), 0.42, np.full(6, 0.5)
    a.platz = SimpleNamespace(stelle=None, erreichbar=True, grund='voll')

    def suchen(*_):
        a.looker.suche, a.looker.joints = aufrecht.fahrhaltung(), a.blick
        a.planer.check_abbruch()
        return a.platz
    a.looker.platz_suchen = suchen
    return a


def test_without_a_place_it_takes_the_object_back(am_ziel):
    e = am_ziel.ausfuehren('abstellen', Abstellen.Goal())
    assert (e.grund, e.weiter, e.fahren, e.in_der_hand) == (ausgang.KEIN_PLATZ, ausgang.ANDERS_STEHEN, ausgang.UEBERALL, True)
    assert 'noch im Greifer' in e.text and am_ziel.looker.fahrten == ['heim'] and am_ziel.looker.suche is None


def test_a_place_out_of_reach_is_the_place_and_not_the_object(am_ziel):
    am_ziel.platz.erreichbar = False
    ziel = Abstellen.Goal()
    ziel.ort.header.frame_id = 'base_footprint'
    ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z = 0.80, -0.30, 0.75
    e = am_ziel.ausfuehren('abstellen', ziel)
    assert (e.grund, e.weiter, e.ort) == (griffmeldung.NICHT_ERREICHBAR, ausgang.ANDERS_STEHEN, (0.80, -0.30, 0.75))
    assert e.text.startswith('Die Stelle') and '„Dose“ ist noch im Greifer' in e.text


def test_if_the_way_it_came_is_gone_it_searches_another(am_ziel):
    am_ziel.looker.antworten = [False, True]
    e = am_ziel.ausfuehren('abstellen', Abstellen.Goal())
    assert (e.grund, e.fahren) == (ausgang.KEIN_PLATZ, ausgang.UEBERALL) and am_ziel.looker.fahrten == ['heim', 'aufrecht']
    am_ziel.looker.antworten = [False, False]                   # auch der nicht: Dann ist der Arm im Weg, und der Roboter bleibt stehen
    e = am_ziel.ausfuehren('abstellen', Abstellen.Goal())
    assert (e.grund, e.fahren, e.in_der_hand) == (ausgang.KEIN_PLATZ, ausgang.STEHEN, True)


def test_too_near_to_put_it_down_it_does_not_even_begin(am_ziel):
    am_ziel.looker.eng = 'arm_link6', 'front', 0.004
    e = am_ziel.ausfuehren('abstellen', Abstellen.Goal())
    assert (e.grund, e.weiter, e.fahren, e.in_der_hand) == (ausgang.ZU_NAH, ausgang.ANDERS_STEHEN, ausgang.UEBERALL, True)
    assert 'zurück' in e.text and am_ziel.looker.fahrten == [] and am_ziel.looker.suche is None


def test_called_off_while_it_looks_around_it_comes_back_the_way_it_came(am_ziel):
    e = am_ziel.ausfuehren('abstellen', Abstellen.Goal(), lambda: am_ziel.looker.suche is not None)
    assert (e.grund, e.fahren, e.in_der_hand) == (griffmeldung.ABGEBROCHEN, ausgang.STEHEN, True) and 'noch im Greifer' in e.text
    am_ziel._steht_noch = lambda scene: True
    e = am_ziel.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.fahren, e.in_der_hand) == (ausgang.EINGENOMMEN, ausgang.UEBERALL, True) and am_ziel.looker.fahrten == ['heim']


@pytest.mark.parametrize('art, ziel', [('haltung', Haltung.Goal()), ('abstellen', Abstellen.Goal())])
def test_called_off_just_above_the_surface_it_first_lifts_it_straight_up(am_ziel, art, ziel):
    """Aus der Berührung heraus findet keine Wegsuche einen Weg."""
    am_ziel.wo, am_ziel.looker.joints, am_ziel.looker.suche, am_ziel._steht_noch = HAELT, am_ziel.blick, aufrecht.fahrhaltung(), lambda scene: True
    am_ziel.looker.eng = 'ziel_gehalten', 'tisch', 0.001
    gerade = am_ziel.looker.run

    def run(bahn, **pruefen):
        assert pruefen['skip'] == {('ziel_gehalten', 'tisch')}
        am_ziel.looker.eng = None
        return gerade(bahn)
    am_ziel.looker.run = run
    e = am_ziel.ausfuehren(art, ziel)
    assert e.in_der_hand and e.fahren == ausgang.UEBERALL and am_ziel.looker.fahrten == ['gerade', 'heim']
    pose = next(g for g in am_ziel.planer.getan if g[0] == 'pose')
    hand = am_ziel.world.arm.links(am_ziel.blick)[-1][0] @ am_ziel.world.arm.grasp
    np.testing.assert_allclose(pose[1] - hand[:3, 3], [0.0, 0.0, arbeit.HOCH], atol=1e-9)


def test_if_the_robot_moved_meanwhile_it_does_not_hold_it_where_it_once_grasped(am_ziel):
    """„Still über der Fläche“ gilt nur dort, wo er gegriffen hat."""
    am_ziel._halten = SimpleNamespace(end=np.full(6, 0.3), positions=[[0.3] * 6])
    am_ziel._da()
    am_ziel.wo, am_ziel.looker.joints, am_ziel.looker.antworten = HAELT, am_ziel.blick, [False]
    e = am_ziel.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.fahren) == (ausgang.KEIN_WEG, ausgang.STEHEN) and am_ziel.looker.fahrten == ['am tisch']


@pytest.mark.parametrize('heim', [True, False])
def test_after_putting_down_it_first_goes_back_as_it_came(a, heim):
    a.kennt_umgebung, a.wo, a.looker.joints, a.looker.suche = True, UNTERWEGS, np.full(6, 0.5), aufrecht.fahrhaltung()
    a._ziel = szene.Cylinder('ziel', (0.4, 0.0, -0.25), 0.03, 0.1)
    a.looker.antworten = [heim]
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN
    assert a.looker.fahrten == ['heim', 'frei'] and a.wo == IN_RUHE and a.looker.suche is None


def test_the_message_says_the_same(a):
    from roboterarm_auftrag.annahme import nachricht
    m = nachricht(ausgang.Ausgang(griffmeldung.ZUGESTELLT, ausgang.UEBERALL, ort=(0.4, -0.3, 0.75)))
    assert isinstance(m, Ergebnis) and (m.gelungen, m.weiter, m.fahren) == (False, Ergebnis.ANDERS_STEHEN, Ergebnis.UEBERALL)
    assert m.ort.header.frame_id == 'base_footprint' and m.ort.point.z == 0.75 and len(m.text) > 20
    assert nachricht(ausgang.Ausgang(ausgang.KEIN_PLATZ, ausgang.UEBERALL, True)).ort.header.frame_id == ''


def test_the_state_is_heard_from_the_guard(a):
    sender = a.node.create_publisher(String, 'arm/waechter', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    a.waechter = {}
    ende = time.time() + 5
    while not a.waechter and time.time() < ende:
        sender.publish(String(data=json.dumps({'zustand': 'pause'})))
        rclpy.spin_once(a.node, timeout_sec=0.05)
    assert a.waechter['zustand'] == 'pause'
