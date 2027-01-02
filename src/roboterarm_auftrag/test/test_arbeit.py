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
from roboterarm_auftrag.gedaechtnis import Gedaechtnis  # noqa: E402
from roboterarm_interfaces.action import Abstellen, Haltung, Holen  # noqa: E402
from roboterarm_interfaces.msg import Ergebnis  # noqa: E402
from roboterarm_planning import aufrecht, flaeche, griff, griffablauf, griffmeldung, szene  # noqa: E402
from roboterarm_planning.planer import Abgebrochen  # noqa: E402
from roboterarm_planning.pruefung import held_surface  # noqa: E402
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
        self.fahrten, self.antworten, self.suche, self.eng, self.im_weg, self.gefragt = [], [], None, None, [], []
        self.wie_gekommen = False                               # geht es denselben Weg zurück?

    def _faehrt(self, name, ziel=None):
        self.planer.check_abbruch()
        geht = self.antworten.pop(0) if self.antworten else True
        self.fahrten.append(name)
        if geht and ziel is not None:
            self.joints = np.array(ziel, float)
        return geht, 'Text'

    def drive(self, q, **_):
        return self._faehrt('frei', q)

    def zurueck(self, q, extra=()):
        return self._faehrt('frei', q)

    def ein_stueck_zurueck(self):
        return self.wie_gekommen and self._faehrt('wie gekommen')[0]

    def aufrecht(self, q, *_, **__):
        return self._faehrt('aufrecht', q)

    def run(self, bahn, **_):
        return self._faehrt('gerade')

    def touches(self, bahn, **pruefen):
        self.gefragt.append((bahn, pruefen))
        return self.im_weg.pop(0) if self.im_weg else ''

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


@pytest.mark.parametrize('akku, holt', [('niedrig', False), ('leer', False), ('gut', True), (None, True)])
def test_with_a_low_battery_it_fetches_nothing_more_but_still_puts_down_and_hangs_down(a, akku, holt):
    a.waechter = {'zustand': 'geregelt', 'akku': akku}
    e = a.ausfuehren('holen', holen())
    assert (e.grund != ausgang.AKKU_LEER) == holt
    if not holt:
        assert e.weiter == ausgang.PERSON and '„Dose“' in e.text and 'laden' in e.text and a.looker.fahrten == []
    a.wo = IN_RUHE
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN
    a.gehalten = dose()
    assert a.ausfuehren('holen', holen()).grund == ausgang.HAND_VOLL
    assert a.ausfuehren('abstellen', Abstellen.Goal()).grund != ausgang.AKKU_LEER


LEER = {'akku': 'leer', 'akku_text': 'Der Akku ist fast leer: 32,0 V an den Motoren. Bitte laden.', 'grund': 'der Akku', 'ursache': 'akku'}
STUMM = {'akku': None, 'akku_text': None, 'grund': 'der Akku', 'ursache': 'akku'}           # mitten im Absenken kam keine Spannung mehr


@pytest.mark.parametrize('haelt', [False, True])
@pytest.mark.parametrize('waechter, grund, im_text', [
    ({'zustand': 'senkt', **LEER}, ausgang.AKKU_LEER, '32,0 V'), ({'zustand': 'aus', **LEER}, ausgang.AKKU_LEER, '32,0 V'),
    ({'zustand': 'senkt', **STUMM}, ausgang.AKKU_LEER, 'Bitte laden'), ({'zustand': 'aus', **STUMM}, ausgang.AKKU_LEER, 'Bitte laden'),
    ({'zustand': 'senkt', 'akku': 'gut', 'grund': 'arm_j2 ist 91 °C heiß.', 'ursache': 'hitze'}, ausgang.STOERUNG, '91 °C'),
    ({'zustand': 'haelt', 'akku': None, 'grund': 'arm_j4 hat sich abgeschaltet.', 'ursache': 'fehler'}, ausgang.STOERUNG, 'arm_j4'),
    ({'zustand': 'senkt', 'akku': 'gut', 'grund': 'jemand', 'ursache': 'person'}, ausgang.NICHT_FREIGEGEBEN, 'Eine Person hat'),
    ({'zustand': 'aus', 'akku': 'gut', 'grund': 'jemand', 'ursache': 'person'}, ausgang.NICHT_FREIGEGEBEN, 'Eine Person hat')])
def test_when_the_guard_takes_over_the_order_says_why(a, waechter, grund, im_text, haelt):
    """Er bricht die Fahrt ab. Für dieses Programm sieht es aus, als hätte nur sie nicht geklappt."""
    a.vor, a.kennt_umgebung = 0.68, True
    a.gehalten, a.wo, a.looker.joints = (dose(), AM_TISCH, np.full(6, 0.5)) if haelt else (None, UNTERWEGS, np.full(6, 0.5))
    a.greifer.status['haelt'] = haelt

    def bricht_ab(*_, **__):
        a.looker.fahrten.append('abgebrochen')
        a.waechter = waechter
        return False, 'Text'
    a.looker.zurueck = a.looker.drive = a.looker.tragen = a.looker.aufrecht = a.looker.heim = bricht_ab
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.weiter, e.fahren) == (grund, ausgang.PERSON, ausgang.STEHEN) and im_text in e.text
    assert ('legt sich ab' in e.text) == (waechter['zustand'] == 'senkt' and grund == ausgang.AKKU_LEER)
    assert ('noch im Greifer' in e.text) == (haelt and grund == ausgang.AKKU_LEER) and a.wo == (HAELT if haelt else UNTERWEGS)
    versucht = len(a.looker.fahrten)
    assert a._aufraeumen(Ende(ausgang.KEIN_WEG)).grund == ausgang.KEIN_WEG and len(a.looker.fahrten) == versucht, 'er plant nicht weiter'


@pytest.mark.parametrize('waechter, grund, im_text', [
    ({'zustand': 'senkt', **LEER}, ausgang.AKKU_LEER, 'Der Arm legt sich ab. Der Akku'), ({'zustand': 'aus', **LEER}, ausgang.AKKU_LEER, 'hat sich abgelegt. Der Akku'),
    ({'zustand': 'aus', **LEER, 'akku': 'gut', 'akku_text': None}, ausgang.NICHT_FREIGEGEBEN, 'Jetzt reicht er wieder')])
def test_asked_afterwards_it_still_says_that_the_battery_was_empty(a, waechter, grund, im_text):
    """Sonst läse die Person nur, sie solle den Arm freigeben, und das lehnte der Wächter dann ab."""
    a.waechter = waechter
    for art, ziel in (('holen', holen()), ('abstellen', Abstellen.Goal()), ('haltung', Haltung.Goal())):
        e = a.ausfuehren(art, ziel)
        assert (e.grund, e.weiter) == (grund, ausgang.PERSON) and im_text in e.text and a.looker.fahrten == []


@pytest.mark.parametrize('zustand, fahren', [('geregelt', ausgang.UEBERALL), ('senkt', ausgang.STEHEN), ('haelt', ausgang.STEHEN), ('aus', ausgang.UEBERALL)])
def test_the_robot_has_to_stand_as_soon_as_the_guard_has_taken_over(a, zustand, fahren):
    """Nicht erst, wenn der Arm sichtbar gesunken ist. Hängt er am Ende wieder, darf der Roboter zur Ladestation."""
    a.wo, a.looker.joints, a.waechter = IN_RUHE, np.zeros(6), {'zustand': zustand}
    assert a.lage()[0] == fahren
    a.gehalten, a.wo = dose(), IN_FAHRHALTUNG
    a.looker.joints = np.array(aufrecht.fahrhaltung(a.gehalten.ding.neigung))
    assert a.lage()[0] == fahren


def test_an_object_lost_while_the_guard_lowers_the_arm_is_noticed(a):
    """Der Auftrag ist dann schon zu Ende. Sonst glaubte das Programm für immer, er sei noch im Greifer, und holte nichts mehr."""
    a.vor, a.kennt_umgebung = 0.68, True
    a.gehalten, a.wo, a.looker.joints = dose(), HAELT, np.zeros(6)
    a.greifer.status.update(haelt=False, verloren=True)
    e = a.ausfuehren('holen', holen())
    assert (e.grund, e.weiter, e.in_der_hand) == (griffmeldung.VERLOREN, ausgang.PERSON, False) and a.gehalten is None
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN


def test_it_fetches_nothing_while_nobody_knows_the_voltage(a):
    a.waechter = {'zustand': 'geregelt', 'akku': 'unbekannt', 'akku_text': 'Die Motoren melden ihre Spannung nicht mehr.'}
    wartet = a._warten
    a._warten = lambda s: wartet(s) or a.waechter.update(akku='gut')        # kommt sie gleich wieder, wartet er so lange
    assert 'Spannung' not in a.ausfuehren('holen', holen()).text
    a._warten, a.waechter['akku'] = wartet, 'unbekannt'
    e = a.ausfuehren('holen', holen())
    assert (e.grund, e.weiter) == (ausgang.STOERUNG, ausgang.PERSON) and 'Spannung nicht mehr' in e.text
    a.kennt_umgebung = True
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN, 'ablegen geht'


def test_it_stops_at_once_when_the_guard_takes_over(a):
    """Beim Umsehen probierte er sonst einen Blick nach dem anderen, und keine Fahrt ging mehr durch."""
    a.kennt_umgebung, a.wo, a.looker.joints = True, UNTERWEGS, np.full(6, 0.5)
    runden = []

    def sieht_sich_um(*_, **__):
        a.waechter = {'zustand': 'senkt', **LEER}
        for n in range(20):
            runden.append(n)
            a.planer.check_abbruch()                            # so fragt jede Fahrt, jede Planung und jedes Warten
    a.looker.zurueck = sieht_sich_um
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert (e.grund, e.in_der_hand, runden) == (ausgang.AKKU_LEER, False, [0])
    a.waechter = {'zustand': 'geregelt'}
    a.looker.zurueck = lambda *_, **__: (True, '')
    assert a.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN, 'danach geht es wieder'


@pytest.mark.parametrize('zustand', ['senkt', 'haelt', 'aus'])
def test_the_fingers_stay_closed_once_the_guard_has_taken_over(a, zustand):
    """Der Arm steht dann nicht mehr dort, wo er abstellen sollte, und der Gegenstand fiele."""
    a.gehalten, a.waechter = dose(), {'zustand': zustand}
    a.greifer.oeffnen = lambda breite: pytest.fail('er öffnet')
    with pytest.raises(Ende):
        a._loslassen()
    assert a.gehalten is not None and not a.planer.getan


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


def test_it_is_patient_only_if_the_robot_has_already_driven_up_again(a):
    """Fehlte nur der Blick des Roboters nach hinten, hilft es meistens, von weiter weg heranzufahren. Erst danach versucht er, was geht."""
    gefragt, folge = [], [griffmeldung.ZU_KURZ, griffmeldung.ZU_KURZ, griffmeldung.ZU_KURZ, griffmeldung.ZUGESTELLT, griffmeldung.ZU_KURZ]

    def umsehen(ort, form, heben, ungenau, neigung, geduldig):
        gefragt.append(geduldig)
        return SimpleNamespace(plan=None, grund='', meldung=folge[len(gefragt) - 1], ort=lambda scene: None)
    a.looker.umsehen = umsehen
    for grund in folge:
        a.wo = IN_RUHE
        e = a.ausfuehren('holen', holen())
        assert (e.grund, e.weiter) == (grund, ausgang.ANDERS_STEHEN)
    assert gefragt == [False, True, True, True, False]


@pytest.mark.parametrize('wie_gekommen', [False, True])
def test_with_the_fingers_around_the_object_it_first_goes_straight_back(a, wie_gekommen):
    """Am liebsten genau den Weg, auf dem die Finger kamen. Nach dem Abstellen kennt er so einen nicht, dann plant er ihn."""
    a.kennt_umgebung, a.wo, a.looker.joints, a.looker.wie_gekommen = True, AM_DING, np.full(6, 0.5), wie_gekommen
    a._griff = SimpleNamespace(pre=(0.3, 0.0, -0.2), quaternion=(0, 0, 0, 1))
    a._ziel = szene.Cylinder('ziel', (0.4, 0.0, -0.25), 0.03, 0.1)
    e = a.ausfuehren('haltung', Haltung.Goal())
    assert e.grund == ausgang.EINGENOMMEN and a.looker.fahrten == ['wie gekommen' if wie_gekommen else 'gerade', 'frei'] and a.wo == IN_RUHE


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
    a.gehalten, a.wo, a.looker.joints, a.kennt_umgebung = dose(), HAELT, np.full(6, 0.5), True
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


def test_as_long_as_the_program_works_it_reports_every_second(monkeypatch):
    """So unterscheidet das Programm des Roboters einen langsamen Arm von einem ausgefallenen."""
    from rclpy.action import ActionClient
    from roboterarm_auftrag import annahme as modul
    monkeypatch.setattr(modul, 'WIEDERHOLEN_S', 0.1)
    monkeypatch.setattr(modul, 'SCHWEIGT_S', 1.0)
    annahme, node, gehoert = modul.Annahme(lambda: (0, False, ''), 'annahme_lebt'), rclpy.create_node('kunde_lebt'), []
    kunde = ActionClient(node, Haltung, 'arm/haltung')
    assert kunde.wait_for_server(timeout_sec=5.0)
    kunde.send_goal_async(Haltung.Goal(), feedback_callback=lambda m: gehoert.append(m.feedback.schritt))

    def drehen(sekunden, fragt):
        gehoert.clear()
        ende = time.time() + sekunden
        while time.time() < ende:
            rclpy.spin_once(node, timeout_sec=0.02)
            if fragt and annahme.laeuft is not None:
                annahme.laeuft.abbruch.is_set()                 # das tut das Hauptprogramm, so oft es kann
        return list(gehoert)
    drehen(1.0, True)
    annahme.schritt('umsehen', 'Der Arm sieht sich um.')
    laut = drehen(2.0, True)
    drehen(1.5, False)                                          # jetzt hängt es
    assert len(laut) >= 10 and set(laut) == {'umsehen'} and drehen(1.0, False) == []
    annahme.schliessen()
    node.destroy_node()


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
    a.platz, a.kennt_umgebung = SimpleNamespace(stelle=None, erreichbar=True, grund='voll'), True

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


@pytest.mark.parametrize('im_weg, geht', [([], True), (['Bahn träfe karte mit ziel_gehalten'], False), (['', 'Bahn träfe karte mit arm_link6'], False)])
def test_a_place_counts_only_if_the_way_down_and_back_are_free(am_ziel, im_weg, geht):
    """Gefragt wird vor dem Hinfahren und genau so wie beim Fahren. Sonst bliebe er mit dem Gegenstand über dem Platz stehen."""
    g = next(g for g in griff.candidates((0.45, 0.0), -0.2, 0.04) if math.dist(g.pre, g.position) > 0.05)
    am_ziel.looker.im_weg = list(im_weg)
    assert am_ziel._absetzen_planen(SimpleNamespace(stelle=SimpleNamespace(ort=(0.45, 0.0), griff=g, darueber=[0.5] * 6), hoehe=None)) is geht
    assert am_ziel.looker.fahrten == [] and (am_ziel._danach is not None) is geht
    (_, voll), *rest = am_ziel.looker.gefragt
    assert voll == dict(skip={('ziel_gehalten', 'tisch')}, attached=voll['attached']) and voll['attached'][0][1] == 'ziel_gehalten'
    if geht:
        assert [*am_ziel._danach[2:]] == am_ziel.looker.gefragt and rest[0][1]['extra'][0].name == 'ziel' and 'attached' not in rest[0][1]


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


def neustart(a, datei):
    """Dasselbe Programm noch einmal, mit demselben Zettel. Der Arm und der Greifer sind geblieben, wie sie waren."""
    b = Arbeit(Looker(a.node), gedaechtnis=Gedaechtnis(datei))
    b.waechter, b.looker.joints = {'zustand': 'geregelt'}, a.looker.joints.copy()
    b.greifer.status, b.greifer.gehoert = dict(a.greifer.status), time.monotonic() + 1000
    b.vor = a.vor
    b.leser = SimpleNamespace(messen=lambda warten, platz=True: flaeche.Flaeche(b.vor, 0.0, 0.75))
    b.nachsehen()
    return b


@pytest.fixture
def merkt(a, tmp_path):
    a.gedaechtnis = Gedaechtnis(tmp_path / 'unter' / 'gehalten.json')
    a.gehalten, a.looker.joints = dose(neigung=0.35), aufrecht.fahrhaltung(0.35)
    a.greifer.status['haelt'] = True
    a.wo = IN_FAHRHALTUNG
    return a


def test_after_a_restart_it_still_knows_what_it_holds(merkt):
    b = neustart(merkt, merkt.gedaechtnis.datei)
    assert b.lage() == (ausgang.UEBERALL, True, 'Dose') and b.wo == IN_FAHRHALTUNG
    g, h = merkt.gehalten, b.gehalten
    assert (h.form, h.koerper, h.ding, h.breite, h.im_griff, h.kg, h.luft) == (g.form, g.koerper, g.ding, g.breite, g.im_griff, g.kg, g.luft)
    np.testing.assert_allclose(h.haut, held_surface(g.koerper, 0.06, pitch=0.35))
    assert b.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.EINGENOMMEN and b.looker.fahrten == []
    assert [x[0] for x in b.planer.getan[:3]] == ['remove', 'allow', 'attach'], 'MoveIt erfährt es wieder'
    assert b.ausfuehren('holen', holen()).grund == ausgang.HAND_VOLL


def test_if_the_gripper_is_empty_after_a_restart_the_note_is_wrong(merkt):
    merkt.greifer.status['haelt'] = False
    b = neustart(merkt, merkt.gedaechtnis.datei)
    assert b.gehalten is None and b.lage()[1] is False and not merkt.gedaechtnis.datei.exists()


def test_after_a_restart_over_the_table_it_does_not_move(merkt):
    """Er weiß, was er hält, aber nicht mehr, was sonst auf der Fläche steht."""
    merkt.wo, merkt.looker.joints = HAELT, np.full(6, 0.5)
    b = neustart(merkt, merkt.gedaechtnis.datei)
    for art, ziel in (('haltung', Haltung.Goal()), ('abstellen', Abstellen.Goal())):
        e = b.ausfuehren(art, ziel)
        assert (e.grund, e.fahren, e.in_der_hand) == (ausgang.STOERUNG, ausgang.STEHEN, True) and 'Neustart' in e.text and b.looker.fahrten == []
    # Hielt er schon so, dass der Roboter gerade wegfahren darf, gilt das weiter, solange er noch so steht.
    merkt.wo = AM_TISCH
    b = neustart(merkt, merkt.gedaechtnis.datei)
    assert b.lage()[0] == ausgang.ZURUECK and b.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.ZU_NAH and b.looker.fahrten == []
    merkt.looker.joints = np.full(6, 0.6)
    assert neustart(merkt, merkt.gedaechtnis.datei).lage()[0] == ausgang.STEHEN


def test_the_note_is_gone_with_the_object(merkt):
    datei = merkt.gedaechtnis.datei
    assert datei.exists()
    merkt.greifer.oeffnen = lambda oeffnung: True
    merkt._loslassen()
    assert merkt.gehalten is None and not datei.exists()


@pytest.mark.parametrize('inhalt', ['', '{', '[]', '{"format": 2}', '{"format": 1, "koerper": ["Kugel", {}]}',
                                    '{"format": 1, "koerper": ["Cylinder", {"name": "z", "center": [0, 0, NaN], "radius": 1, "height": 1}],'
                                    ' "wo": "fahren", "winkel": [0, 0, 0, 0, 0, 0], "werte": {}}'])
def test_a_damaged_note_does_not_stop_it(a, tmp_path, inhalt):
    datei = tmp_path / 'gehalten.json'
    datei.write_text(inhalt, encoding='utf-8')
    a.greifer.status['haelt'] = True
    b = neustart(a, datei)
    assert b.gehalten is None and b.ausfuehren('haltung', Haltung.Goal()).grund == ausgang.HAND_VOLL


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
