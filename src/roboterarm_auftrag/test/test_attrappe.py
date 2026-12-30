"""Die Attrappe über ihre Aktionen, so wie das Programm des Roboters sie ruft. Braucht ROS."""
import json
import math
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')

from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile  # noqa: E402
from roboterarm_auftrag import attrappe, ausgang  # noqa: E402
from roboterarm_auftrag.annahme import AKTIONEN  # noqa: E402
from roboterarm_interfaces.action import Abstellen, Haltung, Holen  # noqa: E402
from roboterarm_interfaces.msg import Ergebnis  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

GEHALTEN = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
SUCCEEDED, CANCELED, ABORTED = 4, 5, 6


class Roboter:
    """Was das Programm des Roboters vom Arm sieht."""

    def __init__(self, **parameter):
        self.arm = None
        fertig = threading.Event()

        def laufen():
            self.arm = attrappe.Attrappe(parameter_overrides=[Parameter(k, value=v) for k, v in {'tempo': 60.0, 'blick_s': 2.0, **parameter}.items()])
            fertig.set()
            while not self.schluss:
                auftrag = self.arm.annahme.naechster()
                if auftrag is None:
                    self.arm.drehen(0.002)
                else:
                    self.arm.annahme.fertig(auftrag, self.arm.ausfuehren(auftrag))
            self.arm.annahme.schliessen()
        self.schluss = False
        self.faden = threading.Thread(target=laufen, daemon=True)
        self.faden.start()
        assert fertig.wait(10.0)
        self.node = rclpy.create_node('roboter')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.q, self.weg, self.griff, self.stand, self.schritte = None, [], None, None, []
        self.node.create_subscription(JointState, 'joint_states', self._gelenke, 50)
        self.node.create_subscription(String, 'arm/griff', lambda m: setattr(self, 'griff', json.loads(m.data)), GEHALTEN)
        self.node.create_subscription(String, 'arm/auftrag', lambda m: setattr(self, 'stand', json.loads(m.data)), GEHALTEN)
        self.ansage = self.node.create_publisher(String, 'sim/ausgang', 10)
        self.klienten = {typ: ActionClient(self.node, typ, f'arm/{art}') for art, typ in AKTIONEN.items()}
        assert all(k.wait_for_server(timeout_sec=10.0) for k in self.klienten.values())

    def _gelenke(self, msg):
        self.q = np.degrees(msg.position)
        self.weg.append(self.q)

    def drehen(self, bis, sekunden=20.0):
        ende = time.time() + sekunden
        while not bis() and time.time() < ende:
            self.executor.spin_once(timeout_sec=0.01)
        assert bis(), 'keine Antwort'

    def schicken(self, ziel):
        typ = {Holen.Goal: Holen, Abstellen.Goal: Abstellen, Haltung.Goal: Haltung}[type(ziel)]
        self.weg, self.schritte = [], []
        gesendet = self.klienten[typ].send_goal_async(ziel, feedback_callback=lambda m: self.schritte.append(m.feedback.schritt))
        self.drehen(gesendet.done)
        assert gesendet.result().accepted
        return gesendet.result()

    def auftrag(self, ziel):
        """(Status, Ergebnis)"""
        warten = self.schicken(ziel).get_result_async()
        self.drehen(warten.done)
        return warten.result().status, warten.result().result.ergebnis

    def zu(self):
        self.schluss = True
        self.faden.join(timeout=10.0)
        self.node.destroy_node()


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def roboter():
    offen = []

    def neu(**parameter):
        offen.append(Roboter(**parameter))
        return offen[-1]
    yield neu
    for r in offen:
        r.zu()


def dose():
    ziel = Holen.Goal(gegenstand='Dose', form=Holen.Goal.DOSE)
    ziel.ort.header.frame_id = 'base_footprint'
    ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z = 0.38, -0.31, 0.75
    return ziel


def test_fetch_drive_and_put_down(roboter):
    r = roboter()
    status, e = r.auftrag(dose())
    assert (status, e.gelungen, e.grund, e.weiter, e.fahren) == (SUCCEEDED, True, 'gegriffen', Ergebnis.WEITER, Ergebnis.ZURUECK)
    assert e.in_der_hand and e.gewicht_kg == pytest.approx(attrappe.KG)
    r.drehen(lambda: r.griff and r.griff['ergebnis'] == 'gegriffen')
    assert {'umsehen', 'greifen', 'wiegen', 'tragen'} <= set(r.schritte)
    status, e = r.auftrag(Haltung.Goal(haltung=Haltung.Goal.FAHREN))
    assert (status, e.grund, e.fahren, e.in_der_hand) == (SUCCEEDED, 'eingenommen', Ergebnis.UEBERALL, True)
    r.drehen(lambda: np.abs(r.q - [0, 0, 5, 25, 90, 65]).max() < 0.2)
    status, e = r.auftrag(Abstellen.Goal())
    assert (status, e.grund, e.weiter, e.fahren, e.in_der_hand) == (SUCCEEDED, 'abgestellt', Ergebnis.WEITER, Ergebnis.UEBERALL, False)
    assert 'Dose' in e.text
    r.drehen(lambda: np.abs(r.q).max() < 0.2)
    r.drehen(lambda: r.stand['laeuft'] is None and r.stand['fahren'] == 'ueberall' and not r.stand['in_der_hand'])


@pytest.mark.parametrize('ansage, weiter, fahren', [
    ('zugestellt', Ergebnis.ANDERS_STEHEN, Ergebnis.UEBERALL), ('nicht_erreichbar', Ergebnis.ANDERS_STEHEN, Ergebnis.UEBERALL),
    ('nicht_gefunden', Ergebnis.PERSON, Ergebnis.UEBERALL), ('leer', Ergebnis.NOCHMAL, Ergebnis.UEBERALL),
    ('zu_schwer', Ergebnis.PERSON, Ergebnis.UEBERALL), ('verloren', Ergebnis.PERSON, Ergebnis.STEHEN),
    ('keine_flaeche', Ergebnis.NOCHMAL, Ergebnis.UEBERALL)])
def test_fetching_fails_as_told_once(roboter, ansage, weiter, fahren):
    r = roboter(ausgaenge=[ansage])
    status, e = r.auftrag(dose())
    assert (status, e.gelungen, e.grund, e.weiter, e.fahren, e.in_der_hand) == (ABORTED, False, ansage, weiter, fahren, False)
    assert e.text and (e.ort.header.frame_id == 'base_footprint') == (ansage in ('zugestellt', 'nicht_erreichbar'))
    if ansage != 'verloren':                                    # der nächste gelingt wieder
        assert r.auftrag(dose())[1].gelungen


def test_a_place_on_the_map_comes_back_as_seen_from_the_robot(roboter):
    """HomeMY nennt die Stelle auf der Karte. Unverändert zurückgegeben lag sie 3,6 m hinter der Tischkante (30.12.2026)."""
    r = roboter(ausgaenge=['zugestellt'])
    t = TransformStamped()                                      # der Roboter steht bei (4, 2) und blickt nach links
    t.header.frame_id, t.child_frame_id = 'map', 'base_footprint'
    t.transform.translation.x, t.transform.translation.y = 4.0, 2.0
    t.transform.rotation.z, t.transform.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
    sender = StaticTransformBroadcaster(r.node)
    sender.sendTransform(t)
    ziel = dose()
    ziel.ort.header.frame_id = 'map'
    ziel.ort.point.x, ziel.ort.point.y = 4.31, 2.38
    _, e = r.auftrag(ziel)
    assert (e.grund, e.ort.header.frame_id) == ('zugestellt', 'base_footprint')
    assert (e.ort.point.x, e.ort.point.y, e.ort.point.z) == pytest.approx((0.38, -0.31, 0.75), abs=1e-6)
    r.drehen(lambda: r.griff and r.griff['ergebnis'] == 'zugestellt')
    assert r.griff['ort']['x'] == pytest.approx(0.38, abs=1e-3)


@pytest.mark.parametrize('rahmen', ['', 'gibt_es_nicht'])
def test_a_place_nobody_knows_is_refused_as_the_arm_does(roboter, rahmen):
    r = roboter()
    ziel = dose()
    ziel.ort.header.frame_id = rahmen
    status, e = r.auftrag(ziel)
    assert (status, e.grund, e.weiter, e.fahren) == (ABORTED, 'ungueltig', Ergebnis.PERSON, Ergebnis.UEBERALL) and rahmen in e.text
    assert r.auftrag(dose())[1].gelungen
    wohin = Abstellen.Goal()
    wohin.ort.header.frame_id = rahmen
    assert r.auftrag(wohin)[1].grund == ('ungueltig' if rahmen else 'abgestellt')      # ohne Rahmen: irgendwo vor dem Arm


def test_no_room_to_put_it_down(roboter):
    r = roboter(haelt='Tasse')
    r.ansage.publish(String(data='kein_platz'))
    r.drehen(lambda: r.arm.ausgaenge[:1] == ['kein_platz'])
    status, e = r.auftrag(Abstellen.Goal())
    assert (status, e.grund, e.weiter, e.fahren, e.in_der_hand) == (ABORTED, 'kein_platz', Ergebnis.ANDERS_STEHEN, Ergebnis.UEBERALL, True)
    assert r.auftrag(Abstellen.Goal())[1].grund == 'abgestellt'


def test_cancel_stops_the_arm_and_keeps_what_it_holds(roboter):
    r = roboter(tempo=4.0)
    griff = r.schicken(dose())
    r.drehen(lambda: 'tragen' in r.schritte)
    r.drehen(lambda: len(r.weg) > 3)
    griff.cancel_goal_async()
    warten = griff.get_result_async()
    r.drehen(warten.done)
    e = warten.result().result.ergebnis
    assert (warten.result().status, e.grund, e.fahren, e.in_der_hand) == (CANCELED, 'abgebrochen', Ergebnis.STEHEN, True)
    hier = r.q
    r.weg = []
    r.drehen(lambda: len(r.weg) > 10)
    assert np.abs(np.array(r.weg[2:]) - hier).max() < 1.5       # sie steht
    status, e = r.auftrag(Haltung.Goal())                       # und geht erst auf einen neuen Auftrag in die Fahrhaltung
    assert (e.grund, e.fahren, e.in_der_hand) == ('eingenommen', Ergebnis.UEBERALL, True)


def test_one_order_at_a_time(roboter):
    r = roboter(tempo=4.0)
    erster = r.schicken(dose())
    r.drehen(lambda: r.schritte)
    status, e = r.auftrag(Haltung.Goal())
    assert (status, e.grund, e.weiter, e.fahren) == (ABORTED, 'besetzt', Ergebnis.NOCHMAL, Ergebnis.STEHEN)
    erster.cancel_goal_async()


def test_orders_that_make_no_sense(roboter):
    r = roboter()
    assert r.auftrag(Abstellen.Goal())[1].grund == 'hand_leer'
    ziel = dose()
    ziel.form = 'kugel'
    assert r.auftrag(ziel)[1].grund == 'ungueltig'
    assert r.auftrag(Haltung.Goal(haltung='kopfstand'))[1].grund == 'ungueltig'
    assert r.auftrag(dose())[1].gelungen
    assert r.auftrag(dose())[1].grund == 'hand_voll'


def test_nothing_moves_before_a_person_released_it(roboter):
    r = roboter(freigegeben=False)
    status, e = r.auftrag(dose())
    assert (status, e.grund, e.weiter) == (ABORTED, 'nicht_freigegeben', Ergebnis.PERSON)
    r.drehen(lambda: r.q is not None)
    assert np.abs(r.q).max() < 0.01
    dienst = r.node.create_client(SetBool, 'arm/freigeben')
    assert dienst.wait_for_service(timeout_sec=5.0)
    antwort = dienst.call_async(SetBool.Request(data=True))
    r.drehen(antwort.done)
    assert r.auftrag(dose())[1].gelungen


def test_every_reason_has_a_next_step_and_a_sentence():
    for grund in ausgang.FOLGT:
        a = ausgang.Ausgang(grund, ausgang.UEBERALL)
        assert a.gelungen == (a.weiter == ausgang.WEITER) and len(ausgang.satz(grund, 'Tasse')) > 10
    with pytest.raises(ValueError):
        ausgang.Ausgang('irgendwas', ausgang.STEHEN)
    assert ausgang.Ausgang('nicht_erreichbar', ausgang.UEBERALL).weiter == ausgang.PERSON
    assert (ausgang.WEITER, ausgang.NOCHMAL, ausgang.ANDERS_STEHEN, ausgang.PERSON) == (
        Ergebnis.WEITER, Ergebnis.NOCHMAL, Ergebnis.ANDERS_STEHEN, Ergebnis.PERSON)
    assert (ausgang.STEHEN, ausgang.ZURUECK, ausgang.UEBERALL) == (Ergebnis.STEHEN, Ergebnis.ZURUECK, Ergebnis.UEBERALL)


def test_the_table_of_poses_keeps_the_object_upright():
    from roboterarm_kalibrierung import aufbau
    from roboterarm_kalibrierung.modell import Arm
    from roboterarm_planning import aufrecht
    arm = Arm(aufbau.urdf())
    for weg in ([attrappe.AM_TISCH, *attrappe.IN_FAHRHALTUNG], [attrappe.FAHREN, *(q for blick in attrappe.ZUM_BLICK for q in blick)],
                [attrappe.ZUM_BLICK[-1][-1], *attrappe.UEBER_DEN_PLATZ, attrappe.STEHT]):
        q = attrappe.dicht(np.radians(weg[0]), weg[1:])
        assert math.degrees(aufrecht.kippt(arm, q, 0.0).max()) < 1.5


def test_on_none_of_its_ways_does_it_touch_the_table_or_the_robot():
    """Wer mit der Attrappe übt, soll sehen, was der wirkliche Arm auch täte. Einmal fuhr sie mit der Tasse durch die Tischkante."""
    from roboterarm_nachmessen import kuenstlich
    from roboterarm_planning import flaeche, szene
    from roboterarm_planning.koerper_pruefen import JOINTS
    from roboterarm_planning.pruefung import check_path, held_surface
    a, world = attrappe, kuenstlich.World()
    dose = [('arm_grasp_point', 'dose', held_surface(szene.Cylinder('dose', (0.0, 0.0, 0.0), 0.0325, 0.115), 0.06))]
    blicke, zurueck = [q for weg in a.ZUM_BLICK for q in weg], [a.SEITLICH, a.AUSSEN, a.RUHE]

    def stoesst(weg, abstand, traegt=(), ohne=()):
        scene = flaeche.Flaeche(abstand, 0.0, 0.75).in_szene(world.scene)
        fuss = {('arm_base_link', b.name) for b in scene.obstacles} | set(ohne)
        return check_path(world.geometry, scene, JOINTS, a.dicht(np.radians(weg[0]), weg[1:]), skip=fuss, margin=0.008, attached=traegt)
    for weg in ([a.RUHE, a.AUSSEN, a.SEITLICH, *a.BLICKE, a.VORGRIFF, a.IM_GRIFF], [a.BLICKE[0], *zurueck], [a.BLICKE[1], *zurueck],
                [a.VORGRIFF, *zurueck]):
        assert stoesst(weg, 0.28) is None
    assert stoesst([a.ANGEHOBEN, a.AM_TISCH], 0.28, dose) is None and stoesst([a.AM_TISCH, *a.IN_FAHRHALTUNG], 0.68, dose) is None
    for abstand in (0.39, 0.42, 0.44):
        assert stoesst([a.FAHREN, *blicke, *a.UEBER_DEN_PLATZ], abstand, dose) is None
        assert stoesst([a.UEBER_DEM_PLATZ, a.STEHT], abstand, dose, {('dose', 'tisch')}) is None
        assert stoesst([a.STEHT, a.ZURUECKGEZOGEN, *zurueck], abstand) is None
