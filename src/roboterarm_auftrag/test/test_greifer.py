"""Was das Programm für die Aufträge vom Greifer weiß und mit ihm macht (greifer.py). Braucht ROS."""
import json
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip('rclpy')

from control_msgs.action import GripperCommand  # noqa: E402
from rclpy.action import ActionServer, GoalResponse  # noqa: E402
from roboterarm_auftrag import greifer  # noqa: E402
from std_msgs.msg import String  # noqa: E402


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


AUF, ZU, AB = (True, False, True), (True, True, False), (False, False, False)    # geöffnet, gegriffen, abgebrochen


@pytest.fixture
def g():
    """Greifer und ein Treiber, der so antwortet, wie antwort es sagt: (gelungen, gestoppt, angekommen) oder None: abgelehnt."""
    node = rclpy.create_node('greifer_pruefung')
    welt = SimpleNamespace(antwort=(True, True, False), folge=[], ziele=[], node=node, ab=lambda: None)

    def ausfuehren(griff):
        welt.ziele.append((griff.request.command.position, griff.request.command.max_effort))
        gelungen, gestoppt, da = welt.folge.pop(0) if welt.folge else welt.antwort
        if (gelungen, gestoppt, da) == AB:
            welt.ab()
        griff.succeed() if gelungen else griff.abort()
        return GripperCommand.Result(position=0.064, effort=21.0, stalled=gestoppt, reached_goal=da)
    server = ActionServer(node, GripperCommand, 'greifer/greifen', ausfuehren,
                          goal_callback=lambda _: GoalResponse.REJECT if welt.antwort is None else GoalResponse.ACCEPT)
    welt.greifer = greifer.Greifer(node, lambda s: rclpy.spin_once(node, timeout_sec=s))
    yield welt
    server.destroy()
    node.destroy_node()


@pytest.mark.parametrize('antwort, wie', [((True, True, False), greifer.GEGRIFFEN), ((False, False, True), greifer.LEER),
                                          ((True, False, True), greifer.LEER), ((False, False, False), greifer.KLEMMT)])
def test_what_the_fingers_met(g, antwort, wie):
    g.antwort = antwort
    assert g.greifer.greifen(0.065, 20.0) == (wie, pytest.approx(0.064), pytest.approx(21.0))
    assert g.ziele == [(pytest.approx(0.065), 20.0)]


def test_if_the_driver_refuses_it_holds_nothing(g):
    g.antwort = None
    assert g.greifer.greifen(0.065, 20.0)[0] == greifer.KLEMMT and not g.greifer.oeffnen(0.08)


@pytest.fixture
def lebend(g):
    """Dazu meldet der Treiber seinen Zustand. Nach einer abgebrochenen Fahrt ist der Servo g.weg_s lang fort, danach gilt g.danach."""
    ruhe = {'verbunden': True, 'freigegeben': True, 'referenziert': True, 'haelt': None, 'verloren': False, 'wiederholen': False}
    g.weg_s, g.danach, g.seit = 0.3, {'wiederholen': True}, None
    sender = g.node.create_publisher(String, 'greifer/status', 10)

    def melden():
        if g.seit is None:
            z = ruhe
        elif time.monotonic() < g.seit + g.weg_s:
            z = ruhe | {'verbunden': False, 'freigegeben': None}
        else:
            z = ruhe | g.danach
        sender.publish(String(data=json.dumps(z)))
    g.ab = lambda: setattr(g, 'seit', time.monotonic())
    g.node.create_timer(0.02, melden)
    g.folge = [AUF]
    assert g.greifer.oeffnen(0.085)
    g.ziele.clear()
    return g


def oeffnungen(g):
    return [round(1000 * oeffnung) for oeffnung, _ in g.ziele]


def test_after_a_gap_in_the_connection_it_opens_and_grasps_again(lebend):
    """So endete ein Auftrag auf GitHub mit „Bitte nachsehen“: Der Servo hatte mitten im Zugreifen 0,4 s lang geschwiegen (31.12.2026)."""
    lebend.folge = [AB, AUF, ZU]
    assert lebend.greifer.greifen(0.065, 20.0)[0] == greifer.GEGRIFFEN and oeffnungen(lebend) == [65, 85, 65]


def test_an_interrupted_opening_is_repeated_as_well(lebend):
    lebend.folge = [AB, AUF]
    assert lebend.greifer.oeffnen(0.080) and oeffnungen(lebend) == [80, 80]


@pytest.mark.parametrize('danach', [{'wiederholen': False}, {'wiederholen': True, 'freigegeben': False}, {'wiederholen': True, 'referenziert': False}, {}],
                         ids=['klemmt wirklich', 'nicht mehr freigegeben', 'weiß nicht, wo er steht', 'älterer Treiber'])
def test_otherwise_a_person_has_to_look(lebend, danach):
    lebend.antwort, lebend.danach, beginn = AB, danach, time.monotonic()
    assert lebend.greifer.greifen(0.065, 20.0)[0] == greifer.KLEMMT and oeffnungen(lebend) == [65]
    assert time.monotonic() - beginn < 2.0


def test_it_does_not_try_for_ever(lebend, monkeypatch):
    lebend.antwort, lebend.folge = AB, [AB, AUF, AB, AUF, AB, AUF, AB]
    assert lebend.greifer.greifen(0.065, 20.0)[0] == greifer.KLEMMT and oeffnungen(lebend) == [65, 85, 65, 85, 65, 85][:2 * greifer.VERSUCHE]
    lebend.ziele.clear()
    monkeypatch.setattr(greifer, 'GEDULD_S', 0.4)
    lebend.folge, lebend.weg_s = [], 60.0
    assert not lebend.greifer.oeffnen(0.080) and oeffnungen(lebend) == [80], 'er kommt nicht wieder'


def test_it_never_opens_wider_than_it_can(g):
    g.antwort = (True, False, True)
    assert g.greifer.oeffnen(0.120) and g.ziele == [(pytest.approx(greifer.GANZ_OFFEN), 0.0)]


def test_only_a_released_and_talking_gripper_is_ready(g):
    assert not g.greifer.da and not g.greifer.bereit and not g.greifer.haelt
    sender = g.node.create_publisher(String, 'greifer/status', 10)
    status = {'verbunden': True, 'freigegeben': True, 'referenziert': True, 'haelt': True, 'verloren': False}
    ende = time.monotonic() + 5.0
    while not g.greifer.da and time.monotonic() < ende:
        sender.publish(String(data=json.dumps(status)))
        rclpy.spin_once(g.node, timeout_sec=0.05)
    assert g.greifer.bereit and g.greifer.haelt and not g.greifer.verloren
    for fehlt in ('verbunden', 'freigegeben', 'referenziert'):
        g.greifer.status = status | {fehlt: False}
        assert not g.greifer.bereit
    g.greifer.status, g.greifer.gehoert = status, time.monotonic() - 10.0
    assert not g.greifer.da, 'er schweigt seit 10 s'
