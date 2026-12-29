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


@pytest.fixture
def g():
    """Greifer und ein Treiber, der so antwortet, wie antwort es sagt: (gelungen, gestoppt, angekommen) oder None: abgelehnt."""
    node = rclpy.create_node('greifer_pruefung')
    welt = SimpleNamespace(antwort=(True, True, False), ziele=[], node=node)

    def ausfuehren(griff):
        welt.ziele.append((griff.request.command.position, griff.request.command.max_effort))
        gelungen, gestoppt, da = welt.antwort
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
