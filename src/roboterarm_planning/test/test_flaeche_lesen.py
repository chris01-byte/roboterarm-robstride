"""Der Arm fragt den Roboter nach der Fläche (contracts/flaeche.md). Braucht ROS, aber keine Simulation."""
import itertools
import math

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Point32, PolygonStamped, PoseWithCovarianceStamped  # noqa: E402
from rclpy.duration import Duration  # noqa: E402

from roboterarm_planning.flaeche import ANZAHL, Unbrauchbar  # noqa: E402
from roboterarm_planning.flaeche_lesen import RAHMEN, THEMA, THEMA_PLATZ, Flaechenleser, werte  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.create_node('pruefer_flaeche')
    yield n
    n.destroy_node()
    rclpy.shutdown()


def nachricht(node, x=0.41, y=0.0, z=0.91, grad=-2.0, alt_s=0.0, rahmen=RAHMEN, fehler=(0.004, 0.012, 0.001)):
    m = PoseWithCovarianceStamped()
    m.header.frame_id, m.header.stamp = rahmen, (node.get_clock().now() - Duration(seconds=alt_s)).to_msg()
    m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = x, y, z
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(math.radians(grad) / 2), math.cos(math.radians(grad) / 2)
    for i, s in zip((0, 35, 14), fehler):
        m.pose.covariance[i] = s * s
    return m


def platz(node, links=0.70, rechts=-0.52, alt_s=0.0, rahmen=RAHMEN):
    m = PolygonStamped()
    m.header.frame_id, m.header.stamp = rahmen, (node.get_clock().now() - Duration(seconds=alt_s)).to_msg()
    m.polygon.points = [Point32(x=x, y=y) for x, y in ((-0.4, links), (0.4, links), (0.4, rechts), (-0.4, rechts))]
    return m


def senden(node, neben=({},), **wie):
    """Ein Roboter, der fünfzigmal je Sekunde misst, aber nur, wenn jemand zuhört. neben: reihum, was neben ihm frei ist."""
    pub = node.create_publisher(PoseWithCovarianceStamped, THEMA, 5)
    node.create_timer(0.02, lambda: pub.get_subscription_count() and pub.publish(nachricht(node, **wie)))
    if neben:
        reihum, seite = itertools.cycle(neben), node.create_publisher(PolygonStamped, THEMA_PLATZ, 5)
        node.create_timer(0.02, lambda: seite.get_subscription_count() and seite.publish(platz(node, **next(reihum))))
    return pub


def warte(node):
    return lambda s: rclpy.spin_once(node, timeout_sec=s)


def test_it_asks_and_stops_listening_afterwards(node):
    pub = senden(node)
    f = Flaechenleser(node).messen(warte(node))
    assert (f.abstand, f.hoehe) == pytest.approx((0.41, 0.91)) and math.degrees(f.drehung) == pytest.approx(-2.0)
    assert f.fehler == pytest.approx((0.004, 0.012, 0.001)) and f.platz == pytest.approx((0.70, -0.52, -0.40))
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.02)
    assert pub.get_subscription_count() == 0, 'der L2 rechnet nur, solange jemand zuhört'


def test_what_was_measured_before_the_question_does_not_count(node):
    """Es könnte noch aus der Fahrt stammen."""
    senden(node, alt_s=5.0)
    with pytest.raises(Unbrauchbar, match='misst keine Fläche'):
        Flaechenleser(node).messen(warte(node), frist_s=0.6)


def test_nobody_answers(node):
    with pytest.raises(Unbrauchbar, match='misst keine Fläche'):
        Flaechenleser(node).messen(warte(node), frist_s=0.3)


def test_the_wrong_frame_is_named(node):
    senden(node, rahmen='l2_link')
    with pytest.raises(Unbrauchbar, match='l2_link statt base_footprint'):
        Flaechenleser(node).messen(warte(node), frist_s=0.6)


def test_without_its_accuracy_a_measurement_is_no_good(node):
    senden(node, fehler=(0.0, 0.0, 0.0))
    with pytest.raises(Unbrauchbar, match='wie genau'):
        Flaechenleser(node).messen(warte(node))


@pytest.mark.parametrize('grad', [0.0, 6.0, -9.0])
def test_any_point_of_the_edge_will_do(node, grad):
    """Ein anderer Sensor nennt vielleicht einen Punkt neben der Mittellinie. Dieselbe Kante gibt denselben Abstand."""
    w = math.radians(grad)
    for entlang in (-0.3, 0.0, 0.4):
        punkt = nachricht(node, x=0.41 - entlang * math.sin(w), y=entlang * math.cos(w), grad=grad)
        abstand, drehung, hoehe, _ = werte(punkt)
        assert (abstand, drehung, hoehe) == pytest.approx((0.41, w, 0.91))
    assert ANZAHL == 5


def test_the_narrowest_room_beside_the_robot_counts(node):
    senden(node, neben=[{}, {'links': 0.66}, {'rechts': -0.47}])
    assert Flaechenleser(node).messen(warte(node)).platz == pytest.approx((0.66, -0.47, -0.40))


@pytest.mark.parametrize('neben', [(), [{'alt_s': 5.0}]])
def test_a_robot_that_says_nothing_about_the_room_beside_it_has_none(node, neben):
    """Eine offene Schranktür daneben träfe der Arm fast immer."""
    senden(node, neben=neben)
    with pytest.raises(Unbrauchbar, match='wie viel Platz neben ihm'):
        Flaechenleser(node).messen(warte(node), frist_s=0.8)


def test_after_driving_back_the_edge_is_enough(node):
    """Dann sagt der L2 zum Platz nichts mehr, und ein Arm mit einem Gegenstand davor darf nicht stehen bleiben."""
    senden(node, neben=())
    f = Flaechenleser(node).messen(warte(node), frist_s=0.8, platz=False)
    assert (f.abstand, f.hoehe) == pytest.approx((0.41, 0.91)) and f.platz is None
    with pytest.raises(Unbrauchbar, match='misst keine Fläche'):
        Flaechenleser(rclpy.create_node('niemand')).messen(warte(node), frist_s=0.0, platz=False)


def test_the_room_in_the_wrong_frame_is_named(node):
    senden(node, neben=[{'rahmen': 'l2_link'}])
    with pytest.raises(Unbrauchbar, match='l2_link statt base_footprint'):
        Flaechenleser(node).messen(warte(node), frist_s=0.8)
