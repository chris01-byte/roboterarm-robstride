"""Holt die gemessene Abstellfläche vom Roboter (contracts/flaeche.md). Braucht ROS."""
import math
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time

from . import flaeche

THEMA = 'flaeche/kante'         # HomeMy: umgeleitet von l2/table_edge
RAHMEN = 'base_footprint'       # derselbe wie im Körpermodell


def werte(msg):
    """(abstand, drehung, hoehe, fehler) aus einer Nachricht."""
    p, q, c = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
    drehung = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    fehler = tuple(math.sqrt(c[i]) if c[i] > 0 else math.nan for i in (0, 35, 14))      # x, Drehung um z, z
    return p.x + p.y * math.tan(drehung), drehung, p.z, fehler      # wo die Kante die Mittellinie trifft


class Flaechenleser:
    """Hört nur zu, solange der Arm fragt: Der Roboter misst nur, wenn jemand zuhört, und das kostet Rechenzeit."""

    def __init__(self, node, thema=THEMA, rahmen=RAHMEN):
        self.node, self.thema, self.rahmen = node, thema, rahmen

    def messen(self, warte, frist_s=6.0):
        """Fläche vor dem stehenden Roboter, sonst flaeche.Unbrauchbar mit dem Grund. warte(s) dreht den Knoten.

        Es zählen nur Messungen, die nach dieser Frage begannen: Eine ältere stammt vielleicht noch aus der Fahrt.
        """
        beginn, messungen, fremd = self.node.get_clock().now().nanoseconds, [], set()

        def neu(msg):
            if msg.header.frame_id != self.rahmen:
                fremd.add(msg.header.frame_id)
            elif Time.from_msg(msg.header.stamp).nanoseconds >= beginn:
                messungen.append(werte(msg))
        abo = self.node.create_subscription(PoseWithCovarianceStamped, self.thema, neu, 10)
        try:
            ende = time.monotonic() + frist_s
            while len(messungen) < flaeche.ANZAHL and time.monotonic() < ende:
                warte(0.05)
        finally:
            self.node.destroy_subscription(abo)
        if fremd and not messungen:
            raise flaeche.Unbrauchbar(f'Die Fläche kommt im Rahmen {", ".join(sorted(fremd))} statt {self.rahmen}.')
        return flaeche.aus_messungen(messungen)
