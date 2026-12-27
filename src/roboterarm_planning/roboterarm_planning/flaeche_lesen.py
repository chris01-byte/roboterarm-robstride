"""Holt die gemessene Abstellfläche vom Roboter (contracts/flaeche.md). Braucht ROS."""
import math
import time
from dataclasses import replace

from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped
from rclpy.time import Time

from . import flaeche
from .flaeche import RAHMEN

THEMA = 'flaeche/kante'         # HomeMy: umgeleitet von l2/table_edge
THEMA_PLATZ = 'flaeche/platz'


def werte(msg):
    """(abstand, drehung, hoehe, fehler) aus einer Nachricht."""
    p, q, c = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
    drehung = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
    fehler = tuple(math.sqrt(c[i]) if c[i] > 0 else math.nan for i in (0, 35, 14))      # x, Drehung um z, z
    return p.x + p.y * math.tan(drehung), drehung, p.z, fehler      # wo die Kante die Mittellinie trifft


def ecken(msg):
    """[(x, y)] der Ecken des freien Platzes aus einer Nachricht."""
    return [(p.x, p.y) for p in msg.polygon.points]


class Flaechenleser:
    """Hört nur zu, solange der Arm fragt: Der Roboter misst nur, wenn jemand zuhört, und das kostet Rechenzeit."""

    def __init__(self, node, thema=THEMA, rahmen=RAHMEN):
        self.node, self.thema, self.rahmen = node, thema, rahmen

    def messen(self, warte, frist_s=6.0):
        """Fläche vor dem stehenden Roboter, sonst flaeche.Unbrauchbar mit dem Grund. warte(s) dreht den Knoten.

        Es zählen nur Messungen, die nach dieser Frage begannen: Eine ältere stammt vielleicht noch aus der Fahrt. Der Arm
        fragt, solange er hängt: Vor dem Roboter würde er selbst verdecken, was neben ihm steht.
        """
        beginn, messungen, plaetze, fremd = self.node.get_clock().now().nanoseconds, [], [], set()

        def sammeln(liste, lesen):
            def neu(msg):
                if msg.header.frame_id != self.rahmen:
                    fremd.add(msg.header.frame_id)
                elif Time.from_msg(msg.header.stamp).nanoseconds >= beginn:
                    liste.append(lesen(msg))
            return neu
        abos = [self.node.create_subscription(PoseWithCovarianceStamped, self.thema, sammeln(messungen, werte), 10),
                self.node.create_subscription(PolygonStamped, THEMA_PLATZ, sammeln(plaetze, ecken), 10)]
        try:
            ende = time.monotonic() + frist_s
            while (len(messungen) < flaeche.ANZAHL or len(plaetze) < flaeche.PLATZ_ANZAHL) and time.monotonic() < ende:
                warte(0.05)
        finally:
            for abo in abos:
                self.node.destroy_subscription(abo)
        if fremd and not (messungen and plaetze):
            raise flaeche.Unbrauchbar(f'Die Fläche kommt im Rahmen {", ".join(sorted(fremd))} statt {self.rahmen}.')
        return replace(flaeche.aus_messungen(messungen), platz=flaeche.platz_aus(plaetze))
