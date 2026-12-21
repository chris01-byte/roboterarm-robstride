"""Uhr für Prüfskripte: im Gleichtakt der Simulationszeit folgen, sonst der Wanduhr.

Im Gleichtakt gibt die Motor-Attrappe die Zeit auf /clock vor (siehe takt.py). Ein Skript, das nach
der Wanduhr wartet, sähe je nach Last mal mehr, mal weniger Simulationszeit vergehen: Eine Fahrt von 8 s
dauert auf einem ausgelasteten Rechner länger als 8 s Wanduhr, ein Busaussetzer von 0,3 s Wanduhr wäre
in der Simulation kürzer. Deshalb warten die Skripte in der Uhr ihres Knotens.

    from roboterarm_sim import uhr
    uhr.folge_simulationsuhr(node)       # einmal, nachdem der Knoten seine Abos angelegt hat
    uhr.warte(node, 2.0)                 # 2 s in der Uhr des Knotens, den Knoten dabei drehen
    frist = uhr.Frist(node, 11.0)
    while frist.laeuft():
        uhr.warte(node, 0.05)

Bleibt die Uhr stehen, etwa weil die Attrappe abgestürzt ist, endet jedes Warten nach einer Grenze in
Wanduhr: 10-mal die Wartezeit plus 10 s.
"""
import time

import rclpy
from rclpy.parameter import Parameter


def folge_simulationsuhr(node, warte_s=5.0):
    """Wird /clock gesendet, läuft der Knoten ab jetzt mit use_sim_time. Gibt zurück, ob das so ist."""
    ende = time.monotonic() + warte_s
    while time.monotonic() < ende:
        if node.count_publishers('/clock') > 0:
            node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
            bis = time.monotonic() + warte_s
            while node.get_clock().now().nanoseconds == 0 and time.monotonic() < bis:
                rclpy.spin_once(node, timeout_sec=0.05)
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return False


def jetzt(node):
    """Zeit des Knotens in s: im Gleichtakt Simulationszeit, sonst Wanduhr."""
    return node.get_clock().now().nanoseconds * 1e-9


def _grenze(sekunden, wand_max_s):
    return time.monotonic() + (wand_max_s if wand_max_s is not None else 10.0 * sekunden + 10.0)


class Frist:
    """Eine Zeitspanne in der Uhr des Knotens, mit Grenze in Wanduhr für den Fall, dass die Uhr steht."""

    def __init__(self, node, sekunden, wand_max_s=None):
        self.node = node
        self.ende = jetzt(node) + sekunden
        self.wand_ende = _grenze(sekunden, wand_max_s)

    def laeuft(self):
        return jetzt(self.node) < self.ende and time.monotonic() < self.wand_ende


def warte(node, sekunden, wand_max_s=None):
    """sekunden in der Uhr des Knotens abwarten und den Knoten dabei drehen."""
    frist = Frist(node, sekunden, wand_max_s)
    while frist.laeuft():
        rclpy.spin_once(node, timeout_sec=0.02)
