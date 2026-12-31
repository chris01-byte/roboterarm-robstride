"""Der Greifer für ein Programm, das den Arm fährt: greifen, öffnen, nachsehen (contracts/zustaende.md, Abschnitt Greifer). Braucht ROS."""
import json
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from roboterarm_planning.griff import GANZ_OFFEN
from std_msgs.msg import String

GEGRIFFEN, LEER, KLEMMT = 'gegriffen', 'leer', 'klemmt'


class Greifer:
    def __init__(self, node, warten):
        """warten(s) dreht den Knoten. Ein Abbruch darf dabei herauskommen, die Finger fahren dann noch zu Ende."""
        self.warten, self.status, self.gehoert = warten, {}, None
        node.create_subscription(String, 'greifer/status', self._status, 10)
        self.aktion = ActionClient(node, GripperCommand, 'greifer/greifen')

    def _status(self, msg):
        self.status, self.gehoert = json.loads(msg.data), time.monotonic()

    @property
    def da(self):
        """Hat er sich in den letzten Sekunden gemeldet, und antwortet sein Servo? Während einer Fahrt schweigt er."""
        return self.gehoert is not None and time.monotonic() - self.gehoert < 3.0 and self.status.get('verbunden') is True

    @property
    def bereit(self):
        return self.da and self.status.get('freigegeben') is True and self.status.get('referenziert') is True

    @property
    def haelt(self):
        return self.status.get('haelt') is True

    @property
    def verloren(self):
        return self.status.get('verloren') is True

    def fahren(self, oeffnung, kraft, frist_s=40.0):
        """(Status, Ergebnis) der Aktion, (None, None), wenn niemand antwortet. Nichts bricht sie ab: Sie endet in wenigen Sekunden."""
        if not self.aktion.wait_for_server(timeout_sec=5.0):
            return None, None
        ziel = GripperCommand.Goal()
        ziel.command.position, ziel.command.max_effort = float(oeffnung), float(kraft)
        gesendet, ende = self.aktion.send_goal_async(ziel), time.monotonic() + frist_s
        fertig = None
        while time.monotonic() < ende:
            self.warten(0.02)
            if fertig is None and gesendet.done():
                if not gesendet.result().accepted:
                    return None, None
                fertig = gesendet.result().get_result_async()
            if fertig is not None and fertig.done():
                return fertig.result().status, fertig.result().result
        return None, None

    def oeffnen(self, oeffnung):
        status, _ = self.fahren(min(oeffnung, GANZ_OFFEN), 0.0)
        return status == GoalStatus.STATUS_SUCCEEDED

    def greifen(self, breite, kraft):
        """(gegriffen, leer oder klemmt, Öffnung in m, Kraft in N)"""
        status, ergebnis = self.fahren(breite, kraft)
        if ergebnis is None:
            return KLEMMT, 0.0, 0.0
        if status == GoalStatus.STATUS_SUCCEEDED and ergebnis.stalled:
            return GEGRIFFEN, ergebnis.position, ergebnis.effort
        return (LEER if ergebnis.reached_goal else KLEMMT), ergebnis.position, ergebnis.effort
