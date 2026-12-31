"""Der Greifer für ein Programm, das den Arm fährt: greifen, öffnen, nachsehen (contracts/zustaende.md, Abschnitt Greifer). Braucht ROS."""
import json
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from roboterarm_planning.griff import GANZ_OFFEN
from std_msgs.msg import String

GEGRIFFEN, LEER, KLEMMT = 'gegriffen', 'leer', 'klemmt'
VERSUCHE = 3                    # so oft kommt derselbe Befehl höchstens, wenn nur die Verbindung zum Servo kurz weg war
GEDULD_S = 7.0                  # so lange wartet er auf ihn. Nach 5 s gibt ihn ohnehin nur eine Person neu frei (greifer.yaml, weiter_s)


class Greifer:
    def __init__(self, node, warten):
        """warten(s) dreht den Knoten. Ein Abbruch darf dabei herauskommen, die Finger fahren dann noch zu Ende."""
        self.warten, self.status, self.gehoert, self.log, self.weit = warten, {}, None, node.get_logger(), None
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

    def _noch_einmal(self):
        """Endete die letzte Fahrt nur, weil die Verbindung zum Servo kurz weg war, und ist er wieder bereit? Wartet darauf.

        Er steht dann still und nimmt denselben Befehl noch einmal (contracts/zustaende.md). Sein Moment war nie aus, hier gibt also
        niemand etwas neu frei. War er zu lange weg, ist er nicht mehr freigegeben, und eine Person sieht nach.
        """
        seit = time.monotonic()
        while time.monotonic() < seit + GEDULD_S:
            self.warten(0.05)
            if self.gehoert is not None and self.gehoert > seit and self.status.get('verbunden') is True:
                nochmal = self.bereit and self.status.get('wiederholen') is True
                if nochmal:
                    self.log.warning('Die Verbindung zum Greifer war kurz weg. Der Befehl kommt noch einmal.')
                return nochmal
        return False

    def oeffnen(self, oeffnung):
        self.weit = min(oeffnung, GANZ_OFFEN)
        for _ in range(VERSUCHE):
            status, _ = self.fahren(self.weit, 0.0)
            if status in (GoalStatus.STATUS_SUCCEEDED, None) or not self._noch_einmal():
                break
        return status == GoalStatus.STATUS_SUCCEEDED

    def greifen(self, breite, kraft):
        """(gegriffen, leer oder klemmt, Öffnung in m, Kraft in N)"""
        for _ in range(VERSUCHE):
            status, ergebnis = self.fahren(breite, kraft)
            if ergebnis is None:
                return KLEMMT, 0.0, 0.0
            if status == GoalStatus.STATUS_SUCCEEDED and ergebnis.stalled:
                return GEGRIFFEN, ergebnis.position, ergebnis.effort
            if ergebnis.reached_goal:
                return LEER, ergebnis.position, ergebnis.effort
            # Vor dem zweiten Versuch wieder auf: Er steht vielleicht schon am Gegenstand, und „enger als jetzt“ hieße dann nicht greifen.
            if self.weit is None or not self._noch_einmal() or not self.oeffnen(self.weit):
                break
        return KLEMMT, ergebnis.position, ergebnis.effort
