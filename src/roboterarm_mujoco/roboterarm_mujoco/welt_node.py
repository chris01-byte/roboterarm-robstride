"""Arm, Greifer, Tisch und Gegenstände in einem MuJoCo-Modell, für die Startdateien mit physik:=mujoco (M3).

Zwei Prozesse können sich kein Modell teilen. Deshalb laufen hier zwei Knoten in einem Programm. Sie heißen
wie vorher und haben dieselben Themen, Dienste und Parameter:

  roboterarm_attrappe   die Motor-Attrappe am Bus (roboterarm_sim). Im Gleichtakt gibt sie die Uhr vor.
  greifer_attrappe      der Servo am Pseudo-Terminal und sim/gegenstaende*, sim/greifer (roboterarm_greifer)

Anders als mit den Attrappen:

  - Die Mechanik des Greifers rechnet im Takt des Arms, auch im Gleichtakt. Der Servo antwortet weiter sofort.
  - Wo der Greifpunkt ist, weiß die Physik selbst, nicht über sim/joint_states.
  - Der Greifer sendet nichts auf sim/nutzlast. Der Gegenstand hängt wirklich an den Fingern und zählte sonst
    doppelt. Sendet jemand anderes darauf, wirkt es wie bisher.
  - sim/gegenstaende_lage ist neu: [Art, Name, x, y, z, qx, qy, qz, qw, Zustand], die Mitte jedes Gegenstands im
    Rahmen arm_base_link. sim/gegenstaende kann nicht ausdrücken, dass etwas gekippt ist.
  - sim/stoesse ist neu: [Teil des Arms, worauf, Anzahl, größte Kraft N, zuletzt bei s], sobald der Arm Tisch,
    Körper oder sich selbst berührt. Beim ersten Mal kommt eine Warnung.

Gestartet wird es über das Programm welt_mujoco, siehe attrappe_mujoco.py.
"""
import dataclasses
import json
import threading

from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from roboterarm_greifer.attrappe_node import LATCHED, GreiferAttrappeNode
from roboterarm_planning import szene as planung
from roboterarm_sim import fake_bus_node
from std_msgs.msg import String

from .bus_node import MujocoBusNode
from .greifer import MujocoWelt, ServoAnschluss


class GreiferSeite(GreiferAttrappeNode):
    """Der Knoten der Greifer-Attrappe vor der Welt aus MuJoCo. Er rechnet nichts, das macht WeltNode."""

    NUTZLAST_MELDEN = False

    def __init__(self, welt, sperre):
        self._physik = welt, sperre                 # vor super(): das ruft mechanik()
        super().__init__()
        self.lagen = self.create_publisher(String, 'sim/gegenstaende_lage', LATCHED)
        self.stoesse, self._gemeldet = self.create_publisher(String, 'sim/stoesse', LATCHED), None

    def mechanik(self, cfg, geraet):
        self.welt, sperre = self._physik
        if cfg != self.welt.greifer_cfg:
            raise RuntimeError('config_file: Die Welt aus MuJoCo rechnet mit der greifer.yaml des Pakets')
        self.greifer = self.welt.greifer
        self.fake = ServoAnschluss(self.greifer, sperre, link=geraet)

    def on_place(self, msg):
        try:
            super().on_place(msg)
        except (KeyError, ValueError) as fehler:    # unbekannte Art oder mehr, als das Modell Plätze hat
            self.get_logger().error(f'sim/gegenstaende_setzen abgelehnt: {fehler}')

    def publish(self):
        with self.fake.lock:
            lagen = self.welt.lagen() if self.welt.changed else None
            stoesse = [[*paar, n, round(kraft, 1), round(zeit, 2)] for paar, (n, kraft, zeit) in self.welt.stoesse.items()]
        super().publish()
        if stoesse != self._gemeldet:
            bekannt = {tuple(s[:2]) for s in self._gemeldet or ()}
            for teil, worauf, _n, kraft, zeit in stoesse:
                if (teil, worauf) not in bekannt:
                    self.get_logger().warning(f'Stoß: {teil} an {worauf} mit {kraft:.0f} N bei {zeit:.2f} s')
            self._gemeldet = stoesse
            self.stoesse.publish(String(data=json.dumps(stoesse)))
        if lagen is not None:
            self.lagen.publish(String(data=json.dumps(lagen)))


class WeltNode(MujocoBusNode):
    """Die Motor-Attrappe mit der ganzen Welt dahinter. Den Greiferknoten bringt sie im selben Prozess mit."""

    INHALT = 'Arm, Greifer, Tisch, Körper und Gegenstände'
    ANSICHT = {'blick': (0.30, 0.0, -0.22), 'abstand': 1.35, 'azimut': 145.0, 'hoehe': -20.0, 'kraefte': True}

    def ARM(self, config, urdf_xml, sim, start):
        """Statt der Armklasse: die ganze Welt. tisch:=false lässt den Tisch weg, wie bei der Prüfszene der Planung."""
        self.declare_parameter('tisch', True)
        szene = planung.load()
        if not self.get_parameter('tisch').value:
            szene = dataclasses.replace(szene, obstacles=tuple(b for b in szene.obstacles if b.name != 'tisch'))
            self.get_logger().info('ohne Tisch')
        return MujocoWelt(config, urdf_xml, sim, start, szene=szene)

    def __init__(self):
        super().__init__()
        self.greifer_seite = GreiferSeite(self.arm, self.lock)
        self._ausfuehrer = SingleThreadedExecutor()
        self._ausfuehrer.add_node(self.greifer_seite)
        self._faden = threading.Thread(target=self._drehen, daemon=True, name='greifer')
        self._faden.start()

    def _drehen(self):
        try:
            self._ausfuehrer.spin()
        except (ExternalShutdownException, RCLError):
            pass                                    # Herunterfahren

    def ansicht_texte(self):
        links, rechts = super().ansicht_texte()
        greifer, haelt = self.arm.greifer, self.arm.held
        return links + '\nBacken\nKraft je Finger\nHaelt', '\n'.join([
            rechts, f'{1000 * max(greifer.opening(), 0.0):.1f} mm', f'{greifer.finger_force():.1f} N', haelt or '-'])

    def destroy_node(self):
        self._ausfuehrer.shutdown(timeout_sec=1.0)
        self._faden.join(timeout=2.0)
        self.greifer_seite.close()                  # nimmt auch den Pfad des Pseudo-Terminals weg
        self.greifer_seite.destroy_node()
        super().destroy_node()


def main():
    fake_bus_node.main(WeltNode)
