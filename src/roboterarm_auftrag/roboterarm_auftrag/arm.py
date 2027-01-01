"""Der Arm nimmt Aufträge an, Knoten `arm_auftrag` (Aktionen) und `arm_arbeit` (contracts/auftrag.md).

    ros2 run roboterarm_auftrag arm

Er braucht MoveIt, den Wächter, den Bahnregler, den Greifer, das Tiefenbild der Handkamera und die gemessene Fläche des
Roboters. Er gibt nichts frei: Ohne arm/freigeben und greifer/freigeben durch eine Person lehnt er jeden Auftrag ab.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from roboterarm_nachmessen import kuenstlich
from roboterarm_nachmessen.ablauf import Looker
from roboterarm_planning.planer import Planer

from .annahme import Annahme
from .arbeit import Arbeit
from .gedaechtnis import Gedaechtnis, standarddatei


class Arm:
    def __init__(self, **node_options):
        self.node = Node('arm_arbeit', **node_options)
        hub = float(self.node.declare_parameter('hub', 0.0).value)      # m, so weit ist der Hub abgesenkt
        self.arbeit = None
        self.annahme = Annahme(self.lage, **node_options)
        datei = self.node.declare_parameter('gehalten_datei', 'auto').value     # was der Greifer hält. Leer: nicht aufschreiben
        merkt = Gedaechtnis(standarddatei(self.node.get_fully_qualified_name()) if datei == 'auto' else datei or None,
                            self.node.get_logger().error)
        self.arbeit = Arbeit(Looker(self.node, Planer(self.node), kuenstlich.World(hub=hub)), self.annahme.schritt, gedaechtnis=merkt)
        self.arbeit.vorbereiten()
        self.fahren = None                                      # was zuletzt auf arm/auftrag stand
        self.node.get_logger().info('bereit für Aufträge')

    def lage(self):
        if self.arbeit is None:
            return 0, False, ''
        return self.arbeit.lage()

    def laufen(self):
        while rclpy.ok():
            auftrag = self.annahme.naechster()
            if auftrag is None:
                rclpy.spin_once(self.node, timeout_sec=0.02)
                self.arbeit.nachsehen()
                if (fahren := self.lage()[0]) != self.fahren:   # der Roboter soll nicht erst mit der nächsten Runde anhalten
                    self.fahren = fahren
                    self.annahme.melden()
            else:
                self.annahme.fertig(auftrag, self.arbeit.ausfuehren(auftrag.art, auftrag.ziel, auftrag.abbruch.is_set))


def main(args=None):
    rclpy.init(args=args)
    arm = None
    try:
        arm = Arm()
        arm.laufen()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if arm is not None:
            arm.annahme.schliessen()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
