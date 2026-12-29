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


class Arm:
    def __init__(self, **node_options):
        self.node = Node('arm_arbeit', **node_options)
        hub = float(self.node.declare_parameter('hub', 0.0).value)      # m, so weit ist der Hub abgesenkt
        self.arbeit = None
        self.annahme = Annahme(self.lage, **node_options)
        self.arbeit = Arbeit(Looker(self.node, Planer(self.node), kuenstlich.World(hub=hub)), self.annahme.schritt)
        self.arbeit.vorbereiten()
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
