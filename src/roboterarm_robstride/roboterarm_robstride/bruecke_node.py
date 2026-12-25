"""Knoten usb_bruecke: verbindet die Motoren über das USB-Board von RobStride mit dem Treiber des Arms.

  to_can_bus        Thema can_msgs/Frame: geht an das Board. Im Betrieb schreibt hier nur der Wächter
  from_can_bus      Thema can_msgs/Frame: was vom Bus kommt
  arm/usb_bruecke   Thema std_msgs/String, JSON, gehalten, jede halbe Sekunde: verbunden, nur_lesen, einwand, gesendet,
                    empfangen, verworfen, ersetzt (wartende Sollwerte durch neuere), ohne_antwort, gebremst (Sollwerte,
                    die nach einer Lücke zu weit weg waren), antwort_ms (Senden bis Antwort), alter_ms (größtes Alter
                    eines Rahmens, als er hier ankam)

Sie gibt nichts frei und schickt von sich aus nichts. Vorgabe ist nur_lesen: Dann gehen nur Leseanfragen zu den Motoren.
Schreibt noch ein Programm an den Bus, zum Beispiel eine Simulation nebenher, geht nichts mehr zu den Motoren, bis es
beendet ist. Sie halten solange ihren letzten Sollwert.

Parameter geraet: zum Beispiel /dev/ttyUSB0. Leer: das eine Board mit passendem Chip.
"""
import json
import os
import threading
import time
from collections import Counter

import rclpy
from can_msgs.msg import Frame as CanFrame
from rcl_interfaces.msg import ParameterDescriptor
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from . import joints, netz, usb_board
from .anschluss import BOARD_CHIPS, Anschluss, suche
from .bruecke import Bruecke
from .can_topics import from_msg, to_msg

SCHREIBFRIST = 0.02     # nimmt das Board so lange nichts an, gilt es als abgerissen, s
# Wer an den Bus schreiben darf, jeder einmal. to_can_bus gilt nur, wenn mehr als Leseanfragen durchgehen.
# Auf from_can_bus antwortet der Wächter dem Treiber nur auf die Frage nach der Überwachung.
SENDER = {'from_can_bus': ('usb_bruecke', 'arm_waechter_weiterleitung'),
          'to_can_bus': ('arm_waechter', 'arm_waechter_weiterleitung')}
WAECHTER = ('arm_waechter', 'arm_waechter_weiterleitung')      # seine beiden Knoten, ein einziges Programm
# Nach der Wanduhr, wie der Wächter und aus demselben Grund, siehe waechter_node.py.
WANDUHR = [Parameter('use_sim_time', Parameter.Type.BOOL, False)]


class BrueckeNode(Node):
    def __init__(self, parameter_overrides=(), **kwargs):
        super().__init__('usb_bruecke', parameter_overrides=[*parameter_overrides, *WANDUHR], **kwargs)
        fest = ParameterDescriptor(read_only=True)
        self.declare_parameter('geraet', '', fest)
        self.declare_parameter('nur_lesen', True, fest)
        self.declare_parameter('vorrang', 50)                       # SCHED_FIFO, wie beim Wächter
        self.alter_ms = 0.0
        self.bruecke = Bruecke(self.oeffnen, self.melden, self.get_parameter('nur_lesen').value,
                               uebersetzung={j.can_id: j.gear_ratio for j in joints.load().joints})
        self.vom_bus = self.create_publisher(CanFrame, 'from_can_bus', 200)
        self.status = self.create_publisher(String, 'arm/usb_bruecke',
                                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(CanFrame, 'to_can_bus', self.on_frame, 200)
        self.create_timer(0.5, self.on_timer)
        self.get_logger().info('Brücke zum USB-Board gestartet. ' + (
            'Sie lässt nur Leseanfragen durch.' if self.bruecke.nur_lesen else
            'Freigabebefehle und Sollwerte gehen durch, davor steht der Wächter.'))

    def oeffnen(self):
        geraet = self.get_parameter('geraet').value or suche(BOARD_CHIPS, 'RobStride-Board', wahl='geraet:=')
        return Anschluss(geraet, usb_board.BAUD, SCHREIBFRIST)

    def melden(self, text, gut):
        # je Stufe eine eigene Zeile, siehe waechter_node.py
        if gut:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)

    def on_frame(self, msg):
        rahmen = from_msg(msg)
        if rahmen is None:
            return
        alter = 1000.0 * (time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9)
        if self.bruecke.senden(rahmen) and alter < 60_000.0:        # sonst Simulationszeit, das ist kein Alter
            self.alter_ms = max(self.alter_ms, alter)

    def fremde(self):
        """Programme, die außer den vorgesehenen an den Bus schreiben, oder ein vorgesehenes zum zweiten Mal."""
        zuviel = Counter()
        for thema, erlaubt in SENDER.items():
            if thema == 'from_can_bus' or not self.bruecke.nur_lesen:
                zuviel += Counter(e.node_name for e in self.get_publishers_info_by_topic(thema)) - Counter(erlaubt)
        del zuviel['_NODE_NAME_UNKNOWN_']                           # gerade erst entdeckt, beim nächsten Mal bekannt
        # Startet der Wächter nach einem Absturz neu, sieht DDS den alten noch bis zu 20 s. So lange ließe sich ein Arm, der
        # noch hält, nicht absenken. Läuft auf diesem Rechner nur ein Wächter, ist es der neue, und er darf sofort schreiben.
        if any(zuviel[name] for name in WAECHTER) and not netz.offen() and \
                netz.laufen('waechter', self.context.get_domain_id()) == 1:
            for name in WAECHTER:
                del zuviel[name]
        return sorted(zuviel)

    def on_timer(self):
        fremde = self.fremde()
        einwand = f'An den Bus schreibt noch ein Programm: {", ".join(fremde)}. Läuft nebenher eine Simulation? ' \
                  'Bis es beendet ist, geht nichts zu den Motoren.' if fremde else None
        if einwand != self.bruecke.einwand:
            self.bruecke.sperren(einwand)
            self.melden(einwand or 'Kein anderes Programm schreibt mehr an den Bus. Die Brücke arbeitet wieder.',
                        einwand is None)
        self.status.publish(String(data=json.dumps({**self.bruecke.zustand(), 'alter_ms': round(self.alter_ms, 2)})))
        self.alter_ms = 0.0

    def lies(self):
        """Alles vom Board auf from_can_bus."""
        for rahmen in self.bruecke.empfangen():
            self.vom_bus.publish(to_msg(rahmen, self.get_clock().now().to_msg()))

    def schleife(self, schritt):
        """Läuft in einem eigenen Thread. Endet er, endet auch die Brücke."""
        self.mit_vorrang()
        try:
            while rclpy.ok():
                schritt()
        except RCLError:
            if rclpy.ok():                                          # sonst wurde nur beendet, während noch etwas kam
                raise
        finally:
            rclpy.try_shutdown()

    def mit_vorrang(self):
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(self.get_parameter('vorrang').value))
        except (OSError, AttributeError) as e:
            self.get_logger().warning(f'kein Echtzeit-Vorrang für die Brücke: {e}')


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    node = BrueckeNode()
    faeden = [threading.Thread(target=node.schleife, args=(schritt,), daemon=True)
              for schritt in (node.lies, node.bruecke.weitergeben)]
    for faden in faeden:
        faden.start()
    node.mit_vorrang()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass                    # beendet durch Strg+C oder durch die Startdatei
    finally:
        rclpy.try_shutdown()
        for faden in faeden:
            faden.join(1.0)


if __name__ == '__main__':
    main()
