"""Motor-Attrappe am Bus: verhält sich wie die sechs RobStride-Motoren des Arms.

Nimmt CAN-Nachrichten vom Thema to_can_bus und antwortet auf from_can_bus,
genau dort, wo sonst die Brücke zum echten Bus sitzt. Dahinter rechnet ein
einfaches Armmodell mit Schwerkraft, Reibung und Anschlägen.

Prüfstand, alles unter sim/:
  sim/joint_states   wahre Gelenkwinkel der Attrappe
  sim/zustand        Betriebsart und Momentgrenze je Motor, gezählte Nachrichten, wie alt die Rahmen ankommen und die
                     höchste Drehzahl eines Gelenks seit der letzten Meldung (schnellste, rad/s), als JSON
  sim/strom          Dienst: Motorstrom ein oder aus (std_srvs/SetBool)
  sim/bus            Dienst: Busleitung verbunden oder getrennt (std_srvs/SetBool)
  sim/werkszaehlung  Dienst: Ab dem nächsten Einschalten zählen die Motoren von 0 bis 360° wie ab Werk (true)
                     oder von -180 bis 180° wie am eingerichteten Arm (false) (std_srvs/SetBool)
  sim/nutzlast       Thema: Masse am Greifpunkt in kg (std_msgs/Float64)
  sim/temperatur     Thema: So warm melden sich alle Motoren, in °C (std_msgs/Float64)
  sim/spannung       Thema: So viel Volt messen alle Motoren an ihren Klemmen (std_msgs/Float64). Ausgehen sie davon nicht,
                     dafür gibt es sim/strom
  sim/motorfehler    Thema: Dieses Gelenk schaltet seinen Motor wegen eines Fehlers ab, leer löscht alle Fehler
                     (std_msgs/String)
  sim/kabelbruch     Thema: Vor diesem Gelenk löst sich im Arm das Buskabel, ab da hört kein Motor mehr etwas. Strom haben
                     sie weiter. Leer steckt es wieder ein (std_msgs/String)

Mit dem Parameter usb_geraet hängen die Motoren nicht an diesen Themen, sondern hinter einem nachgebildeten USB-Board
von RobStride (board.py), unter diesem Pfad. Davor sitzt dann die Brücke usb_bruecke. Dazu kommt:
  sim/usb            Dienst: USB-Kabel gesteckt oder gezogen (std_srvs/SetBool)
  sim/zustand        zählt unter usb_board, was das Board zerstört hat, weil der Rechner im falschen Moment sendete

Mit dem Parameter zero_error_deg melden die Motoren den wahren Winkel minus
einen eingebauten Nullpunktfehler. sim/joint_states zeigt immer die wahren Winkel.

Mit gleichtakt:=true gibt die Attrappe die Uhr vor (/clock, siehe takt.py): Sie rechnet einen
Reglertakt (takt_s), gibt die neue Zeit heraus und wartet, bis jeder Motor in Run seinen nächsten
Sollwert hat. Alle anderen Knoten laufen dann mit use_sim_time. Ohne gleichtakt läuft die Physik
wie bisher nach der Wanduhr.
"""
import json
import math
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from can_msgs.msg import Frame as CanFrame
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool

from roboterarm_robstride import joints, netz
from roboterarm_robstride import protocol as p
from roboterarm_robstride.can_topics import from_msg, to_msg

from .arm import FakeArm
from .board import Board
from .takt import Takt


class FakeBusNode(Node):
    ARM = FakeArm       # Armmodell hinter den Motoren; roboterarm_mujoco setzt hier MujocoArm ein

    def __init__(self):
        super().__init__('roboterarm_attrappe')
        self.declare_parameter('robot_description', '')
        self.declare_parameter('motors_file', '')
        self.declare_parameter('sim_file', '')
        self.declare_parameter('start_deg', [0.0] * 6)
        self.declare_parameter('zero_error_deg', [0.0] * 6)
        self.declare_parameter('can_tx_topic', 'to_can_bus')
        self.declare_parameter('can_rx_topic', 'from_can_bus')
        self.declare_parameter('usb_geraet', '')
        self.declare_parameter('gleichtakt', False)
        self.declare_parameter('takt_s', 0.01)              # Reglertakt, 1 / update_rate in controllers.yaml
        self.declare_parameter('echtzeit_max', 1.0)         # nie schneller als die Wanduhr
        self.declare_parameter('warte_max_s', 0.1)          # so lange höchstens auf die Sollwerte warten
        config = joints.load(self.get_parameter('motors_file').value or None)
        sim_file = self.get_parameter('sim_file').value or \
            str(Path(get_package_share_directory('roboterarm_sim')) / 'config' / 'sim.yaml')
        sim = yaml.safe_load(Path(sim_file).read_text(encoding='utf-8'))
        urdf = self.get_parameter('robot_description').value
        if not urdf:
            raise RuntimeError('Parameter robot_description fehlt')
        start = [math.radians(v) for v in self.get_parameter('start_deg').value]
        errors = list(self.get_parameter('zero_error_deg').value)
        if any(errors):
            sim['nullpunktfehler_deg'] = errors       # Prüfstand: eingebaute Nullpunktfehler
        self.arm = self.ARM(config, urdf, sim, start)
        self.delays = deque()                          # (Ankunft ns, Alter ms) der Rahmen vom Bus
        self.dt = 1.0 / float(sim['physics_rate'])
        self.sim_time = 0.0
        # Die Rahmen vom Bus holt ein eigener Knoten in einem eigenen Thread ab (BusNode), neben der Physik. Sonst
        # füllt der Physik-Takt unter Last den Executor aus, die Sollwerte bleiben liegen, und die Überwachung der
        # simulierten Motoren schlägt an, obwohl die Sollwerte rechtzeitig gesendet wurden. Ein echter Motor hat
        # diesen Fehler nicht. Der Mehrthread-Executor von rclpy schafft die 600 Rahmen je Sekunde nicht.
        self.lock = threading.Lock()
        usb = self.get_parameter('usb_geraet').value    # dann hängt am Bus die Brücke, und nur sie darf dort schreiben
        self.to_host = None if usb else self.create_publisher(CanFrame, self.get_parameter('can_rx_topic').value, 200)
        self.truth = self.create_publisher(JointState, 'sim/joint_states', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = self.create_publisher(String, 'sim/zustand', latched)
        self.create_service(SetBool, 'sim/strom', self.on_power)
        self.create_service(SetBool, 'sim/bus', self.on_bus)
        self.create_service(SetBool, 'sim/werkszaehlung', self.on_factory_count)
        self.create_subscription(Float64, 'sim/nutzlast', self.on_payload, 10)
        self.create_subscription(Float64, 'sim/temperatur', self.on_temperature, 10)
        self.create_subscription(Float64, 'sim/spannung', self.on_voltage, 10)
        self.create_subscription(String, 'sim/motorfehler', self.on_fault, 10)
        self.create_subscription(String, 'sim/kabelbruch', self.on_loose_cable, 10)
        self.schnellste = 0.0                          # höchste Drehzahl seit der letzten Meldung, rad/s
        self.gleichtakt = bool(self.get_parameter('gleichtakt').value)
        self.takt = None
        if self.gleichtakt:
            self.takt = Takt(self.get_parameter('takt_s').value, self.get_parameter('echtzeit_max').value,
                             self.get_parameter('warte_max_s').value)
            self.clock = self.create_publisher(Clock, '/clock', 10)
            self.echtzeit = deque(maxlen=12)            # (Wanduhr, Simulationszeit) alle 0,5 s Simulationszeit
            self.laeuft = True
        else:
            self.started = self.get_clock().now().nanoseconds * 1e-9
            self.create_timer(0.005, self.on_physics)
            self.create_timer(0.05, self.on_truth)
            self.create_timer(0.5, self.on_state)
        self.board = None
        if usb:
            sys.setswitchinterval(0.0002)               # sonst wartet das Board bis zu 5 ms auf die Physik
            self.board = Board(self, gebremst=True, halbduplex=True, link=usb, vorrang=40)
            self.create_service(SetBool, 'sim/usb', self.on_usb)
        self.get_logger().info('Motor-Attrappe läuft' + (' und gibt den Takt vor (/clock)' if self.gleichtakt else '')
                               + '. Es ist kein echter Bus und kein echter Motor beteiligt.')

    def schritt(self):
        out = self.arm.step(self.dt)
        self.schnellste = max(self.schnellste, float(abs(self.arm.qd).max()))
        return out

    def jetzt_ns(self):
        """Simulationszeit im Gleichtakt, sonst die Uhr des Knotens, in ns."""
        if self.gleichtakt:
            return int(round(self.sim_time * 1e9))
        return self.get_clock().now().nanoseconds

    def stempel(self):
        ns = self.jetzt_ns()
        return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)

    def starte_gleichtakt(self):
        if self.gleichtakt:
            threading.Thread(target=self.gleichtakt_schleife, daemon=True, name='gleichtakt').start()

    def gleichtakt_schleife(self):
        """Ein Reglertakt nach dem anderen: rechnen, Zeit herausgeben, auf die Sollwerte warten."""
        schritte = max(1, round(self.takt.takt_s / self.dt))
        naechste_wahrheit = naechster_zustand = 0.0
        try:
            while self.laeuft and rclpy.ok():
                time.sleep(self.takt.bremse())
                out = []
                with self.lock:
                    for _ in range(schritte):
                        out += self.schritt()
                    self.sim_time += schritte * self.dt
                    laufend = [m.can_id for m in self.arm.motors if m.powered and m.mode == p.MODE_RUN]
                self.takt.tick(laufend)                 # vor der Uhr: Antworten auf diesen Takt zählen
                self.clock.publish(Clock(clock=self.stempel()))
                self.send(out)
                if self.sim_time >= naechste_wahrheit - 1e-9:
                    self.on_truth()
                    naechste_wahrheit += 0.05
                if self.sim_time >= naechster_zustand - 1e-9:
                    self.echtzeit.append((time.monotonic(), self.sim_time))
                    self.on_state()
                    naechster_zustand += 0.5
                self.takt.warten()
        except Exception as e:                         # Herunterfahren: Kontext weg, nichts mehr zu tun
            if rclpy.ok():
                self.get_logger().error(f'Gleichtakt angehalten: {e}')

    def send(self, frames):
        if self.board is not None:
            self.board.senden(frames)
            return
        stamp = self.stempel()
        for frame in frames:
            self.to_host.publish(to_msg(frame, stamp))

    def on_can(self, msg):
        self.send(self.eingang(from_msg(msg), msg.header.stamp))

    def antwort(self, rahmen):
        """Ruft das nachgebildete USB-Board für jeden Rahmen vom Rechner."""
        return self.eingang(rahmen, Time())

    def eingang(self, frame, stamp):
        """Ein Rahmen vom Bus. Liefert, was die Motoren antworten."""
        if self.takt is not None and frame is not None and frame.type == p.TYPE_MOTION:
            self.takt.sollwert(frame.destination)       # zählt auch, wenn der Bus gerade getrennt ist
        with self.lock:
            if stamp.sec or stamp.nanosec:              # wie alt der Rahmen ankommt: Weg über Wächter und DDS
                now = self.jetzt_ns()
                age = (now - stamp.sec * 1_000_000_000 - stamp.nanosec) / 1e6
                if abs(age) < 60_000.0:                 # der Wächter stempelt eigene Rahmen auch im Gleichtakt nach Wanduhr
                    self.delays.append((now, age))
            return self.arm.handle(frame) if frame is not None else []

    def delay_stats(self):
        """Alter der Rahmen beim Eintreffen in den letzten 5 s, in ms."""
        cutoff = self.jetzt_ns() - 5_000_000_000
        with self.lock:
            while self.delays and self.delays[0][0] < cutoff:
                self.delays.popleft()
            d = sorted(x for _, x in self.delays)
        if not d:
            return None
        return {'n': len(d), 'median': round(d[len(d) // 2], 2), 'p99': round(d[int(0.99 * (len(d) - 1))], 2),
                'max': round(d[-1], 2)}

    def on_physics(self):
        """Holt die verstrichene Zeit in festen Schritten nach, höchstens 20 ms auf einmal.

        Dazwischen kommen die Sollwerte vom Bus an. Ist der Rechner überlastet, läuft die
        Simulation lieber etwas langsamer, als lange ohne neue Sollwerte zu rechnen.
        """
        elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.started
        if elapsed - self.sim_time > 0.02:
            self.sim_time = elapsed - 0.02
        out = []
        while self.sim_time + self.dt <= elapsed:
            with self.lock:
                out += self.schritt()
            self.sim_time += self.dt
            time.sleep(0)                               # wer auf die Sperre wartet, etwa das USB-Board, kommt jetzt dran
        self.send(out)

    def on_truth(self):
        msg = JointState()
        msg.header.stamp = self.stempel()
        msg.name = [j.name for j in self.arm.joints]
        with self.lock:
            msg.position = [float(v) for v in self.arm.q]
            msg.velocity = [float(v) for v in self.arm.qd]
            msg.effort = [float(j.joint_effort(m.torque)) for j, m in zip(self.arm.joints, self.arm.motors)]
        self.truth.publish(msg)

    def on_state(self):
        delays = self.delay_stats()                     # nimmt die Sperre selbst
        with self.lock:
            state = {
                'strom': all(m.powered for m in self.arm.motors),
                'bus': self.arm.bus_connected,
                'betriebsart': dict(zip([j.name for j in self.arm.joints], self.arm.modes())),
                'momentgrenze': {j.name: round(float(m.params[p.PARAM_LIMIT_TORQUE]), 3)
                                 for j, m in zip(self.arm.joints, self.arm.motors)},
                'gezaehlt': self.arm.counts(),
                'verzug_ms': delays,
                'schnellste': round(self.schnellste, 3),
            }
            self.schnellste = 0.0
            if self.board is not None:
                state['usb_board'] = {'zerstoert': self.board.zerstoert, 'vermischt': self.board.vermischt}
            if self.takt is not None:
                state['takt'] = self.takt.statistik()
                if len(self.echtzeit) >= 2:
                    (w0, s0), (w1, s1) = self.echtzeit[0], self.echtzeit[-1]
                    state['takt']['echtzeit'] = round((s1 - s0) / max(w1 - w0, 1e-6), 3)
        self.state.publish(String(data=json.dumps(state)))

    def on_power(self, request, response):
        with self.lock:
            self.arm.set_power(request.data)
        response.success, response.message = True, 'Motorstrom ' + ('ein' if request.data else 'aus')
        self.get_logger().warning(response.message)
        return response

    def on_bus(self, request, response):
        with self.lock:
            self.arm.bus_connected = request.data
        response.success, response.message = True, 'Bus ' + ('verbunden' if request.data else 'getrennt')
        self.get_logger().warning(response.message)
        return response

    def on_usb(self, request, response):
        self.board.kabel = request.data
        response.success, response.message = True, 'USB-Kabel ' + ('steckt' if request.data else 'gezogen')
        self.get_logger().warning(response.message)
        return response

    def destroy_node(self):
        if self.board is not None:
            self.board.close()
        super().destroy_node()

    def on_factory_count(self, request, response):
        with self.lock:
            self.arm.count_like_factory(request.data)
        response.success, response.message = True, 'Motoren zählen nach dem nächsten Einschalten ' + \
            ('von 0 bis 360°, wie ab Werk' if request.data else 'von -180 bis 180°')
        self.get_logger().warning(response.message)
        return response

    def on_temperature(self, msg):
        with self.lock:
            for motor in self.arm.motors:
                motor.temperature = float(msg.data)

    def on_voltage(self, msg):
        with self.lock:
            for motor in self.arm.motors:
                motor.voltage = float(msg.data)

    def on_fault(self, msg):
        with self.lock:
            for joint, motor in zip(self.arm.joints, self.arm.motors):
                motor.set_fault(p.FAULT_OVERCURRENT if joint.name == msg.data else 0)
        self.get_logger().warning(f'Motorfehler: {msg.data or "keiner"}')

    def on_loose_cable(self, msg):
        with self.lock:
            self.arm.loosen_bus_cable(msg.data)
        self.get_logger().warning(f'Buskabel im Arm: {f"lose vor {msg.data}" if msg.data else "steckt"}')

    def on_payload(self, msg):
        with self.lock:
            self.arm.payload = max(0.0, float(msg.data))


class BusNode(Node):
    """Nur das Abholen der Rahmen vom Bus, im eigenen Thread."""

    def __init__(self, fake):
        super().__init__('roboterarm_attrappe_bus')
        if fake.board is None:                      # sonst kommt alles über das nachgebildete USB-Board
            self.create_subscription(CanFrame, fake.get_parameter('can_tx_topic').value, fake.on_can, 200)


def main(node_class=FakeBusNode):
    netz.nur_dieser_rechner()
    rclpy.init()
    node = node_class()
    bus = BusNode(node)
    bus_executor = SingleThreadedExecutor()
    bus_executor.add_node(bus)

    def receive():
        # Wie beim Wächter: Unter Last sollen die Sollwerte nicht liegen bleiben. Ohne das Recht dazu geht es auch.
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(40))
        except (OSError, AttributeError) as e:
            bus.get_logger().warning(f'kein Echtzeit-Vorrang für den Bus der Attrappe: {e}')
        bus_executor.spin()

    threading.Thread(target=receive, daemon=True, name='bus').start()
    node.starte_gleichtakt()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass                    # beendet durch Strg+C oder durch die Startdatei
    finally:
        node.laeuft = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
