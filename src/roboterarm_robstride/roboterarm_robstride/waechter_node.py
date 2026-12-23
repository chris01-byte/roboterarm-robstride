"""Knoten arm_waechter: Freigabebefehle an die Motoren nur, während eine Person freigibt (A4).

Schnittstellen:
  arm_can/treiber   Thema can_msgs/Frame vom Treiber: was er senden will (sein can_tx_topic)
  to_can_bus        Thema can_msgs/Frame zum Bus oder zur Attrappe: was davon durchgeht
  from_can_bus      Thema can_msgs/Frame vom Bus: nur während einer Freigabe gelesen, für die Antworten
                    auf Winkel und Momentgrenze
  arm/freigeben     Dienst std_srvs/SetBool, nur durch eine Person. Schaltet zuerst den Bahnregler ab, falls
                    er noch läuft: Er gäbe sonst nach dem Aktivieren sofort seinen letzten Sollwert vor.
                    true: bricht noch davor ab, wenn ein Programm des Arms aus dem Heimnetz erreichbar ist
                    (netz.py), denn dann könnte auch ein anderer Rechner freigeben. Der Parameter
                    heimnetz_erlaubt macht daraus eine Warnung; nur die Simulation darf ihn setzen. Danach
                    liest er die Winkel aller Motoren und bricht ab, wenn sie nicht glaubwürdig sind. Waren
                    die Motoren ohne Strom, muss der Arm dafür frei hängen (winkel_einwand). Dann schreibt er
                    jedem Motor seine Momentgrenze und liest sie zurück, aktiviert die Hardware über den
                    controller_manager und lässt dabei die Freigabebefehle durch. Fehlt eine Bestätigung,
                    bleibt alles aus. Ist die Hardware 0,3 s danach nicht mehr aktiv, meldet er einen
                    Fehlschlag. Zuletzt schaltet er den joint_state_broadcaster wieder ein, den der
                    controller_manager nach einem Hardwarefehler abschaltet. false: deaktiviert die Hardware.
  arm/waechter      Thema std_msgs/String, JSON, gehalten: fenster_offen, durchgelassen, gesperrt,
                    letzte_sperre_motor, ohne_moment_bis_regler, ohne_moment, momentgrenzen, alter_ms

Ab jeder Freigabe gehen die Sollwerte ohne Moment an die Motoren, bis der Bahnregler läuft: Nach einem
Hardwarefehler hat der Treiber noch seinen alten Sollwinkel und schickte ihn sonst sofort. Ob der Bahnregler
läuft, fragt der Wächter beim controller_manager nach. Seine eigenen Befehle schickt er mit der Absendernummer
des Treibers, damit die Motoren ihre Antworten weiter an den Treiber richten.

Läuft der Wächter nicht, erreicht kein Rahmen des Treibers den Bus, und der Treiber lässt sich nicht
aktivieren. Eine Aktivierung am Wächter vorbei scheitert, weil ihre Freigabebefehle gesperrt werden.

Durch den Wächter gehen alle Sollwerte, 600 Rahmen in der Sekunde. Er reicht sie deshalb in einem eigenen
Thread mit eigenem Executor weiter. Kommen sie zu spät, fallen die Motoren über ihre Überwachung (0,2 s) aus
Run, und der Wächter löste selbst den Fehler aus, vor dem er schützen soll. Die Rückmeldungen der Motoren,
noch einmal 600 in der Sekunde, liest er deshalb im Betrieb nicht mit.
"""
import json
import math
import os
import threading
import time
from contextlib import contextmanager

import rclpy
from can_msgs.msg import Frame as CanFrame
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents, SetHardwareComponentState,
                                         SwitchController)
from lifecycle_msgs.msg import State
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool

from . import joints, netz, protocol as p
from .can_topics import from_msg, to_msg
from .waechter import Waechter, momentgrenzen_rahmen, ohne_strom, unbestaetigt, winkel_einwand

# Der Wächter läuft immer nach der Wanduhr, auch im Gleichtakt der Simulation und egal, was die Startdatei sagt.
# Seine Fristen sind echte Zeit wie am Roboter. Mit use_sim_time rechnete sein Executor nach jeder Nachricht auf
# /clock, ein Faden lief dauernd, und die Sollwerte hingen bis 90 ms bei ihm (gefunden am 21.12.2026).
WANDUHR = [Parameter('use_sim_time', Parameter.Type.BOOL, False)]

ENABLE = p.TYPE_ENABLE
MOTION = p.TYPE_MOTION


class Weiterleitung(Node):
    """Der schnelle Weg: jeder Rahmen des Treibers auf den Bus, Freigabebefehle nur über den Wächter."""

    def __init__(self, w, lock):
        super().__init__('arm_waechter_weiterleitung', parameter_overrides=WANDUHR)
        self.declare_parameter('von_treiber', 'arm_can/treiber')
        self.declare_parameter('zum_bus', 'to_can_bus')
        self.w, self.lock = w, lock
        self.changed = threading.Event()
        self.alter_ms = 0.0                                  # größtes Alter eines Rahmens bei Ankunft, laufende Sekunde
        self.alter_bis = 0.0
        self.alter_zuletzt = 0.0                             # dasselbe für die vorige volle Sekunde
        self.bus = self.create_publisher(CanFrame, self.get_parameter('zum_bus').value, 200)
        self.create_subscription(CanFrame, self.get_parameter('von_treiber').value, self.on_frame, 200)

    def on_frame(self, msg):
        now = time.time()
        stamp = msg.header.stamp
        if stamp.sec:
            age = (now - stamp.sec - stamp.nanosec * 1e-9) * 1000.0
            if now >= self.alter_bis:
                self.alter_zuletzt, self.alter_ms, self.alter_bis = self.alter_ms, 0.0, now + 1.0
            if age < 60_000.0:                               # sonst Simulationszeit im Gleichtakt, das ist kein Alter
                self.alter_ms = max(self.alter_ms, age)
        kind = (msg.id >> 24) & 0x1F
        if kind == MOTION:
            if self.w.ohne_moment_bis_regler:                # sonst ungelesen weiter, das kostet nichts
                self.sollwert(msg)
            else:
                self.bus.publish(msg)
            return
        if kind != ENABLE:
            self.bus.publish(msg)
            return
        frame = p.Frame(int(msg.id) & 0x1FFFFFFF)            # jeder Rahmen mit Typ 3, gleich welcher Länge
        with self.lock:
            out = self.w.weiter(frame)
        if out == [frame]:
            self.bus.publish(msg)
        elif out:
            stamp = self.get_clock().now().to_msg()
            for f in out:
                self.bus.publish(to_msg(f, stamp))
            self.get_logger().error(f'Freigabebefehl für Motor {frame.destination} gesperrt: keine Freigabe durch '
                                    'eine Person. Alle Motoren halt.')
        self.changed.set()

    def sollwert(self, msg):
        frame = from_msg(msg)
        if frame is None:
            self.bus.publish(msg)
            return
        with self.lock:
            out = self.w.weiter(frame)[0]
        if out == frame:
            self.bus.publish(msg)
            return
        self.bus.publish(to_msg(out, msg.header.stamp))      # Zeitstempel des Treibers, für das Alter
        self.get_logger().info(f'Sollwert für Motor {frame.destination} ohne Moment weitergegeben: Der Bahnregler '
                               'läuft noch nicht', throttle_duration_sec=2.0)
        self.changed.set()


class WaechterNode(Node):
    """Der langsame Weg: Freigabe durch eine Person und Zustand."""

    def __init__(self, w, lock, weg, cfg):
        super().__init__('arm_waechter', parameter_overrides=WANDUHR)
        self.declare_parameter('hardware', 'RoboterarmRobstride')
        self.declare_parameter('regler', 'arm_controller')
        self.declare_parameter('melder', 'joint_state_broadcaster')
        self.declare_parameter('vorrang', 50)              # SCHED_FIFO für die Weiterleitung, wie ros2_control_node
        self.declare_parameter('zum_bus', 'to_can_bus')
        self.declare_parameter('vom_bus', 'from_can_bus')
        self.declare_parameter('heimnetz_erlaubt', False)
        self.w, self.lock, self.weg, self.cfg, self.changed = w, lock, weg, cfg, weg.changed
        self.antworten = {}                                  # (Motor, Index): (Wert, monotone Zeit)
        self.neu = threading.Condition()
        self.regler_seit = None
        self.frage = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, 'arm/waechter', latched)
        self.bus = self.create_publisher(CanFrame, self.get_parameter('zum_bus').value, 50)
        self.lesen = MutuallyExclusiveCallbackGroup()
        self.cm = self.create_client(SetHardwareComponentState, 'controller_manager/set_hardware_component_state',
                                     callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_list = self.create_client(ListHardwareComponents, 'controller_manager/list_hardware_components',
                                          callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_regler = self.create_client(ListControllers, 'controller_manager/list_controllers',
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_switch = self.create_client(SwitchController, 'controller_manager/switch_controller',
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(SetBool, 'arm/freigeben', self.on_release, callback_group=ReentrantCallbackGroup())
        self.create_timer(0.1, self.on_timer, callback_group=MutuallyExclusiveCallbackGroup())
        self.last_publish = 0.0
        self.publish()
        self.get_logger().info('Wächter bereit: Freigabebefehle an die Motoren nur während arm/freigeben.')

    # ---- Zustand und Bahnregler -----------------------------------------------------------------

    def on_timer(self):
        if self.w.ohne_moment_bis_regler and not self.w.fenster_offen:
            self.frage_regler()
        if self.changed.is_set() or time.monotonic() - self.last_publish > 1.0:
            self.changed.clear()
            self.publish()

    def frage_regler(self):
        """Läuft der Bahnregler seit 0,1 s, gehen die Sollwerte wieder mit Moment durch."""
        if self.frage is not None and not self.frage.done():
            return
        self.frage = self.cm_regler.call_async(ListControllers.Request())
        self.frage.add_done_callback(self.regler_antwort)

    def regler_antwort(self, future):
        result = future.result()
        name = self.get_parameter('regler').value
        active = result is not None and any(c.name == name and c.state == 'active' for c in result.controller)
        if not active:
            self.regler_seit = None
            return
        if self.regler_seit is None:
            self.regler_seit = time.monotonic()
        elif time.monotonic() - self.regler_seit >= 0.1:
            with self.lock:
                self.w.regler_laeuft()
            self.regler_seit = None
            self.get_logger().info('Bahnregler läuft: Sollwerte gehen wieder mit Moment an die Motoren.')
            self.changed.set()

    def publish(self):
        with self.lock:
            z = self.w.zustand()
        z['alter_ms'] = round(max(self.weg.alter_ms, self.weg.alter_zuletzt), 2)   # Alter der Rahmen beim Wächter
        self.status.publish(String(data=json.dumps(z)))
        self.last_publish = time.monotonic()

    # ---- Winkel und Momentgrenzen ----------------------------------------------------------------

    def on_bus(self, msg):
        if (msg.id >> 24) & 0x1F != p.TYPE_READ_PARAM:
            return
        frame = from_msg(msg)
        reply = p.decode_param_reply(frame) if frame else None
        if reply:
            motor, _host, index, value = reply
            with self.neu:
                self.antworten[(motor, index)] = (value, time.monotonic())
                self.neu.notify_all()

    def warte(self, motoren, index, seit, timeout):
        """Antworten dieser Motoren auf den Parameter index, die nach seit kamen. Wartet höchstens timeout s."""
        end = time.monotonic() + timeout
        with self.neu:
            while True:
                found = {m: v for (m, i), (v, t) in self.antworten.items() if i == index and m in motoren and t >= seit}
                left = end - time.monotonic()
                if len(found) == len(motoren) or left <= 0:
                    return found
                self.neu.wait(left)

    @contextmanager
    def mithoeren(self, anmelden_s=0.3):
        """Liest solange die Antworten der Motoren mit; im Betrieb kämen 600 Rückmeldungen in der Sekunde dazu."""
        sub = self.create_subscription(CanFrame, self.get_parameter('vom_bus').value, self.on_bus, 200,
                                       callback_group=self.lesen)
        try:
            time.sleep(anmelden_s)                           # bis das Abo beim Bus angemeldet ist
            yield
        finally:
            self.destroy_subscription(sub)

    def sende(self, rahmen):
        stamp = self.get_clock().now().to_msg()
        for f in rahmen:
            self.bus.publish(to_msg(f, stamp))

    def lies(self, index, versuche=3, warten_s=0.3):
        """Den Parameter index von jedem Motor lesen: {Motor: Wert} aller, die antworten."""
        offen, gelesen = {j.can_id for j in self.cfg.joints}, {}
        for _ in range(versuche):
            seit = time.monotonic()
            self.sende([p.make_read_param(m, self.cfg.host_id, index) for m in sorted(offen)])
            gelesen.update(self.warte(offen, index, seit, warten_s))
            offen = offen - set(gelesen)
            if not offen:
                break
        return gelesen

    def winkel_pruefen(self, ruhe_s=0.5):
        """Sind die Winkel der Motoren glaubwürdig? Gibt (ok, Text) zurück. Vor momentgrenzen aufrufen: Steht im
        Motor noch die Grenze der letzten Freigabe, hatte er seitdem Strom und kennt seine Umdrehungen."""
        grenzen, lagen = self.lies(p.PARAM_LIMIT_TORQUE), self.lies(p.PARAM_MECH_POS)
        fehlen = [j.name for j in self.cfg.joints if j.can_id not in grenzen or j.can_id not in lagen]
        stromlos, davor = ohne_strom(self.cfg.joints, grenzen), lagen
        if stromlos and not fehlen:
            time.sleep(ruhe_s)                               # hängt der Arm still?
            lagen = self.lies(p.PARAM_MECH_POS)
            fehlen = [j.name for j in self.cfg.joints if j.can_id not in lagen]
        if fehlen:
            return False, f'Winkel nicht gelesen von {", ".join(fehlen)}, keine Freigabe'
        lagen, davor = ({j.can_id: j.joint_position(w[j.can_id]) for j in self.cfg.joints} for w in (lagen, davor))
        einwand = winkel_einwand(self.cfg.joints, lagen, stromlos, davor)
        if einwand:
            return False, f'Keine Freigabe: {einwand}'
        self.get_logger().info('Winkel glaubwürdig, in Grad: ' + ', '.join(
            f'{j.name} {math.degrees(lagen[j.can_id]):.1f}' for j in self.cfg.joints) +
            ('. Die Motoren waren ohne Strom, der Arm hängt frei.' if stromlos else ''))
        return True, ''

    def momentgrenzen(self, versuche=3, warten_s=0.3):
        """Jedem Motor seine Momentgrenze schreiben und zurücklesen. Gibt (ok, Text) zurück."""
        grenzen = {j.can_id: j.limit_torque for j in self.cfg.joints}
        gelesen = {}
        for _ in range(versuche):
            offen = {m: grenzen[m] for m in unbestaetigt(grenzen, gelesen)}
            seit = time.monotonic()
            self.sende(momentgrenzen_rahmen(offen, self.cfg.host_id))
            gelesen.update(self.warte(set(offen), p.PARAM_LIMIT_TORQUE, seit, warten_s))
            if not unbestaetigt(grenzen, gelesen):
                with self.lock:
                    self.w.momentgrenzen = dict(gelesen)
                return True, ''
        fehlen = ', '.join(self.cfg.by_can_id(m).name for m in unbestaetigt(grenzen, gelesen))
        return False, f'Momentgrenze nicht bestätigt von {fehlen}, keine Freigabe'

    # ---- Freigabe --------------------------------------------------------------------------------

    def heimnetz_einwand(self):
        """Warum der Arm wegen des Heimnetzes nicht freigegeben werden darf, als Text für die Person. None: nichts."""
        try:
            offen = netz.erreichbare(self.context.get_domain_id())
            text = offen and f'Aus dem Heimnetz erreichbar: {", ".join(offen)}. Dann könnte jeder Rechner im Netz ' \
                'den Arm bewegen. Beenden und über die Startdateien des Arms neu starten, siehe docs/netzwerk.md.'
        except OSError as fehler:
            text = f'Ob der Arm aus dem Heimnetz erreichbar ist, lässt sich nicht feststellen ({fehler}).'
        if text and self.get_parameter('heimnetz_erlaubt').value:
            self.get_logger().warning(f'{text} Für die Simulation erlaubt.')
            return None
        return text or None

    def rufe(self, client, request, frist):
        """Einen Dienst des controller_manager rufen. None, wenn er fehlt oder nicht rechtzeitig antwortet."""
        if not client.wait_for_service(timeout_sec=2.0):
            return None
        future = client.call_async(request)
        end = time.monotonic() + frist
        while not future.done() and time.monotonic() < end:
            time.sleep(0.01)
        return future.result() if future.done() else None

    def setze_hardware(self, aktiv, frist):
        """Hardware aktivieren oder deaktivieren. Gibt zurück, ob das gelang."""
        ziel = State(id=State.PRIMARY_STATE_ACTIVE, label='active') if aktiv else \
            State(id=State.PRIMARY_STATE_INACTIVE, label='inactive')
        result = self.rufe(self.cm, SetHardwareComponentState.Request(name=self.get_parameter('hardware').value,
                                                                      target_state=ziel), frist)
        return result is not None and result.ok

    def noch_aktiv(self, nach_s=0.3):
        """Ist die Hardware kurz nach dem Aktivieren noch aktiv? Der Treiber kann im ersten Takt scheitern."""
        time.sleep(nach_s)
        result = self.rufe(self.cm_list, ListHardwareComponents.Request(), 2.0)
        name = self.get_parameter('hardware').value
        return result is not None and any(c.name == name and c.state.label == 'active' for c in result.component)

    def schalte(self, an=(), aus=()):
        """Regler ein- oder ausschalten. Gibt zurück, ob der controller_manager das angenommen hat."""
        result = self.rufe(self.cm_switch, SwitchController.Request(
            activate_controllers=list(an), deactivate_controllers=list(aus),
            strictness=SwitchController.Request.BEST_EFFORT, timeout=Duration(sec=2)), 5.0)
        return result is not None and result.ok

    def melder_an(self):
        """Lässt die Gelenkwinkel melden. Gibt zurück, ob der joint_state_broadcaster läuft.

        Nach einem Hardwarefehler schaltet der controller_manager mit dem Bahnregler auch ihn ab, und niemand sonst
        schaltet ihn wieder ein. TF und Bahnplanung sähen weiter die Stellung von vor dem Fehler.
        """
        name = self.get_parameter('melder').value

        def laeuft():
            result = self.rufe(self.cm_regler, ListControllers.Request(), 2.0)
            return result is not None and any(c.name == name and c.state == 'active' for c in result.controller)
        return laeuft() or (self.schalte(an=[name]) and laeuft())

    def on_release(self, request, response):
        if request.data and (einwand := self.heimnetz_einwand()):
            response.success, response.message = False, f'Keine Freigabe: {einwand}'
            self.get_logger().error(response.message)
            return response
        if not self.cm.wait_for_service(timeout_sec=2.0):
            response.success, response.message = False, 'controller_manager antwortet nicht'
            return response
        if not self.schalte(aus=[self.get_parameter('regler').value]):
            response.success, response.message = False, 'Bahnregler ließ sich nicht abschalten, keine Änderung'
            self.get_logger().error(response.message)
            return response
        if request.data:
            with self.lock:
                self.w.momentgrenzen = None                  # gilt erst wieder, wenn sie neu bestätigt sind
            with self.mithoeren():
                ok, text = self.winkel_pruefen()
                if ok:
                    ok, text = self.momentgrenzen()
            if not ok:
                self.publish()
                response.success, response.message = False, text
                self.get_logger().error(text)
                return response
            with self.lock:
                self.w.oeffnen()
            self.publish()
        ok = False
        try:
            ok = self.setze_hardware(request.data, self.w.fenster_max_s)
        finally:
            with self.lock:
                self.w.schliessen()
            self.publish()
        if not request.data:
            response.message = 'Hardware deaktiviert, die Motoren sind in Reset' if ok else 'Deaktivieren gescheitert'
        elif not ok:
            response.message = 'Freigabe gescheitert, die Motoren bleiben in Reset'
        elif not self.noch_aktiv():
            ok = False
            response.message = ('Die Hardware fiel gleich nach dem Aktivieren in einen Fehler. Lehnt der Treiber einen '
                                'alten Sollwert hinter der Grenze ab, hilft nur ein Neustart der Steuerung.')
        elif not self.melder_an():
            ok = False
            aus = self.setze_hardware(False, 5.0)
            response.message = ('Die Gelenkwinkel werden nicht gemeldet, der joint_state_broadcaster startet nicht. ' +
                                ('Die Hardware ist wieder aus.' if aus else 'Die Hardware ließ sich nicht abschalten.'))
        else:
            response.message = 'Hardware freigegeben'
        response.success = ok
        # Je Stufe eine eigene Zeile: rclpy bricht ab, wenn dieselbe Zeile mal als Info und mal als Fehler loggt
        # („Logger severity cannot be changed between calls“), und mit ihm der ganze Wächter.
        if ok:
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(response.message)
        return response


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    cfg = joints.load()
    w = Waechter([j.can_id for j in cfg.joints], profile={j.can_id: j.profile for j in cfg.joints})
    lock = threading.Lock()
    weg = Weiterleitung(w, lock)
    dienst = WaechterNode(w, lock, weg, cfg)
    fast = SingleThreadedExecutor()
    fast.add_node(weg)
    slow = MultiThreadedExecutor(num_threads=3)
    slow.add_node(dienst)
    priority = dienst.get_parameter('vorrang').value

    def forward():
        # Unter Last darf die Weiterleitung nicht warten: kommen die Sollwerte 0,2 s nicht an, fallen die Motoren
        # aus Run. Echtzeit-Vorrang braucht das Recht dazu (CAP_SYS_NICE oder rtprio in limits.conf).
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
            weg.get_logger().info(f'Weiterleitung mit Echtzeit-Vorrang {priority}')
        except (OSError, AttributeError) as e:
            weg.get_logger().warning(f'kein Echtzeit-Vorrang für die Weiterleitung: {e}')
        fast.spin()

    threading.Thread(target=forward, daemon=True, name='weiterleitung').start()
    try:
        slow.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        fast.shutdown()
        weg.destroy_node()
        dienst.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
