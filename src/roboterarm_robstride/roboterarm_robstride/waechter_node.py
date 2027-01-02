"""Knoten arm_waechter: Der Arm fällt nur, wenn ihm der Strom fehlt, und nur eine Person gibt frei (A4).

Was er warum tut, steht in waechter.py, das Absenken in absenken.py. Hier sind nur die Anschlüsse:

  arm_can/treiber   Thema can_msgs/Frame vom Treiber: was er senden will (sein can_tx_topic)
  to_can_bus        Thema can_msgs/Frame zum Bus oder zur Attrappe: was davon durchgeht, und was der Wächter selbst
                    schickt, solange er hält oder absenkt
  from_can_bus      Thema can_msgs/Frame vom Bus. Er liest es nur bei einer Freigabe und solange er selbst hält oder absenkt,
                    sonst sieht er nur die letzten Rahmen an (Lauscher).
                    Er schreibt dort nur eines: seine Antwort, wenn der Treiber nach der Überwachung im Motor fragt
  arm/freigeben     Dienst std_srvs/SetBool. Schaltet immer zuerst den Bahnregler ab.
                    true, nur durch eine Person: bricht ab, wenn der Akku leer wird (akku.py) oder niemand gesagt hat, ab
                    welcher Spannung er das ist, und wenn ein Programm des Arms aus dem Heimnetz erreichbar ist
                    (netz.py), denn dann könnte auch ein anderer Rechner freigeben. Der Parameter heimnetz_erlaubt macht
                    daraus eine Warnung; nur die Simulation darf ihn setzen. Dann liest er die Winkel aller Motoren und
                    bricht ab, wenn sie nicht glaubwürdig sind. Waren die Motoren ohne Strom, muss der Arm dafür frei
                    hängen (winkel_einwand). Dann schreibt er jedem Motor Momentgrenze und Überwachung (aus), liest beides
                    zurück und aktiviert die Hardware über den controller_manager. Ist sie 0,3 s danach nicht mehr aktiv,
                    meldet er einen Fehlschlag. Zuletzt schaltet er den joint_state_broadcaster ein. Hält der Wächter den
                    Arm gerade, bleibt er dabei oben: Der Bahnregler übernimmt ihn, sobald eine Person ihn einschaltet.
                    false, darf auch ein Programm rufen: Ein gehobener Arm wird zuerst langsam abgesenkt, das dauert bis
                    etwa 10 s, dann gehen die Motoren aus. Dafür braucht es weder Treiber noch controller_manager. Liegt
                    der Arm vorher irgendwo auf, bleiben sie an und bremsen, und der Dienst meldet einen Fehlschlag.
  arm/frei          Thema std_msgs/Bool, zehnmal in der Sekunde und bei jedem Wechsel, für die Stromplatine: Dürfen die
                    Motoren weiter halten, wenn jetzt der ganze Rechner ausfällt (contracts/frei.md)?
  arm/freier_weg    Thema std_msgs/String, JSON, gehalten, von dem Programm, das den Arm fährt: weg, der Weg mit Luft rundherum
                    als Liste von Gelenkwinkeln in rad, und frei_ab, ab welchem Punkt. Ein leerer Weg heißt: Der Arm arbeitet
  joint_states      Thema sensor_msgs/JointState, zehnmal in der Sekunde, nur solange die Hardware nicht aktiv ist: die Winkel,
                    die er selbst liest (stellung.py). Sonst meldet sie der Treiber über den joint_state_broadcaster, und den
                    schaltet der Wächter ein und aus, mit der Hardware und wenn im Betrieb die Motoren nicht mehr antworten
  arm/spannung      Thema std_msgs/Float32, etwa einmal in der Sekunde: Spannung an den Motoren in V, der mittlere Wert der
                    letzten 10 s. Antwortet kein Motor, kommt nichts
  arm/waechter      Thema std_msgs/String, JSON, gehalten: zustand (Stufe), grund (für die Person), ursache (person, akku, hitze,
                    strom, fehler, sonst null), ohne_kraft, stumm, zu_warm, liegt_auf,
                    akku (gut, niedrig, leer, unbekannt: die Motoren melden im Betrieb keine Spannung mehr, null: nicht gemessen oder
                    am Netzteil), akku_text (für die Person, sonst null), spannung_v, ohne_stellung (warum joint_states gerade
                    schweigt, sonst null),
                    aufgehalten, nicht_frei (warum arm/frei gerade falsch ist, sonst null),
                    fenster_offen, durchgelassen, gesperrt, letzte_sperre_motor, ohne_moment_bis_regler, ohne_moment,
                    momentgrenzen, alter_ms
  /diagnostics      vom Treiber, einmal in der Sekunde: die Temperatur der Motoren
  arm_controller/follow_joint_trajectory
                    Antwortet im Betrieb ein Motor 0,5 s lang nicht, oder senkt der Wächter den Arm ab, bricht er hier alle
                    laufenden Fahrten ab. Sonst meldete der Bahnregler eine kurze Fahrt als gelungen, obwohl der Arm steht, sinkt
                    oder gefallen ist, und ein Programm öffnete den Greifer zu früh. Kommt der Bus rechtzeitig wieder, geht die
                    nächste Fahrt

Ab wann der Akku leer wird und ab wann der Arm sich ablegt, sagen die Parameter akku_warnung_v und akku_ablegen_v, V an den
Motoren. Sie gehören zum Akku des Roboters und stehen deshalb in dessen Startdatei. Beide 0: Der Arm hängt an einem Netzteil.
Ohne sie gibt der Wächter nicht frei. Danach fragt er zweimal in der Sekunde reihum einen Motor.

Ob der Bahnregler läuft, fragt der Wächter beim controller_manager nach. Seine eigenen Befehle schickt er mit der
Absendernummer des Treibers, damit die Motoren ihre Antworten weiter an den Treiber richten.

Läuft der Wächter nicht, erreicht kein Rahmen des Treibers den Bus. Die Motoren halten dann ihren letzten Sollwert. Startet
er neu, sieht er nach, ob sie noch halten, und hält dann selbst weiter.

Durch den Wächter gehen alle Sollwerte, 600 Rahmen in der Sekunde. Er reicht sie deshalb in einem eigenen Thread mit
eigenem Executor weiter. Die Rückmeldungen der Motoren, noch einmal 600 in der Sekunde, liest er im Betrieb nicht mit. Er
sieht nur zehnmal in der Sekunde nach, ob noch jeder Motor antwortet (Lauscher).
"""
import json
import math
import os
import threading
import time
from contextlib import contextmanager

import rclpy
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration
from can_msgs.msg import Frame as CanFrame
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents, SetHardwareComponentState,
                                         SwitchController)
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.msg import State
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import SetBool

from . import akku, joints, netz, protocol as p
from .can_topics import from_msg, to_msg
from .stellung import Stellung
from .waechter import (ANHALTEN, AUS, GEREGELT, HAELT, OHNE_KRAFT, PAUSE, PERSON, SENKT, UNKLAR, Waechter,
                       momentgrenzen_rahmen, ohne_strom, ueberwachung_rahmen, unbestaetigt, winkel_einwand)

# Der Wächter läuft immer nach der Wanduhr, auch im Gleichtakt der Simulation und egal, was die Startdatei sagt.
# Seine Fristen sind echte Zeit wie am Roboter. Mit use_sim_time rechnete sein Executor nach jeder Nachricht auf
# /clock, ein Faden lief dauernd, und die Sollwerte hingen bis 90 ms bei ihm (gefunden am 21.12.2026).
WANDUHR = [Parameter('use_sim_time', Parameter.Type.BOOL, False)]

TAKT = 0.01             # so oft schickt der Wächter Sollwerte, solange er selbst hält oder absenkt, s
FREI_ALLE = 0.1         # so oft kommt arm/frei auch ohne Wechsel, s. Schweigt es 0,5 s, gilt der Arm als nicht frei
ABSENKEN_MAX = 40.0     # so lange wartet arm/freigeben mit false auf den Arm, s
STUMM = 0.5             # antwortet ein Motor im Betrieb so lange nicht, brechen die Fahrten ab, s
SPANNUNG_ALLE = 0.5     # so oft fragt er einen Motor nach seiner Spannung, s
SPANNUNG_FRIST = 0.1    # und so lange wartet er auf die Antwort, s. Sonst kommt sie nach wenigen ms
WINKEL_ALLE = 0.05      # s: Ist ein Winkel älter, fragt er neu, sobald er selbst die Stellung melden muss
WINKEL_FRIST = 0.03     # und so lange wartet er auf die Antworten, s. Spätere zählen beim nächsten Mal
PRUEFEN_ALLE = 0.25     # s: So oft sieht er nach, ob die Winkel stimmen, bis sie es tun
SCHWEIGEN = 1.0         # s: Schweigen alle Motoren so lange, haben sie wohl keinen Strom
SELTEN = 2.0            # s: Dann fragt er nur noch so oft, und nur nach der Spannung
ABSENDER = 'arm_waechter'                       # steht in frame_id, daran erkennt er seine eigenen Gelenkwinkel
TREIBER = 'robstride_driver/'
EINE_PERSON = 'Eine Person schaltet ab.', PERSON


class Weiterleitung(Node):
    """Der schnelle Weg: jeder Rahmen des Treibers durch den Wächter auf den Bus. Und wenn er zuhört, die Antworten."""

    def __init__(self, w, lock):
        super().__init__('arm_waechter_weiterleitung', parameter_overrides=WANDUHR)
        self.declare_parameter('von_treiber', 'arm_can/treiber')
        self.declare_parameter('zum_bus', 'to_can_bus')
        self.declare_parameter('vom_bus', 'from_can_bus')
        self.w, self.lock = w, lock
        self.changed = threading.Event()
        self.alter_ms = 0.0                                  # größtes Alter eines Rahmens bei Ankunft, laufende Sekunde
        self.alter_bis = 0.0
        self.alter_zuletzt = 0.0                             # dasselbe für die vorige volle Sekunde
        self.antworten = {}                                  # (Motor, Index): (Wert, monotone Zeit)
        self.neu = threading.Condition()
        self.zuhoerer, self.ohr, self.abo = 0, threading.Lock(), None
        self.bus = self.create_publisher(CanFrame, self.get_parameter('zum_bus').value, 200)
        self.zurueck = self.create_publisher(CanFrame, self.get_parameter('vom_bus').value, 50)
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
        frame = from_msg(msg)
        if frame is None:                                    # was der Wächter nicht lesen kann, geht nicht durch
            return
        with self.lock:
            vorher, gesperrt = (self.w.stufe, self.w.grund), len(self.w.sperren)
            antwort, out = self.w.antwort(frame), self.w.weiter(frame)
            nachher, gesperrt = (self.w.stufe, self.w.grund), len(self.w.sperren) > gesperrt
        for f in out:                                        # mit dem Zeitstempel des Treibers, für das Alter
            self.bus.publish(msg if f is frame else to_msg(f, stamp))
        if antwort is not None:
            self.zurueck.publish(to_msg(antwort, self.get_clock().now().to_msg()))
        if gesperrt:
            self.get_logger().error(f'Freigabebefehl für Motor {frame.destination} gesperrt: keine Freigabe durch eine '
                                    'Person.')
        if gesperrt or vorher != nachher:
            self.changed.set()

    # ---- von den Motoren ---------------------------------------------------------------------------------------------

    def hoeren(self, an):
        """Rückmeldungen mitlesen oder nicht mehr. Wer es einschaltet, schaltet es genau einmal wieder aus."""
        with self.ohr:
            self.zuhoerer += 1 if an else -1
            if self.zuhoerer > 0 and self.abo is None:
                self.abo = self.create_subscription(CanFrame, self.get_parameter('vom_bus').value, self.on_bus, 60)
            elif self.zuhoerer <= 0 and self.abo is not None:
                self.destroy_subscription(self.abo)
                self.abo = None

    def on_bus(self, msg):
        frame = from_msg(msg)
        if frame is None:
            return
        if frame.type == p.TYPE_FEEDBACK:
            with self.lock:
                self.w.rueckmeldung(frame)
            return
        reply = p.decode_param_reply(frame)
        if reply:
            motor, _host, index, value = reply
            with self.neu:
                self.antworten[(motor, index)] = (value, time.monotonic())
                self.neu.notify_all()


class Lauscher(Node):
    """Welche Motoren antworten noch, und was melden sie? Dieser Knoten läuft in keinem Executor: Jede Rückmeldung einzeln
    abzuholen kostet zu viel Rechenzeit, die letzten paar anzusehen fast keine."""

    def __init__(self, gelenke):
        super().__init__('arm_waechter_lauscher', parameter_overrides=WANDUHR)
        self.declare_parameter('vom_bus', 'from_can_bus')
        self.gelenke = {j.can_id: j for j in gelenke}
        self.abo = self.create_subscription(CanFrame, self.get_parameter('vom_bus').value, lambda _: None, 2 * len(gelenke))
        knapp = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.winkel_abo = self.create_subscription(JointState, 'joint_states', lambda _: None, knapp)
        self.uhr_abo = self.create_subscription(Clock, '/clock', lambda _: None, knapp)
        self.zuletzt = dict.fromkeys(self.gelenke, time.monotonic())
        self.gesehen = {}                                    # {Motor: (Zeit, Rückmeldung)}
        self.werte = {}                                      # {(Motor, Parameter): (Zeit, Wert)}: Antworten auf Fragen
        self.antwort_seit = time.monotonic()                 # wann zuletzt irgendein Motor etwas sagte
        self.simzeit = None                                  # was /clock zuletzt zeigte. Am Roboter kommt dort nichts

    @staticmethod
    def nehmen(abo):
        """Alles, was seit dem letzten Blick kam, höchstens so viel, wie hineinpasst."""
        with abo.handle:
            while (neu := abo.handle.take_message(abo.msg_type, abo.raw)) is not None:
                yield neu[0]

    def abholen(self):
        now = time.monotonic()
        for msg in self.nehmen(self.abo):
            frame = from_msg(msg)
            j = self.gelenke.get(frame.area & 0xFF) if frame is not None else None
            if j is None:
                continue
            fb = p.decode_feedback(frame, j.profile) if frame.type == p.TYPE_FEEDBACK else None
            if fb:
                self.zuletzt[j.can_id] = self.antwort_seit = now
                self.gesehen[j.can_id] = now, fb
            elif antwort := p.decode_param_reply(frame):
                self.werte[j.can_id, antwort[2]] = now, antwort[3]
                self.antwort_seit = now

    def treiber_meldet(self, namen):
        """(etwas, zahlen): Kamen seit dem letzten Blick Gelenkwinkel vom Treiber, und waren es Zahlen?"""
        fremde = [m for m in self.nehmen(self.winkel_abo) if m.header.frame_id != ABSENDER and set(namen) <= set(m.name)]
        return bool(fremde), bool(fremde) and all(math.isfinite(q) for q in fremde[-1].position)

    def uhrzeit(self, alter):
        """Wann etwas gemessen wurde, das so viele Sekunden alt ist: nach der Uhr der Simulation, wenn eine läuft, sonst nach der des
        Rechners."""
        for msg in self.nehmen(self.uhr_abo):
            self.simzeit = Time.from_msg(msg.clock)
        jetzt = self.simzeit or self.get_clock().now()
        return Time(nanoseconds=max(0, jetzt.nanoseconds - int(alter * 1e9))).to_msg()

    def schweigt(self):
        """Motoren, von denen seit STUMM Sekunden nichts kam. Was die anderen meldeten, steht danach in gesehen."""
        self.abholen()
        now = time.monotonic()
        return [m for m in sorted(self.zuletzt) if now - self.zuletzt[m] > STUMM]

    def warte_auf(self, motoren, index, frist):
        """{Motor: (Zeit, Wert)}: was die eben gefragten Motoren antworten, und was seit der letzten Frage verspätet kam. Es passen nur die
        letzten Rahmen hinein, deshalb sieht er öfter nach."""
        ende = time.monotonic() + frist
        while any((m, index) not in self.werte for m in motoren) and time.monotonic() < ende:
            time.sleep(0.004)
            self.abholen()
        return {m: self.werte.pop((m, i)) for m, i in list(self.werte) if i == index}


class WaechterNode(Node):
    """Der langsame Weg: Freigabe durch eine Person und Zustand."""

    def __init__(self, w, lock, weg, cfg):
        super().__init__('arm_waechter', parameter_overrides=WANDUHR)
        self.declare_parameter('hardware', 'RoboterarmRobstride')
        self.declare_parameter('regler', 'arm_controller')
        self.declare_parameter('melder', 'joint_state_broadcaster')
        self.declare_parameter('vorrang', 50)              # SCHED_FIFO für die Weiterleitung, wie ros2_control_node
        self.declare_parameter('zum_bus', 'to_can_bus')
        self.declare_parameter('heimnetz_erlaubt', False)
        schwellen = []
        for name in ('akku_warnung_v', 'akku_ablegen_v'):    # V. Ohne Angabe gibt er den Arm nicht frei
            wert = self.declare_parameter(name, None, ParameterDescriptor(dynamic_typing=True)).value
            schwellen.append(None if wert is None else float(wert))
        self.w, self.lock, self.weg, self.cfg, self.changed = w, lock, weg, cfg, weg.changed
        w.akku = akku.Akku(*schwellen)
        self.akku_gemeldet, self.naechste_frage, self.fragt = None, 0.0, 0
        self.stellung = Stellung(cfg.joints, winkel_einwand, ohne_strom)
        self.ohne_stellung, self.naechste_pruefung, self.melder_gefragt = None, 0.0, 0.0
        self.ohne_treiber = 0                                # so viele Blicke lang kam keine Stellung vom Treiber
        self.regler_seit = None
        self.frage = None
        self.hoert = False                                   # der Wächter selbst braucht gerade die Rückmeldungen
        self.gemeldet = (w.stufe, None)
        self.einzeln = threading.Lock()                      # eine Freigabe nach der anderen
        self.lauscher = Lauscher(cfg.joints)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, 'arm/waechter', latched)
        self.nicht_frei = 'der Wächter startet gerade'
        self.frei = self.create_publisher(Bool, 'arm/frei', 10)
        self.spannung = self.create_publisher(Float32, 'arm/spannung', 10)
        self.winkel = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(String, 'arm/freier_weg', self.on_weg, latched,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.bus = self.create_publisher(CanFrame, self.get_parameter('zum_bus').value, 50)
        self.cm = self.create_client(SetHardwareComponentState, 'controller_manager/set_hardware_component_state',
                                     callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_list = self.create_client(ListHardwareComponents, 'controller_manager/list_hardware_components',
                                          callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_regler = self.create_client(ListControllers, 'controller_manager/list_controllers',
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self.cm_switch = self.create_client(SwitchController, 'controller_manager/switch_controller',
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self.fahrten = self.create_client(
            CancelGoal, f'{self.get_parameter("regler").value}/follow_joint_trajectory/_action/cancel_goal',
            callback_group=MutuallyExclusiveCallbackGroup())
        self.create_service(SetBool, 'arm/freigeben', self.on_release, callback_group=ReentrantCallbackGroup())
        self.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, 5,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self.on_timer, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0, self.on_start, callback_group=MutuallyExclusiveCallbackGroup())
        self.last_publish = 0.0
        self.publish()
        self.get_logger().info('Wächter bereit: Freigabebefehle an die Motoren nur während arm/freigeben, und kein '
                               'Aussetzer lässt den Arm los.')

    def destroy_node(self):
        self.lauscher.destroy_node()
        super().destroy_node()

    # ---- Zustand und Bahnregler -----------------------------------------------------------------

    def on_timer(self):
        schweigt = self.lauscher.schweigt()
        self.nach_spannung_fragen()
        with self.lock:
            self.w.pruefen()
            self.w.gesehen = dict(self.lauscher.gesehen)
            hoeren, jetzt, ursache = self.w.hoert_zu, (self.w.stufe, self.w.grund), self.w.ursache
            _, voll, hinweis = self.w.akku_lage()
            vorher, self.w.schweigt = self.w.schweigt, schweigt if self.w.stufe == GEREGELT else []
        if self.w.schweigt or self.w.stufe == SENKT:
            self.fahrten_abbrechen()
        if bool(vorher) != bool(self.w.schweigt):
            self.changed.set()
            if self.w.schweigt:
                namen = ', '.join(self.cfg.by_can_id(m).name for m in self.w.schweigt)
                self.get_logger().warning(f'Im Betrieb antwortet nicht mehr: {namen}. Laufende Fahrten brechen ab.')
        if hoeren != self.hoert:
            self.hoert = hoeren
            self.weg.hoeren(hoeren)
        self.stellung_melden()
        if jetzt != self.gemeldet:
            self.gemeldet = jetzt
            self.changed.set()
            self.sagen(*jetzt)
            if jetzt[0] == SENKT and ursache != PERSON:
                threading.Thread(target=self.selbst_ablegen, daemon=True).start()
        if voll != self.akku_gemeldet:
            self.akku_gemeldet = voll
            self.changed.set()
            if hinweis:
                self.get_logger().warning(hinweis)
        if self.w.wartet_auf_regler and not self.w.fenster_offen:
            self.frage_regler()
        if self.changed.is_set() or time.monotonic() - self.last_publish > 1.0:
            self.changed.clear()
            self.publish()

    def nach_spannung_fragen(self):
        """Zweimal in der Sekunde den nächsten Motor. Während einer Freigabe nicht: Da wartet der Treiber selbst auf Antworten."""
        now = time.monotonic()
        if now < self.naechste_frage or self.w.fenster_offen:
            return
        selten = now - self.lauscher.antwort_seit > 10.0 * SCHWEIGEN
        self.naechste_frage, self.fragt = now + (SELTEN if selten else SPANNUNG_ALLE), (self.fragt + 1) % len(self.cfg.joints)
        neu = self.frage_motoren([self.cfg.joints[self.fragt].can_id], p.PARAM_VBUS, SPANNUNG_FRIST)
        with self.lock:
            for m, (_, volt) in neu.items():
                self.w.akku.messung(m, volt)

    def frage_motoren(self, motoren, index, frist):
        """Den Parameter index lesen, ohne lange zu warten: {Motor: (Zeit, Wert)}, auch was noch von der letzten Frage kam."""
        self.sende([p.make_read_param(m, self.cfg.host_id, index) for m in motoren])
        return self.lauscher.warte_auf(motoren, index, frist)

    # ---- Stellung --------------------------------------------------------------------------------

    def stellung_melden(self):
        """Zehnmal in der Sekunde: Sagt der Treiber gerade nicht, wo der Arm steht, sagt es der Wächter (stellung.py)."""
        etwas, zahlen = self.lauscher.treiber_meldet([j.name for j in self.cfg.joints])
        with self.lock:
            stufe, lage = self.w.stufe, dict(self.w.lage)
        for m, (zeit, fb) in (*self.lauscher.gesehen.items(), *lage.items()):
            self.stellung.messung(m, self.cfg.by_can_id(m).joint_position(fb.position), zeit)
        aus, stumm = stufe in (AUS, UNKLAR), bool(self.w.schweigt)
        self.ohne_treiber = 0 if etwas else self.ohne_treiber + 1
        if etwas and (aus or not zahlen):
            self.melder_pruefen()                            # er meldet nur mit aktiver Hardware, was ist
        elif etwas and stumm:
            self.melder_schalten(False)                      # hört er die Motoren nicht, wiederholt er die letzte Stellung
        elif stufe == GEREGELT and not stumm and self.ohne_treiber > 3:
            self.melder_schalten(True)
        if zahlen and not aus and not stumm:
            self.setze_ohne_stellung(None)
            return
        self.stellung_lesen()
        jetzt = self.stellung.jetzt()
        if jetzt is not None:
            msg = JointState(name=[j.name for j in self.cfg.joints], position=[float(q) for q in jetzt[1]])
            msg.header.stamp, msg.header.frame_id = self.lauscher.uhrzeit(time.monotonic() - jetzt[0]), ABSENDER
            self.winkel.publish(msg)
        self.setze_ohne_stellung(self.stellung.schweigt())

    def stellung_lesen(self):
        """Die Motoren nach dem fragen, was noch fehlt. Schweigen alle, wartet er, bis einer wieder auf die Frage nach der Spannung
        antwortet: Ohne Strom bestätigt niemand auf dem Bus, und jeder Rahmen bliebe im Adapter hängen."""
        now = time.monotonic()
        if now - self.lauscher.antwort_seit > SCHWEIGEN:
            return
        if fehlen := self.stellung.fehlen(WINKEL_ALLE):
            for m, (zeit, q) in self.frage_motoren(fehlen, p.PARAM_MECH_POS, WINKEL_FRIST).items():
                self.stellung.messung(m, self.cfg.by_can_id(m).joint_position(q), zeit)
        if not self.stellung.glaubwuerdig and not self.stellung.fehlen() and now >= self.naechste_pruefung:
            self.naechste_pruefung = now + PRUEFEN_ALLE
            alle = [j.can_id for j in self.cfg.joints]
            grenzen = {m: v for m, (_, v) in self.frage_motoren(alle, p.PARAM_LIMIT_TORQUE, WINKEL_FRIST).items()}
            if len(grenzen) == len(alle):
                self.stellung.pruefen(grenzen)

    def setze_ohne_stellung(self, warum):
        if (warum is None) != (self.ohne_stellung is None):
            self.changed.set()
        self.ohne_stellung = warum

    def melder_schalten(self, an):
        """Den Melder des Treibers im Betrieb aus- und wieder einschalten. Der Bahnregler läuft dabei weiter."""
        if time.monotonic() < self.melder_gefragt or self.einzeln.locked() or not self.cm_switch.service_is_ready():
            return
        self.melder_gefragt = time.monotonic() + 0.5
        melder = [self.get_parameter('melder').value]
        self.cm_switch.call_async(SwitchController.Request(
            activate_controllers=melder if an else [], deactivate_controllers=[] if an else melder,
            strictness=SwitchController.Request.BEST_EFFORT, timeout=Duration(sec=2)))

    def melder_pruefen(self):
        """Meldet der Treiber, obwohl seine Hardware nicht aktiv ist? Dann ist es eine alte Stellung oder gar keine Zahl, und sein Melder
        geht aus. Die nächste Freigabe schaltet ihn wieder ein."""
        if time.monotonic() < self.melder_gefragt or self.einzeln.locked():
            return
        self.melder_gefragt = time.monotonic() + 1.0
        if not self.cm_list.service_is_ready():
            return

        def antwort(future):
            result, name = future.result(), self.get_parameter('hardware').value
            zustand = next((c.state.label for c in result.component if c.name == name), None) if result else None
            if zustand not in (None, 'active'):
                self.melder_gefragt = 0.0
                self.melder_schalten(False)
        self.cm_list.call_async(ListHardwareComponents.Request()).add_done_callback(antwort)

    def selbst_ablegen(self):
        """Der Wächter senkt den Arm von sich aus ab. Der Treiber weiß davon nichts und meldete einen Fehler, sobald die Motoren aus sind.
        Deshalb meldet er ihn dabei genauso ab, als hätte eine Person abgeschaltet."""
        with self.einzeln:
            try:
                if self.w.stufe in (SENKT, AUS):
                    gut, text = self.abschalten()
                    (self.get_logger().info if gut else self.get_logger().error)(text)
            except Exception as fehler:                      # noqa: BLE001  das Absenken selbst läuft in der Halteschleife weiter
                if rclpy.ok():                               # sonst wurde nur beendet
                    self.get_logger().error(f'Der Treiber ließ sich beim Ablegen nicht abmelden: {fehler!r}')

    def fahrten_abbrechen(self):
        """Der Bahnregler hält danach die letzte gemeldete Stellung, auch wenn der Bus wieder da ist."""
        if self.fahrten.service_is_ready():
            self.fahrten.call_async(CancelGoal.Request())    # ohne Kennung: alle

    def sagen(self, stufe, grund):
        """Eine neue Stufe für die Person. Je Art eine eigene Zeile, siehe on_release."""
        if stufe == HAELT:
            self.get_logger().error(f'Der Arm hält seine Stellung. {grund} Weiter mit arm/freigeben: true lässt ihn oben, '
                                    'false senkt ihn ab.')
        elif stufe == PAUSE:
            self.get_logger().warning(f'Der Arm hält an und wartet. {grund}')
        elif stufe == SENKT:
            self.get_logger().warning(f'Der Arm senkt sich langsam ab. {grund}')
        elif stufe == AUS and grund:
            self.get_logger().warning(f'Die Motoren sind aus. {grund}')
        elif stufe == GEREGELT:
            self.get_logger().info('Die Sollwerte des Bahnreglers gehen an die Motoren.')

    def on_start(self):
        """Bis klar ist, ob die Motoren noch von vorher halten."""
        if self.w.stufe == UNKLAR and self.einzeln.acquire(blocking=False):
            try:
                self.feststellen()
            finally:
                self.einzeln.release()

    def feststellen(self, alle=True):
        """Halten die Motoren noch von vorher? alle: Es zählt erst, wenn jeder Motor antwortet.

        Zuerst wird nur gelesen. Steht in einem Motor noch die Momentgrenze des Wächters, hatte er seit der letzten
        Freigabe Strom. Dann bekommt er sie noch einmal geschrieben: Nur auf einen Schreibbefehl antwortet er mit seiner
        Betriebsart."""
        with self.mithoeren():
            grenzen = self.lies(p.PARAM_LIMIT_TORQUE)
            if not grenzen or alle and len(grenzen) < len(self.cfg.joints):
                return
            stromlos = ohne_strom(self.cfg.joints, grenzen)      # auch, wer nicht antwortet
            fraglich = {j.can_id: j.limit_torque for j in self.cfg.joints if j.can_id not in stromlos}
            with self.lock:
                self.w.lage.clear()
            for _ in range(3):
                self.sende([f for f in momentgrenzen_rahmen(fraglich, self.cfg.host_id) if f.type == p.TYPE_WRITE_PARAM])
                time.sleep(0.1)
                with self.lock:
                    if fraglich.keys() <= self.w.lage.keys():
                        self.w.uebernehmen()
                        return

    def on_diagnostics(self, msg):
        """Die Temperatur der Motoren, wie sie der Treiber einmal in der Sekunde meldet."""
        for status in msg.status:
            j = next((j for j in self.cfg.joints if status.name == TREIBER + j.name), None)
            werte = {v.key: v.value for v in status.values} if j else {}
            if werte.get('feedback_stale') == '0' and werte.get('feedback_frames', '0') != '0':
                with self.lock:
                    if self.w.stufe == GEREGELT:             # sonst meldet er womöglich nur alte Werte
                        self.w.temperatur[j.can_id] = float(werte['temperature_c'])

    def on_weg(self, msg):
        with self.lock:
            lesbar = self.w.weg.lesen(msg.data, len(self.cfg.joints))
        if not lesbar:
            self.get_logger().warning('arm/freier_weg ist nicht lesbar. Der Arm gilt als nicht frei.')

    def halteschleife(self):
        """Läuft in einem eigenen Thread: was der Wächter selbst an die Motoren schickt, und ob der Arm frei ist."""
        gemeldet, zuletzt = None, 0.0
        while rclpy.ok():
            with self.lock:
                rahmen, warum = self.w.takt(), self.w.nicht_frei()
            if rahmen:
                self.sende(rahmen)
            now = time.monotonic()
            if (warum is None) != gemeldet or now - zuletzt >= FREI_ALLE:
                self.frei.publish(Bool(data=warum is None))
                gemeldet, zuletzt = warum is None, now
            if warum != self.nicht_frei:
                self.nicht_frei = warum
                self.changed.set()
            time.sleep(TAKT)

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
            self.changed.set()

    def publish(self):
        with self.lock:
            z = self.w.zustand()
        z['nicht_frei'], z['ohne_stellung'] = self.nicht_frei, self.ohne_stellung
        z['alter_ms'] = round(max(self.weg.alter_ms, self.weg.alter_zuletzt), 2)   # Alter der Rahmen beim Wächter
        self.status.publish(String(data=json.dumps(z)))
        if z['spannung_v'] is not None:
            self.spannung.publish(Float32(data=z['spannung_v']))
        self.last_publish = time.monotonic()

    # ---- Winkel und Momentgrenzen ----------------------------------------------------------------

    def warte(self, motoren, index, seit, timeout):
        """Antworten dieser Motoren auf den Parameter index, die nach seit kamen. Wartet höchstens timeout s."""
        end = time.monotonic() + timeout
        with self.weg.neu:
            while True:
                found = {m: v for (m, i), (v, t) in self.weg.antworten.items()
                         if i == index and m in motoren and t >= seit}
                left = end - time.monotonic()
                if len(found) == len(motoren) or left <= 0:
                    return found
                self.weg.neu.wait(left)

    @contextmanager
    def mithoeren(self, anmelden_s=0.3):
        """Liest solange die Antworten der Motoren mit; im Betrieb kämen 600 Rückmeldungen in der Sekunde dazu."""
        self.weg.hoeren(True)
        try:
            time.sleep(anmelden_s)                           # bis das Abo beim Bus angemeldet ist
            yield
        finally:
            self.weg.hoeren(False)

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

    def halt_einwand(self):
        """Der Wächter hält den Arm, und eine Person will weitermachen: Halten wirklich noch alle Motoren? Sonst der Grund."""
        time.sleep(0.2)                                      # bis frische Rückmeldungen da sind
        with self.lock:
            z = self.w.zustand()
        if z['ohne_kraft']:
            return f'{", ".join(z["ohne_kraft"])} hält nicht mehr. Erst absenken (arm/freigeben mit false).'
        if z['stumm']:
            return f'{", ".join(z["stumm"])} antwortet nicht. Strom, Kabel und Adapter prüfen. Der Arm hält solange.'
        return None

    def winkel_pruefen(self, haelt=False, ruhe_s=0.5):
        """Sind die Winkel der Motoren glaubwürdig? Gibt (ok, Text) zurück. Vor grenzen_schreiben aufrufen: Steht im
        Motor noch die Grenze der letzten Freigabe, hatte er seitdem Strom und kennt seine Umdrehungen."""
        grenzen, lagen = self.lies(p.PARAM_LIMIT_TORQUE), self.lies(p.PARAM_MECH_POS)
        fehlen = [j.name for j in self.cfg.joints if j.can_id not in grenzen or j.can_id not in lagen]
        stromlos, davor = ohne_strom(self.cfg.joints, grenzen), lagen
        if haelt and stromlos and not fehlen:
            return False, 'Keine Freigabe: Ein Motor war ohne Strom. Erst absenken (arm/freigeben mit false).'
        if stromlos and not fehlen:
            time.sleep(ruhe_s)                               # hängt der Arm still?
            lagen = self.lies(p.PARAM_MECH_POS)
            fehlen = [j.name for j in self.cfg.joints if j.can_id not in lagen]
        if fehlen:
            return False, f'Winkel nicht gelesen von {", ".join(fehlen)}, keine Freigabe'
        lagen, davor = ({j.can_id: j.joint_position(w[j.can_id]) for j in self.cfg.joints} for w in (lagen, davor))
        einwand = winkel_einwand(self.cfg.joints, lagen, stromlos, davor)
        if einwand and haelt:                                # von Hand lässt sich jetzt nichts drehen
            return False, f'Keine Freigabe: Erst absenken (arm/freigeben mit false). {einwand}'
        if einwand:
            return False, f'Keine Freigabe: {einwand}'
        self.get_logger().info('Winkel glaubwürdig, in Grad: ' + ', '.join(
            f'{j.name} {math.degrees(lagen[j.can_id]):.1f}' for j in self.cfg.joints) +
            ('. Die Motoren waren ohne Strom, der Arm hängt frei.' if stromlos else ''))
        return True, ''

    def grenzen_schreiben(self, versuche=3, warten_s=0.3):
        """Jedem Motor seine Momentgrenze schreiben, die Überwachung ausschalten und beides zurücklesen. Gibt (ok, Text)
        zurück."""
        grenzen, aus = {j.can_id: j.limit_torque for j in self.cfg.joints}, {j.can_id: 0 for j in self.cfg.joints}
        gelesen, takte = {}, {}
        for _ in range(versuche):
            offen = {m: grenzen[m] for m in unbestaetigt(grenzen, gelesen)}
            wach = unbestaetigt(aus, takte)
            seit = time.monotonic()
            self.sende(ueberwachung_rahmen(wach, self.cfg.host_id) + momentgrenzen_rahmen(offen, self.cfg.host_id))
            gelesen.update(self.warte(set(offen), p.PARAM_LIMIT_TORQUE, seit, warten_s))
            takte.update(self.warte(set(wach), p.PARAM_CAN_TIMEOUT, seit, warten_s))
            if not unbestaetigt(grenzen, gelesen) and not unbestaetigt(aus, takte):
                with self.lock:
                    self.w.momentgrenzen = dict(gelesen)
                return True, ''
        for was, fehlen in (('Momentgrenze', unbestaetigt(grenzen, gelesen)),
                            ('Ausschalten der Überwachung', unbestaetigt(aus, takte))):
            if fehlen:
                namen = ', '.join(self.cfg.by_can_id(m).name for m in fehlen)
                return False, f'{was} nicht bestätigt von {namen}, keine Freigabe'

    # ---- Freigabe --------------------------------------------------------------------------------

    def akku_einwand(self):
        """Warum der Arm wegen des Akkus nicht freigegeben werden darf, als Text für die Person. None: nichts. Hält der Wächter den
        Arm gerade, darf sie ihn auch bei niedrigem Akku noch zu Ende führen."""
        if not self.w.akku.eingestellt:
            return ('Niemand hat gesagt, ab welcher Spannung sich der Arm ablegen soll. In der Startdatei des Roboters akku_warnung_v und '
                    'akku_ablegen_v setzen, an einem Netzteil beide auf 0.')
        if not self.w.akku.ein:
            return None
        with self.lock:
            volt, *_ = self.w.akku.lage()
        if volt is None:                                     # so kurz nach dem Start fehlen noch Werte
            with self.mithoeren():
                neu = self.lies(p.PARAM_VBUS)
            with self.lock:
                for motor, gemeldet in neu.items():
                    self.w.akku.messung(motor, gemeldet)
        with self.lock:
            volt, stufe, _ = self.w.akku.lage()
        if volt is None:
            return 'Die Motoren melden ihre Spannung nicht, und ohne sie fiele der Arm bei leerem Akku. Strom, Kabel und Adapter prüfen.'
        if stufe == akku.LEER or stufe == akku.NIEDRIG and self.w.stufe in OHNE_KRAFT:
            return f'Der Akku ist zu leer, {akku.volt(volt)} an den Motoren. Erst laden, dann neu freigeben.'
        return None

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

    def hardware_zustand(self):
        """Zustand der Hardware beim controller_manager, None, wenn er nicht antwortet."""
        result = self.rufe(self.cm_list, ListHardwareComponents.Request(), 2.0)
        name = self.get_parameter('hardware').value
        return next((c.state.label for c in result.component if c.name == name), None) if result else None

    def on_release(self, request, response):
        if request.data and not self.einzeln.acquire(blocking=False):
            response.success, response.message = False, 'Es läuft schon eine Freigabe oder ein Absenken.'
        elif request.data:
            try:
                response.success, response.message = self.freigeben()
            finally:
                self.einzeln.release()
        else:
            with self.lock:                                  # sofort, auch wenn gerade noch eine Freigabe läuft
                self.w.senken(*EINE_PERSON)
            with self.einzeln:
                response.success, response.message = self.abschalten()
        self.publish()
        # Je Stufe eine eigene Zeile: rclpy bricht ab, wenn dieselbe Zeile mal als Info und mal als Fehler loggt
        # („Logger severity cannot be changed between calls“), und mit ihm der ganze Wächter.
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().error(response.message)
        return response

    def freigeben(self):
        """Eine Person gibt frei. Gibt (ok, Text) zurück. Hält der Arm gerade, bleibt er dabei oben."""
        if einwand := self.heimnetz_einwand():
            return False, f'Keine Freigabe: {einwand}'
        if self.w.stufe == UNKLAR:
            self.feststellen()
        if self.w.stufe == UNKLAR:
            return False, 'Keine Freigabe: Nicht jeder Motor antwortet. Strom, Kabel und Adapter prüfen.'
        if einwand := self.akku_einwand():
            return False, f'Keine Freigabe: {einwand}'
        with self.lock:
            self.w.aufnehmen()                               # liegt er auf, geht es ab dort weiter
        if self.w.stufe == SENKT:
            return False, 'Keine Freigabe: Der Arm senkt sich gerade ab.'
        if not self.cm.wait_for_service(timeout_sec=2.0):
            return False, 'controller_manager antwortet nicht'
        self.regler_seit = None
        with self.lock:
            self.w.halten('Eine Person gibt neu frei.', PERSON)
            haelt = self.w.stufe == HAELT
        bleibt = 'der Arm hält weiter' if haelt else 'die Motoren bleiben aus'
        if not self.schalte(aus=[self.get_parameter('regler').value, self.get_parameter('melder').value]):
            return False, f'Bahnregler ließ sich nicht abschalten, {bleibt}'
        if haelt and self.hardware_zustand() == 'active' and not self.setze_hardware(False, 5.0):
            return False, f'Die Hardware ließ sich nicht neu starten, {bleibt}'
        with self.lock:
            self.w.momentgrenzen = None                      # gilt erst wieder, wenn sie neu bestätigt sind
        with self.mithoeren():
            if haelt and (einwand := self.halt_einwand()):
                return False, f'Keine Freigabe: {einwand}'
            ok, text = self.winkel_pruefen(haelt)
            if ok:
                ok, text = self.grenzen_schreiben()
        if not ok:
            return False, text
        with self.lock:
            self.w.oeffnen()
        self.publish()
        ok = False
        try:
            ok = self.setze_hardware(True, self.w.fenster_max_s)
        finally:
            with self.lock:
                self.w.schliessen(ok)
                if not ok:
                    self.w.anhalten()                        # nur ein Arm, der nicht hält
        if not ok:
            return False, f'Freigabe gescheitert, {bleibt}'
        if not self.noch_aktiv():
            return False, ('Die Hardware fiel gleich nach dem Aktivieren in einen Fehler. Lehnt der Treiber einen alten '
                           f'Sollwert hinter der Grenze ab, hilft nur ein Neustart der Steuerung. Solange gilt: {bleibt}.')
        if not self.melder_an():
            aus = self.setze_hardware(False, 5.0)
            return False, ('Die Gelenkwinkel werden nicht gemeldet, der joint_state_broadcaster startet nicht. ' +
                           ('Die Hardware ist wieder aus' if aus else 'Die Hardware ließ sich nicht abschalten') +
                           (', der Arm hält weiter.' if haelt else '.'))
        self.stellung.freigegeben()
        return True, 'Hardware freigegeben' + (
            ', der Arm hält weiter. Mit dem Bahnregler geht es ab hier weiter.' if haelt else '')

    def abschalten(self):
        """Den Arm absenken, falls er gehoben ist, dann die Motoren aus. Gibt (ok, Text) zurück."""
        if self.w.stufe == UNKLAR:
            self.feststellen(alle=False)
            with self.lock:
                self.w.senken(*EINE_PERSON)
        treiber = self.cm.wait_for_service(timeout_sec=2.0)  # ohne ihn geht es auch
        if treiber:                                          # der Melder zuerst: Danach wiederholte er nur die alte Stellung
            self.schalte(aus=[self.get_parameter('regler').value, self.get_parameter('melder').value])
            self.setze_hardware(False, 5.0)
        ende = time.monotonic() + ABSENKEN_MAX
        while self.w.stufe == SENKT and not self.w.liegt_auf and time.monotonic() < ende:
            time.sleep(0.05)
        if self.w.liegt_auf:
            with self.lock:
                stumm = ', '.join(self.w.zustand()['stumm'])
            return False, (f'Es ist unklar, ob der Arm hängt: {stumm} antwortet nicht. ' if stumm else
                           'Der Arm liegt auf, statt zu hängen. ') + (
                'Die Motoren bleiben an und bremsen, damit er nicht fällt, wenn die Unterlage verschwindet. Herunternehmen '
                'und hängen lassen, dann gehen sie von selbst aus. Oder neu freigeben.')
        if self.w.stufe not in OHNE_KRAFT:
            return False, {
                SENKT: 'Der Arm senkt sich noch ab, das dauert länger als erwartet. Er bleibt gebremst.',
                HAELT: f'{self.w.grund} Strom, Kabel und Adapter prüfen, dann noch einmal abschalten.',
            }.get(self.w.stufe, 'Kein Motor antwortet, der Arm lässt sich nicht absenken. Hält er noch, dann von selbst. '
                                'Strom, Kabel und Adapter prüfen.')
        with self.mithoeren():
            with self.lock:
                self.w.anhalten()
            ende = time.monotonic() + 2.0 * ANHALTEN
            while self.w.haelt_an and time.monotonic() < ende:
                time.sleep(0.02)
        offen = [j.can_id for j in self.cfg.joints] if self.w.haelt_an else self.w.nicht_bestaetigt
        if offen:
            namen = ', '.join(self.cfg.by_can_id(m).name for m in offen)
            return False, f'{namen} hat nicht bestätigt, dass er aus ist. Strom, Kabel und Adapter prüfen.'
        return True, 'Der Arm ist unten, die Motoren sind aus.' + (
            '' if treiber else ' Der controller_manager antwortet nicht.')


def main():
    netz.nur_dieser_rechner()
    rclpy.init()
    cfg = joints.load()
    w = Waechter(cfg, stufe=UNKLAR)
    lock = threading.Lock()
    weg = Weiterleitung(w, lock)
    dienst = WaechterNode(w, lock, weg, cfg)
    fast = SingleThreadedExecutor()
    fast.add_node(weg)
    slow = MultiThreadedExecutor(num_threads=4)
    slow.add_node(dienst)
    priority = dienst.get_parameter('vorrang').value

    def forward():
        # Unter Last soll die Weiterleitung nicht warten, sonst ruckt der Arm. Echtzeit-Vorrang braucht das Recht dazu
        # (CAP_SYS_NICE oder rtprio in limits.conf).
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(priority))
            weg.get_logger().info(f'Weiterleitung mit Echtzeit-Vorrang {priority}')
        except (OSError, AttributeError) as e:
            weg.get_logger().warning(f'kein Echtzeit-Vorrang für die Weiterleitung: {e}')
        fast.spin()

    def dauerhaft(schleife):
        """Endet ein Faden mit einem Fehler, endet der ganze Wächter. Die Startdatei startet ihn neu, und er hält den Arm
        weiter. Halb weiterzulaufen wäre schlechter: Der Arm ließe sich dann nicht mehr absenken."""
        try:
            schleife()
        except Exception as e:
            if rclpy.ok():                                   # sonst wurde nur beendet
                dienst.get_logger().fatal(f'Der Wächter bricht ab und startet neu, die Motoren halten: {e!r}')
                os._exit(1)

    for schleife in (forward, dienst.halteschleife):
        threading.Thread(target=dauerhaft, args=(schleife,), daemon=True, name=schleife.__name__).start()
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
