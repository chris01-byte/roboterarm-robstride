"""Nimmt Aufträge an den Arm an, einen nach dem anderen (contracts/auftrag.md). Für den Arm und für die Attrappe gleich.

Die Aktionen laufen in einem eigenen Knoten und eigenen Faden. Die Arbeit macht das Hauptprogramm: Es holt sich den Auftrag
mit naechster(), sagt unterwegs schritt() und am Ende fertig(). So bleibt der Arm auch dann abbrechbar, wenn die Arbeit
gerade rechnet, und ein Absturz der Arbeit beendet das Programm, statt still zu hängen.
"""
import json
import queue
import threading
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from roboterarm_interfaces.action import Abstellen, Haltung, Holen
from roboterarm_interfaces.msg import Ergebnis
from std_msgs.msg import String

from . import ausgang
from .ausgang import ABSTELLEN, HALTUNG, HOLEN, Ausgang

AKTIONEN = {HOLEN: Holen, ABSTELLEN: Abstellen, HALTUNG: Haltung}
THEMA = 'arm/auftrag'
FAHREN_WORT = {ausgang.STEHEN: 'stehen', ausgang.ZURUECK: 'zurueck', ausgang.UEBERALL: 'ueberall'}
WIEDERHOLEN_S = 1.0
SCHWEIGT_S = 60.0               # so lange rechnet das Hauptprogramm nie am Stück. Danach gilt es als hängen geblieben


@dataclass
class Auftrag:
    art: str
    ziel: object                                                # Goal der Aktion
    abbruch: threading.Event = field(default_factory=lambda: Stopp())       # jemand will ihn nicht mehr
    griff: object = None
    ergebnis: Ausgang = None
    ende: threading.Event = field(default_factory=threading.Event)


class Stopp(threading.Event):
    """Das Hauptprogramm fragt danach, so oft es kann. Daran ist auch zu sehen, dass es noch arbeitet."""

    def __init__(self):
        super().__init__()
        self.gefragt = time.monotonic()

    def is_set(self):
        self.gefragt = time.monotonic()
        return super().is_set()


def nachricht(a, zeit=None):
    """Ausgang als Ergebnis-Nachricht."""
    out = Ergebnis(gelungen=a.gelungen, grund=a.grund, text=a.text or ausgang.satz(a.grund), weiter=a.weiter, fahren=a.fahren,
                   in_der_hand=a.in_der_hand, gewicht_kg=float(a.gewicht_kg))
    if a.ort is not None:
        out.ort.header.frame_id = 'base_footprint'
        if zeit is not None:
            out.ort.header.stamp = zeit
        out.ort.point.x, out.ort.point.y, out.ort.point.z = (float(v) for v in a.ort)
    return out


class Annahme:
    def __init__(self, lage, name='arm_auftrag', **node_options):
        """lage() -> (fahren, in_der_hand, gegenstand): wie der Arm gerade steht. Wird aus beiden Fäden gerufen."""
        self.lage, self.warteschlange, self.laeuft, self._schloss = lage, queue.Queue(), None, threading.Lock()
        self._schritt, self._stand, self._zu = ('', ''), None, False
        self.node = Node(name, **node_options)
        gruppe = ReentrantCallbackGroup()
        self._thema = self.node.create_publisher(String, THEMA, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.server = [ActionServer(self.node, typ, f'arm/{art}', execute_callback=self._ausfuehren(art), callback_group=gruppe,
                                    goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=self._abbrechen)
                       for art, typ in AKTIONEN.items()]
        self.node.create_timer(WIEDERHOLEN_S, self.melden, callback_group=gruppe)
        # Je laufendem Auftrag wartet ein Faden, einer nimmt Abbrüche an, die übrigen weisen Aufträge ab.
        self._executor = MultiThreadedExecutor(num_threads=6)
        self._executor.add_node(self.node)
        self._faden = threading.Thread(target=self._drehen, daemon=True)
        self._faden.start()

    def _drehen(self):
        try:
            self._executor.spin()
        except (rclpy.executors.ExternalShutdownException, rclpy.executors.ShutdownException):
            pass

    def schliessen(self):
        self._zu = True                                         # sonst wartete der Faden eines laufenden Auftrags für immer
        self._executor.shutdown(timeout_sec=2.0)
        self._faden.join(timeout=3.0)
        for server in self.server:
            server.destroy()
        self.node.destroy_node()

    # ---- für das Hauptprogramm ---------------------------------------------------------------------------------------

    def naechster(self, warten_s=0.0):
        """Der nächste Auftrag oder None."""
        try:
            return self.warteschlange.get(timeout=warten_s) if warten_s > 0 else self.warteschlange.get_nowait()
        except queue.Empty:
            return None

    def schritt(self, name, text):
        """Was der Arm gerade tut, für den, der den Auftrag gab, und für alle auf arm/auftrag."""
        self._schritt = name, text
        auftrag = self.laeuft
        if auftrag is not None and auftrag.griff is not None:
            auftrag.griff.publish_feedback(AKTIONEN[auftrag.art].Feedback(schritt=name, text=text))
        self.melden()

    def fertig(self, auftrag, ergebnis):
        auftrag.ergebnis = ergebnis
        with self._schloss:
            self.laeuft, self._schritt = None, ('', '')
        auftrag.ende.set()
        self.melden()

    def melden(self):
        """Der Stand auf arm/auftrag, für Programme, die neu gestartet sind oder nur zusehen."""
        fahren, haelt, gegenstand = self.lage()
        auftrag, (schritt, text) = self.laeuft, self._schritt
        self._thema.publish(String(data=json.dumps({
            'schema_version': 1, 'laeuft': auftrag.art if auftrag else None, 'schritt': schritt or None, 'text': text or None,
            'fahren': FAHREN_WORT[fahren], 'in_der_hand': bool(haelt), 'gegenstand': gegenstand or None, 'zeit': time.time(),
        }, ensure_ascii=False)))

    # ---- Aktionen ----------------------------------------------------------------------------------------------------

    def _ausfuehren(self, art):
        def ausfuehren(griff):
            auftrag = Auftrag(art, griff.request, griff=griff)
            with self._schloss:
                frei = self.laeuft is None
                if frei:
                    self.laeuft = auftrag
            if frei:
                self.warteschlange.put(auftrag)
                gemeldet = time.monotonic()
                while not auftrag.ende.wait(0.05):
                    if griff.is_cancel_requested:
                        auftrag.abbruch.set()
                    # Ein Lebenszeichen: Wer wartet, kann so einen langsamen Arm von einem ausgefallenen unterscheiden.
                    jetzt = time.monotonic()
                    if jetzt - gemeldet >= WIEDERHOLEN_S and jetzt - auftrag.abbruch.gefragt < SCHWEIGT_S:
                        gemeldet, (schritt, text) = jetzt, self._schritt
                        griff.publish_feedback(AKTIONEN[art].Feedback(schritt=schritt, text=text))
                    if self._zu or not rclpy.ok():
                        break
                ergebnis = auftrag.ergebnis
            else:
                fahren, haelt, _ = self.lage()
                ergebnis = Ausgang(ausgang.BESETZT, ausgang.STEHEN if self.laeuft else fahren, haelt)
            if ergebnis is None:
                return AKTIONEN[art].Result()
            if ergebnis.grund == ausgang.griffmeldung.ABGEBROCHEN and griff.is_cancel_requested:
                griff.canceled()
            elif ergebnis.gelungen:
                griff.succeed()
            else:
                griff.abort()
            return AKTIONEN[art].Result(ergebnis=nachricht(ergebnis, self.node.get_clock().now().to_msg()))
        return ausfuehren

    @staticmethod
    def _abbrechen(_):
        return CancelResponse.ACCEPT
