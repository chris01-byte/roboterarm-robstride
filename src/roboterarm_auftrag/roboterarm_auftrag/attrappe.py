"""Attrappe des Arms: nimmt dieselben Aufträge an, die Gelenke fahren mit (contracts/auftrag.md). Ohne MoveIt, Kamera und Motoren.

    ros2 run roboterarm_auftrag attrappe --ros-args -r __ns:=/arm_rechts -p tempo:=10.0

Für viele schnelle Läufe des Roboterprogramms. Sie sieht nichts und prüft nichts: Ohne weitere Ansage gelingt jeder Auftrag.
Fehler sagt man ihr an, jeder gilt für einen Auftrag:

    -p ausgaenge:="['zugestellt', 'leer']"                      für die ersten Aufträge, „“ heißt: gelingt
    ros2 topic pub --once /arm_rechts/sim/ausgang std_msgs/msg/String "{data: verloren}"    für den nächsten

Parameter: tempo (so viel schneller als der wirkliche Arm), freigegeben (false: erst nach arm/freigeben), haelt (Name eines
Gegenstands, den sie schon beim Start in der Fahrhaltung trägt).
"""
import math
import threading

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from roboterarm_planning import aufrecht, gewicht, griffablauf, griffmeldung
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool

from . import ausgang
from .annahme import Annahme
from .ausgang import ABSTELLEN, HOLEN, STEHEN, UEBERALL, ZURUECK, Ausgang

JOINTS = [f'arm_j{i}' for i in range(1, 7)]
FORMEN = 'dose', 'becher', 'schachtel'
TAKT_S = 0.02
KG, ZU_VIEL_KG = 0.40, 1.30
HANDLUNG_S = 2.0                # so lange dauert ein Schließen der Finger
BLICK_S = 40.0                  # und ein Blick: Zwei stehen hier für die drei bis vier des wirklichen Arms, mit allem Rechnen dazwischen
# Ein gerechneter Griff an einem Tisch von 0,75 m und ein Abstellen aus 42 cm vor der Kante (29.12.2026), Grad
KAMERA_VORN = (0, 0, 0, 50, 90, 0)
BLICKE = (-104, 89, 42, 71, 196, -109), (-91, 79, 92, 113, 166, -36)
VORGRIFF, IM_GRIFF, ANGEHOBEN = (-99, 51, 115, 111, 135, 5), (-72, 42, 89, 99, 132, -7), (-69, 41, 76, 108, 134, -22)
UEBER_DEM_PLATZ, STEHT, ZURUECKGEZOGEN = (-5.4, 41.2, -0.1, 75.2, 89.9, -26.4), (-5.4, 37.7, -0.1, 64.0, 89.9, -11.7), (-5.3, 18.8, -0.2, 99.9, 89.9, -28.7)
AM_TISCH = tuple(np.degrees(griffablauf.TRAGEN_AM_TISCH))
# Von „Tragen am Tisch“ in die Fahrhaltung, der Gegenstand bleibt senkrecht (aufrecht.Wegsuche)
IN_FAHRHALTUNG = (
    (-51.6, 82.6, 126.1, 102.0, 162.9, 33.0), (-48.2, 77.2, 118.1, 96.9, 162.2, 25.4), (-44.8, 71.8, 110.2, 91.9, 160.0, 18.5),
    (-41.5, 66.3, 102.2, 86.8, 156.5, 12.5), (-38.1, 60.9, 94.3, 81.8, 151.6, 7.7), (-34.7, 55.5, 86.4, 76.7, 145.6, 4.5),
    (-31.3, 50.1, 78.4, 71.7, 138.8, 3.2), (-27.9, 44.7, 70.5, 66.6, 131.6, 3.8), (-24.5, 39.3, 62.6, 61.6, 124.4, 6.4),
    (-21.2, 33.8, 54.6, 56.5, 117.5, 10.9), (-17.8, 28.4, 46.7, 51.5, 111.2, 17.0), (-14.4, 23.0, 38.7, 46.4, 105.6, 24.4),
    (-11.0, 17.6, 30.8, 41.4, 100.6, 32.9), (-7.6, 12.2, 22.9, 36.4, 96.4, 42.2), (-4.2, 6.8, 14.9, 31.3, 92.8, 52.1),
    (-0.8, 1.4, 7.0, 26.3, 90.4, 62.4), tuple(np.degrees(aufrecht.fahrhaltung())))
FAHREN, RUHE = IN_FAHRHALTUNG[-1], (0.0,) * 6
NAHE = math.radians(1.0)


class Abgebrochen(Exception):
    """Der Auftrag ist zurückgenommen, der Arm steht."""


def dicht(von, punkte):
    """Haltungen in rad von einer zur nächsten, höchstens 1 Grad auseinander. punkte in Grad."""
    out = [np.asarray(von, float)[None]]
    for ziel in np.radians(np.asarray(punkte, float)):
        a = out[-1][-1]
        n = max(1, int(math.ceil(np.degrees(np.abs(ziel - a)).max())))
        out.append(a + np.linspace(0.0, 1.0, n + 1)[1:, None] * (ziel - a))
    return np.vstack(out)


class Attrappe:
    def __init__(self, **node_options):
        self.node = Node('arm_attrappe', **node_options)
        self.tempo = float(self.node.declare_parameter('tempo', 1.0).value)
        self.blick_s = float(self.node.declare_parameter('blick_s', BLICK_S).value)
        self.freigegeben = bool(self.node.declare_parameter('freigegeben', True).value)
        haelt = str(self.node.declare_parameter('haelt', '').value)
        self.ausgaenge = [str(a) for a in self.node.declare_parameter('ausgaenge', ['']).value]
        for unbekannt in {a for a in self.ausgaenge if a} - set(ausgang.FOLGT):
            raise ValueError(f'ausgaenge: {unbekannt!r} gibt es nicht')
        if not self.tempo > 0.0:
            raise ValueError('tempo muss größer als null sein')
        self.q, self.haelt, self.gegenstand = np.radians(FAHREN if haelt else RUHE), bool(haelt), haelt
        self.am_tisch = False                                   # hält sie so, dass der Roboter gerade wegfahren darf?
        self.gelenke = self.node.create_publisher(JointState, 'joint_states', 10)
        self.griffmeldung = griffmeldung.Griffmeldung(self.node)
        self.node.create_subscription(String, 'sim/ausgang', self._ansage, 10)
        self.node.create_service(SetBool, 'arm/freigeben', self._freigeben)
        self._schloss = threading.Lock()
        self._gesendet = -math.inf
        self.annahme = Annahme(self.lage, **node_options)

    # ---- Zustand -----------------------------------------------------------------------------------------------------

    def lage(self):
        """(fahren, in_der_hand, gegenstand)"""
        with self._schloss:
            ziel = np.radians(FAHREN if self.haelt else RUHE)
            fahren = UEBERALL if np.abs(self.q - ziel).max() < NAHE else ZURUECK if self.haelt and self.am_tisch else STEHEN
            return fahren, self.haelt, self.gegenstand

    def _halten(self, haelt, gegenstand='', am_tisch=False):
        with self._schloss:
            self.haelt, self.gegenstand, self.am_tisch = haelt, gegenstand, am_tisch

    def _ansage(self, msg):
        if msg.data and msg.data not in ausgang.FOLGT:
            self.node.get_logger().warning(f'sim/ausgang: {msg.data!r} gibt es nicht')
        else:
            self.ausgaenge.insert(0, msg.data)

    def _freigeben(self, anfrage, antwort):
        self.freigegeben = anfrage.data
        antwort.success, antwort.message = True, 'Attrappe: freigegeben' if anfrage.data else 'Attrappe: gesperrt'
        return antwort

    # ---- Bewegung ----------------------------------------------------------------------------------------------------

    def jetzt(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def drehen(self, sekunden=0.0):
        """Winkel melden und zuhören."""
        jetzt = self.jetzt()
        if not 0.0 <= jetzt - self._gesendet < TAKT_S:
            self._gesendet = jetzt
            msg = JointState(name=JOINTS, position=[float(v) for v in self.q])
            msg.header.stamp = self.node.get_clock().now().to_msg()
            self.gelenke.publish(msg)
        rclpy.spin_once(self.node, timeout_sec=sekunden)

    def warten(self, sekunden, abbruch):
        ende = self.jetzt() + sekunden / self.tempo
        while self.jetzt() < ende:
            self.drehen(0.002)
            if abbruch.is_set():
                raise Abgebrochen

    def fahren(self, punkte, abbruch):
        """Durch diese Haltungen (Grad), so schnell wie der wirkliche Arm mal tempo. Bei einem Abbruch bleibt sie stehen, wo sie ist."""
        weg = dicht(self.q, punkte)
        if len(weg) < 2:
            return
        zeiten, beginn = aufrecht.fahrplan(weg)[0] / self.tempo, self.jetzt()
        while True:
            t = min(self.jetzt() - beginn, zeiten[-1])
            with self._schloss:
                self.q = np.array([np.interp(t, zeiten, spalte) for spalte in weg.T])
            if t >= zeiten[-1]:
                return
            self.drehen(0.002)
            if abbruch.is_set():
                raise Abgebrochen

    # ---- Aufträge ----------------------------------------------------------------------------------------------------

    def ausfuehren(self, auftrag):
        ansage = self.ausgaenge.pop(0) if self.ausgaenge else ''
        if not self.freigegeben:
            return self._ausgang(ausgang.NICHT_FREIGEGEBEN)
        try:
            grund = {HOLEN: self._holen, ABSTELLEN: self._abstellen}.get(auftrag.art, self._haltung)(auftrag, ansage)
        except Abgebrochen:
            if auftrag.art == HOLEN:
                self.griffmeldung.melden(griffmeldung.ABGEBROCHEN, auftrag.ziel.gegenstand or None)
            grund = griffmeldung.ABGEBROCHEN
        return grund if isinstance(grund, Ausgang) else self._ausgang(grund)

    def _ausgang(self, grund, **dazu):
        fahren, haelt, gegenstand = self.lage()
        dazu.setdefault('text', ausgang.satz(grund, gegenstand))
        return Ausgang(grund, fahren, haelt, **dazu)

    def _holen(self, auftrag, ansage):
        ziel, stopp, schritt = auftrag.ziel, auftrag.abbruch, self.annahme.schritt
        if self.haelt:
            return ausgang.HAND_VOLL
        if ziel.form not in FORMEN:
            return ausgang.UNGUELTIG
        if ansage in (ausgang.KEINE_FLAECHE, ausgang.UNGUELTIG, ausgang.NICHT_FREIGEGEBEN):
            return ansage
        name, last = ziel.gegenstand, None

        def melden(ergebnis, ort=None):
            self.griffmeldung.melden(ergebnis, name or None, last, ort)
            return self._ausgang(ergebnis, text=ausgang.satz(ergebnis, name, last), gewicht_kg=last.kg if last else 0.0, ort=ort)
        schritt('umsehen', 'Der Arm sieht sich um.')
        self.fahren([KAMERA_VORN, BLICKE[0]], stopp)
        self.warten(self.blick_s, stopp)
        self.fahren(BLICKE[1:], stopp)
        self.warten(self.blick_s, stopp)
        if ansage in (griffmeldung.NICHT_GEFUNDEN, griffmeldung.NICHT_ERREICHBAR, griffmeldung.ZUGESTELLT, ausgang.KEIN_WEG):
            self._in_ruhe(stopp)
            ort = (ziel.ort.point.x, ziel.ort.point.y, ziel.ort.point.z)
            return melden(ansage, None if ansage == griffmeldung.NICHT_GEFUNDEN else ort) if ansage in griffmeldung.ERGEBNISSE else ansage
        schritt('hinfahren', 'Der Arm fährt zum Gegenstand.')
        self.fahren([VORGRIFF], stopp)
        schritt('greifen', 'Der Arm greift zu.')
        self.fahren([IM_GRIFF], stopp)
        self.warten(HANDLUNG_S, stopp)
        if ansage == griffmeldung.LEER:
            self.fahren([VORGRIFF], stopp)
            self._in_ruhe(stopp)
            return melden(griffmeldung.LEER)
        self._halten(True, name)
        schritt('wiegen', 'Der Arm hebt den Gegenstand ein Stück an und wiegt ihn.')
        self.fahren([ANGEHOBEN], stopp)
        self.warten(HANDLUNG_S, stopp)
        zu_schwer = ansage == griffmeldung.ZU_SCHWER
        last = gewicht.Gewicht(ZU_VIEL_KG if zu_schwer else KG, False, 0.85, zu_schwer)
        if zu_schwer:
            self.fahren([IM_GRIFF], stopp)
            self.warten(HANDLUNG_S, stopp)
            self._halten(False)
            self.fahren([VORGRIFF], stopp)
            self._in_ruhe(stopp)
            return melden(griffmeldung.ZU_SCHWER)
        if ansage in (griffmeldung.VERLOREN, ausgang.STOERUNG):
            return self._panne(ansage, melden)
        schritt('tragen', 'Der Arm nimmt den Gegenstand mit.')
        self.fahren([AM_TISCH], stopp)
        self._halten(True, name, am_tisch=True)
        return melden(griffmeldung.GEGRIFFEN)

    def _panne(self, grund, melden=None):
        """Der Arm bleibt stehen, wo er ist. Nach einer Störung muss ihn eine Person neu freigeben."""
        if grund == ausgang.STOERUNG:
            self.freigegeben = False
            return grund
        self._halten(False)
        return melden(grund) if melden else grund

    def _abstellen(self, auftrag, ansage):
        stopp, schritt, name = auftrag.abbruch, self.annahme.schritt, self.gegenstand
        if not self.haelt:
            return ausgang.HAND_LEER
        if ansage in (ausgang.KEINE_FLAECHE, ausgang.UNGUELTIG):
            return ansage
        schritt('umsehen', 'Der Arm sucht einen freien Platz.')
        for seite in (-20.0, 20.0):
            self.fahren([(seite, 20.0, 0.0, 85.0, 90.0, -15.0)], stopp)
            self.warten(self.blick_s, stopp)
        if ansage in (ausgang.KEIN_PLATZ, griffmeldung.NICHT_ERREICHBAR, ausgang.KEIN_WEG):
            self.fahren([FAHREN], stopp)
            return ansage
        schritt('hinfahren', 'Der Arm fährt über den Platz.')
        self.fahren([UEBER_DEM_PLATZ], stopp)
        if ansage in (griffmeldung.VERLOREN, ausgang.STOERUNG):
            return self._panne(ansage)
        schritt('absetzen', 'Der Arm stellt den Gegenstand ab.')
        self.fahren([STEHT], stopp)
        self.warten(HANDLUNG_S, stopp)
        self._halten(False)
        self.fahren([ZURUECKGEZOGEN], stopp)
        self._in_ruhe(stopp)
        return self._ausgang(ausgang.ABGESTELLT, text=ausgang.satz(ausgang.ABGESTELLT, name))

    def _haltung(self, auftrag, ansage):
        stopp = auftrag.abbruch
        if auftrag.ziel.haltung not in ('', auftrag.ziel.FAHREN):
            return ausgang.UNGUELTIG
        if ansage in (ausgang.ZU_NAH, ausgang.KEIN_WEG, ausgang.KEINE_FLAECHE):
            return ansage
        if ansage == ausgang.STOERUNG:
            return self._panne(ansage)
        self.annahme.schritt('haltung', 'Der Arm macht sich bereit zum Fahren.')
        if not self.haelt:
            self._in_ruhe(stopp)
        elif np.abs(self.q - np.radians(AM_TISCH)).max() < NAHE:
            self.fahren(IN_FAHRHALTUNG, stopp)
        else:
            self.fahren([FAHREN], stopp)
        return ausgang.EINGENOMMEN

    def _in_ruhe(self, stopp):
        self.fahren([RUHE] if np.abs(self.q).max() < np.radians(55.0) else [KAMERA_VORN, RUHE], stopp)

    def laufen(self):
        while rclpy.ok():
            auftrag = self.annahme.naechster()
            if auftrag is None:
                self.drehen(0.005)
            else:
                self.annahme.fertig(auftrag, self.ausfuehren(auftrag))


def main(args=None):
    rclpy.init(args=args)
    attrappe = None
    try:
        attrappe = Attrappe()
        attrappe.laufen()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if attrappe is not None:
            attrappe.annahme.schliessen()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
