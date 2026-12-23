"""Brücke zwischen CAN-Rahmen und dem USB-Board von RobStride. Ohne ROS.

Ein Rahmen geht sofort auf die Leitung oder gar nicht. Nichts wird aufgehoben: Ein Sollwert, der erst nach einer Pause
ankommt, zeigt auf eine Stellung von früher. Reißt die Verbindung ab, sucht die Brücke das Board jede Sekunde neu.
Freigeben kann danach wie immer nur eine Person, dafür sorgt der Wächter.
"""
import statistics
import threading
import time
from collections import deque

from . import protocol as p
from . import usb_board
from .anschluss import AnschlussFehler
from .reader import ALLOWED_TYPES

STAU = 512              # Bytes, die noch auf das Board warten dürfen, gut 5 ms. Mehr heißt: Es kommt nicht nach.
NEU_SUCHEN = 1.0        # Abstand zwischen zwei Versuchen, das Board zu öffnen, s


class Bruecke:
    """senden() und empfangen() laufen in zwei Threads. Öffnen und Schließen macht nur empfangen()."""

    def __init__(self, oeffnen, melden, nur_lesen=True, uhr=time.monotonic):
        """oeffnen: liefert einen Anschluss oder wirft AnschlussFehler. melden(text, gut): für die Person.
        nur_lesen: Nur Leseanfragen gehen zu den Motoren, egal, wer etwas anderes schickt."""
        self.oeffnen, self.melden, self.nur_lesen, self.uhr = oeffnen, melden, nur_lesen, uhr
        self.anschluss, self.entpacker = None, usb_board.Unpacker()
        self.sperre = threading.Lock()                  # damit der Anschluss nicht mitten im Schreiben verschwindet
        self.kaputt = False                             # ein Fehler am Anschluss, empfangen() verbindet neu
        self.einwand = None                             # Text: Solange er da ist, geht nichts zu den Motoren
        self.naechster_versuch = float('-inf')
        self.letzter_fehler = None
        self.abgelehnt = set()                          # Arten von Nachrichten, die nur_lesen aufgehalten hat
        self.gesendet = self.empfangen_ = self.verworfen = self.unbeantwortet = 0
        self.unterwegs = {}                             # Motor: wann sein letzter Sollwert auf die Leitung ging
        self.antwort_ms = deque(maxlen=600)             # Sollwert bis Rückmeldung, etwa die letzte Sekunde

    def senden(self, rahmen):
        """True, wenn der Rahmen auf die Leitung ging."""
        if self.nur_lesen and rahmen.type not in ALLOWED_TYPES:
            self.verworfen += 1
            if rahmen.type not in self.abgelehnt:
                self.abgelehnt.add(rahmen.type)
                self.melden(f'Nachricht „{p.TYPE_NAMES.get(rahmen.type, rahmen.type)}“ an Motor {rahmen.destination} '
                            'aufgehalten: Diese Brücke lässt nur Leseanfragen durch.', False)
            return False
        sollwert = rahmen.type == p.TYPE_MOTION
        with self.sperre:
            if self.anschluss is not None and not self.kaputt and not self.einwand:
                try:
                    if not sollwert or self.anschluss.wartet() <= STAU:
                        self.anschluss.senden(usb_board.pack(rahmen))
                        self.gesendet += 1
                        if sollwert:
                            self.unbeantwortet += rahmen.destination in self.unterwegs
                            self.unterwegs[rahmen.destination] = self.uhr()
                        return True
                except AnschlussFehler as fehler:
                    self.kaputt, self.letzter_fehler = True, str(fehler)
        self.verworfen += 1
        return False

    def empfangen(self, frist=0.05):
        """Die Rahmen, die in dieser Zeit vom Bus kamen."""
        if self.anschluss is None or self.kaputt:
            self._neu_verbinden()
            if self.anschluss is None:
                time.sleep(frist)
                return []
        try:
            daten = self.anschluss.lesen(frist)
        except AnschlussFehler as fehler:
            self.kaputt, self.letzter_fehler = True, str(fehler)
            return []
        rahmen = self.entpacker.feed(daten)
        self.empfangen_ += len(rahmen)
        for r in rahmen:
            if r.type == p.TYPE_FEEDBACK and (seit := self.unterwegs.pop(r.area & 0xFF, None)) is not None:
                self.antwort_ms.append(1000.0 * (self.uhr() - seit))
        return rahmen

    def _neu_verbinden(self):
        if self.anschluss is not None:
            self.melden(f'{self.letzter_fehler} Ich suche das Board weiter.', False)
            with self.sperre:
                alt, self.anschluss = self.anschluss, None
            alt.schliessen()
        if self.uhr() < self.naechster_versuch:
            return
        self.naechster_versuch = self.uhr() + NEU_SUCHEN
        try:
            neu = self.oeffnen()
        except AnschlussFehler as fehler:
            if str(fehler) != self.letzter_fehler:      # dieselbe Meldung nicht jede Sekunde
                self.melden(str(fehler), False)
            self.letzter_fehler = str(fehler)
            return
        self.entpacker, self.kaputt, self.letzter_fehler = usb_board.Unpacker(), False, None
        self.unterwegs.clear()
        self.antwort_ms.clear()
        self.anschluss = neu
        self.melden(f'Board verbunden: {neu.geraet}', True)

    def zustand(self):
        zeiten = list(self.antwort_ms)
        return {'verbunden': self.anschluss is not None and not self.kaputt, 'nur_lesen': self.nur_lesen,
                'einwand': self.einwand, 'gesendet': self.gesendet, 'empfangen': self.empfangen_,
                'verworfen': self.verworfen, 'unbeantwortet': self.unbeantwortet,
                'antwort_ms': {'median': round(statistics.median(zeiten), 2), 'max': round(max(zeiten), 2)}
                if zeiten else None}
