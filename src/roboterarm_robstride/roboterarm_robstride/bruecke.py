"""Brücke zwischen CAN-Rahmen und dem USB-Board von RobStride. Ohne ROS.

Das Board empfängt nichts vom Rechner, solange es eine Antwort an ihn weitergibt (gemessen am 24.12.2026, siehe
docs/motormessung.md). Was in dieser Zeit ankommt, ist weg, oder das Board setzt aus zwei Rahmen einen falschen zusammen.
Deshalb gehen höchstens zwei Rahmen am Stück hinaus, und erst nach beiden Antworten die nächsten. Zwei sind ganz am Board,
bevor die erste Antwort dort sein kann: Dazwischen liegen Frage und Antwort auf dem CAN-Bus.

Was warten muss, veraltet nicht: Ein neuer Sollwert ersetzt den wartenden für denselben Motor, ein Halt löscht ihn. Reißt
die Verbindung ab, ist alles Wartende weg, und die Brücke sucht das Board jede Sekunde neu. Freigeben kann danach wie
immer nur eine Person, dafür sorgt der Wächter.
"""
import statistics
import threading
import time
from collections import deque

from . import protocol as p
from . import usb_board
from .anschluss import AnschlussFehler
from .reader import ALLOWED_TYPES

AM_STUECK = 2           # so viele Rahmen ohne Pause
ANTWORT_FRIST = 0.01    # so lange wartet die Brücke höchstens auf die Antworten, s. Am Board dauert es keine Millisekunde
STUMM_FRIST = 0.002     # und so lange auf einen Motor, der zuletzt schwieg, damit er die anderen nicht aufhält
WARTEN_MAX = 60         # so viele Rahmen dürfen höchstens warten
NEU_SUCHEN = 1.0        # Abstand zwischen zwei Versuchen, das Board zu öffnen, s


class Bruecke:
    """Drei Threads: senden() ruft, wer etwas zu schicken hat. weitergeben() und empfangen() laufen je in einer Schleife.
    Öffnen und Schließen macht nur empfangen()."""

    def __init__(self, oeffnen, melden, nur_lesen=True, uhr=time.monotonic):
        """oeffnen: liefert einen Anschluss oder wirft AnschlussFehler. melden(text, gut): für die Person.
        nur_lesen: Nur Leseanfragen gehen zu den Motoren, egal, wer etwas anderes schickt."""
        self.oeffnen, self.melden, self.nur_lesen, self.uhr = oeffnen, melden, nur_lesen, uhr
        self.naechster_versuch = float('-inf')
        self.letzter_fehler = None
        self.abgelehnt = set()                          # Arten von Nachrichten, die nur_lesen aufgehalten hat
        self.entpacker = usb_board.Unpacker()
        self.neues = threading.Condition()              # schützt alles Folgende
        self.anschluss = None
        self.kaputt = False                             # ein Fehler am Anschluss, empfangen() verbindet neu
        self.einwand = None                             # Text: Solange er da ist, geht nichts zu den Motoren
        self.schlange = []                              # was noch zum Board muss
        self.offen = []                                 # Motoren, deren Antwort noch aussteht
        self.stumm = set()                              # Motoren, die zuletzt nicht antworteten
        self.hinaus = 0.0                               # wann die letzten Rahmen hinausgingen
        self.gesendet = self.empfangen_ = self.verworfen = self.ersetzt = self.ohne_antwort = 0
        self.antwort_ms = deque(maxlen=600)             # Senden bis Antwort, etwa die letzte Sekunde

    # ---- vom Rechner zu den Motoren --------------------------------------------------------------------------------

    def senden(self, rahmen):
        """Nimmt einen Rahmen an. True: Er geht zum Board, sobald es frei ist."""
        if self.nur_lesen and rahmen.type not in ALLOWED_TYPES:
            self.verworfen += 1
            if rahmen.type not in self.abgelehnt:
                self.abgelehnt.add(rahmen.type)
                self.melden(f'Nachricht „{p.TYPE_NAMES.get(rahmen.type, rahmen.type)}“ an Motor {rahmen.destination} '
                            'aufgehalten: Diese Brücke lässt nur Leseanfragen durch.', False)
            return False
        with self.neues:
            if self.anschluss is None or self.kaputt or self.einwand or len(self.schlange) >= WARTEN_MAX:
                self.verworfen += 1
                return False
            if rahmen.type == p.TYPE_STOP:
                self.schlange = [r for r in self.schlange
                                 if r.type != p.TYPE_MOTION or r.destination != rahmen.destination]
            wartend = [i for i, r in enumerate(self.schlange) if r.destination == rahmen.destination]
            if rahmen.type == p.TYPE_MOTION and wartend and self.schlange[wartend[-1]].type == p.TYPE_MOTION:
                self.schlange[wartend[-1]] = rahmen
                self.ersetzt += 1
            else:
                self.schlange.append(rahmen)
            self.neues.notify_all()
        return True

    def weitergeben(self, frist=0.05):
        """Die nächsten Rahmen ans Board, dann warten, bis alle beantwortet sind. False: Es gab nichts zu tun."""
        with self.neues:
            if not self.neues.wait_for(lambda: self.schlange, frist):
                return False
            jetzt, self.schlange = self.schlange[:AM_STUECK], self.schlange[AM_STUECK:]
            try:
                self.anschluss.senden(b''.join(usb_board.pack(r) for r in jetzt))
            except AnschlussFehler as fehler:
                self._abgerissen(fehler)
                return True
            self.hinaus, self.offen = self.uhr(), [r.destination for r in jetzt]
            self.gesendet += len(jetzt)
            while self.offen and (bleibt := self._bleibt()) > 0:
                self.neues.wait(bleibt)
            self.ohne_antwort += len(self.offen)
            self.stumm.update(self.offen)
            self.offen = []
        return True

    def _bleibt(self):
        """Wie lange auf die offenen Antworten noch zu warten ist, s."""
        frist = STUMM_FRIST if self.stumm.issuperset(self.offen) else ANTWORT_FRIST
        return self.hinaus + frist - self.uhr()

    def sperren(self, einwand):
        """einwand: Text, warum nichts zu den Motoren darf. None: Es geht wieder."""
        with self.neues:
            self.einwand = einwand
            if einwand:
                self.schlange = []

    # ---- von den Motoren zum Rechner -------------------------------------------------------------------------------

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
            with self.neues:
                self._abgerissen(fehler)
            return []
        rahmen = self.entpacker.feed(daten)
        if rahmen:
            with self.neues:
                self.empfangen_ += len(rahmen)
                for r in rahmen:
                    self.stumm.discard(r.area & 0xFF)
                    if r.area & 0xFF in self.offen:
                        self.offen.remove(r.area & 0xFF)
                        self.antwort_ms.append(1000.0 * (self.uhr() - self.hinaus))
                self.neues.notify_all()
        return rahmen

    def _abgerissen(self, fehler):
        self.kaputt, self.letzter_fehler = True, str(fehler)
        self.schlange, self.offen = [], []
        self.neues.notify_all()

    def _neu_verbinden(self):
        if self.anschluss is not None:
            self.melden(f'{self.letzter_fehler} Ich suche das Board weiter.', False)
            with self.neues:                            # niemand schreibt gerade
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
        with self.neues:
            self.entpacker, self.kaputt, self.letzter_fehler = usb_board.Unpacker(), False, None
            self.antwort_ms.clear()
            self.anschluss = neu
        self.melden(f'Board verbunden: {neu.geraet}', True)

    def zustand(self):
        with self.neues:
            zeiten = list(self.antwort_ms)
            return {'verbunden': self.anschluss is not None and not self.kaputt, 'nur_lesen': self.nur_lesen,
                    'einwand': self.einwand, 'gesendet': self.gesendet, 'empfangen': self.empfangen_,
                    'verworfen': self.verworfen, 'ersetzt': self.ersetzt, 'ohne_antwort': self.ohne_antwort,
                    'antwort_ms': {'median': round(statistics.median(zeiten), 2), 'max': round(max(zeiten), 2)}
                    if zeiten else None}
