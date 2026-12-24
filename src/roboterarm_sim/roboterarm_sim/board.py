"""Das USB-Board von RobStride ohne Hardware: USB an einem Pseudo-Terminal, dahinter nachgebildete Motoren. Ohne ROS."""
import os
import queue
import select
import threading
import time
import tty
from collections import deque
from pathlib import Path

from roboterarm_robstride import usb_board

CAN = 0.00015                           # ein Rahmen auf dem CAN-Bus mit 1 Mbit/s, s
LAENGE = 17                             # Bytes je Rahmen auf der Leitung zwischen Rechner und Board
BYTE = usb_board.FRAME_S / LAENGE       # s


class Zerleger:
    """So zerlegt das Board, was vom Rechner kommt: ab einem A 17 Bytes. Stimmt der Schluss nicht, sind alle weg."""

    def __init__(self):
        self.puffer = bytearray()

    def byte(self, wert):
        """Ein fertiger Rahmen oder None."""
        if not self.puffer and wert != usb_board.HEAD[0]:
            return None
        self.puffer.append(wert)
        if len(self.puffer) < LAENGE:
            return None
        daten, self.puffer = bytes(self.puffer), bytearray()
        rahmen = usb_board.Unpacker().feed(daten) if daten.endswith(usb_board.TAIL) else []
        return rahmen[0] if rahmen else None


class Board:
    """motoren: alles mit antwort(rahmen), das eine Liste von Rahmen liefert.

    gebremst: Jeder Rahmen braucht so lange wie auf der echten Leitung. link: fester Name für das Pseudo-Terminal.
    halbduplex, nur mit gebremst: wie das echte Board, gemessen am 24.12.2026. Solange es eine Antwort an den Rechner
    weitergibt, geht verloren, was vom Rechner kommt. Aus den Resten zweier Rahmen kann ein falscher werden.
    vorrang: SCHED_FIFO für beide Threads.

    Zwei Threads: _lesen() nimmt an, was der Rechner schickt, und merkt sich, wann es kam. _arbeiten() bringt es in der
    Zeit der echten Leitung zu den Motoren.
    """

    def __init__(self, *motoren, gebremst=False, halbduplex=False, link=None, vorrang=0):
        self.motoren, self.gebremst, self.halbduplex, self.vorrang = motoren, gebremst, halbduplex, vorrang
        self.link = link and Path(link)
        self.zerstoert = self.vermischt = 0             # Rahmen, denen Bytes fehlen, und falsche aus zwei Resten
        self.dazwischen = []                            # Rahmen, die ein anderes Programm dauernd sendet
        self.laeuft = self.kabel = True                 # kabel = False: jemand zieht das USB-Kabel
        self.master = self.slave = self.pfad = None
        self.angekommen = queue.Queue()                 # (wann, Bytes vom Rechner). None statt Bytes: neu gesteckt
        self.schreibt = threading.Lock()
        self.bus = 0.0                                  # wann der CAN-Bus wieder frei ist
        self.rueck = 0.0                                # wann die Leitung zum Rechner wieder frei ist
        self.fenster = deque(maxlen=40)                 # wann das Board zum Rechner sendet: (von, bis)
        self._stecken()
        self.faeden = [threading.Thread(target=f, daemon=True) for f in (self._lesen, self._arbeiten)]
        for faden in self.faeden:
            faden.start()

    def _stecken(self):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.pfad = os.ttyname(self.slave)
        os.write(self.master, b'\x00AT\xff')            # Reste vom Einschalten
        self.angekommen.put((0.0, None))
        if self.link:
            self.link.unlink(missing_ok=True)
            self.link.symlink_to(self.pfad)

    def _ziehen(self):
        with self.schreibt:
            for ende in (self.master, self.slave):
                os.close(ende)
            self.master = None
        if self.link:
            self.link.unlink(missing_ok=True)

    def _mit_vorrang(self):
        if self.vorrang:
            try:
                os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(self.vorrang))
            except (OSError, AttributeError):
                pass                                    # ohne das Recht dazu geht es auch, nur ungenauer

    def _lesen(self):
        self._mit_vorrang()
        while self.laeuft:
            if self.kabel != (self.master is not None):
                self._stecken() if self.kabel else self._ziehen()
            if self.master is None:
                time.sleep(0.01)
            elif select.select([self.master], [], [], 0.02)[0]:
                daten = os.read(self.master, 4096)
                self.angekommen.put((time.perf_counter(), daten))

    def _arbeiten(self):
        self._mit_vorrang()
        zerleger, hin, nr, teile, fehlt = Zerleger(), 0.0, 0, set(), set()
        while self.laeuft:
            try:
                ab, daten = self.angekommen.get(timeout=0.02)
            except queue.Empty:
                self.senden(self.dazwischen)
                continue
            if daten is None:
                zerleger, nr, teile = Zerleger(), 0, set()
                continue
            hin = max(hin, ab)
            for i, wert in enumerate(daten):
                if i % LAENGE == 0:                     # erst urteilen, wenn der ganze Rahmen durch wäre
                    self._warte(hin + min(LAENGE, len(daten) - i) * BYTE)
                hin, nr = hin + BYTE, nr + 1
                if self.halbduplex and any(von < hin <= bis for von, bis in tuple(self.fenster)):
                    if (nr - 1) // LAENGE not in fehlt:
                        fehlt = {(nr - 1) // LAENGE}
                        self.zerstoert += 1
                    continue
                teile.add((nr - 1) // LAENGE)           # aus welchen Rahmen des Rechners die Bytes stammen
                rahmen = zerleger.byte(wert)
                if not zerleger.puffer:
                    teile, zuvor = set(), teile
                    if rahmen is not None:
                        self.vermischt += len(zuvor) > 1
                        self.bus = max(self.bus, hin) + CAN
                        self._warte(self.bus)
                        for antwort in [a for motor in self.motoren for a in motor.antwort(rahmen)]:
                            self.bus += CAN
                            self.senden([antwort], self.bus)

    def _warte(self, bis):
        if self.gebremst:
            time.sleep(max(0.0, bis - time.perf_counter()))

    def senden(self, rahmen, ab=None):
        """Rahmen vom Bus an den Rechner. ab: wann sie am Board ankommen, sonst jetzt. Ohne Kabel sind sie weg."""
        ab = time.perf_counter() if ab is None else ab
        for r in rahmen:
            with self.schreibt:
                von = max(self.rueck, ab)
                self.rueck = von + usb_board.FRAME_S
                self.fenster.append((von, self.rueck))
                self._warte(self.rueck)
                if self.master is not None:
                    os.write(self.master, usb_board.pack(r))

    def close(self):
        self.laeuft = False
        for faden in self.faeden:
            faden.join(1.0)
        if self.master is not None:
            self._ziehen()
