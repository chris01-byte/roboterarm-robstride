"""Das USB-Board von RobStride ohne Hardware: USB an einem Pseudo-Terminal, dahinter nachgebildete Motoren. Ohne ROS."""
import os
import select
import threading
import time
import tty
from pathlib import Path

from roboterarm_robstride import usb_board

CAN = 0.00015                           # ein Rahmen auf dem CAN-Bus mit 1 Mbit/s, s


class Board:
    """motoren: alles mit antwort(rahmen), das eine Liste von Rahmen liefert.

    gebremst: Jeder Rahmen braucht so lange wie auf der echten Leitung. link: fester Name für das Pseudo-Terminal.
    """

    def __init__(self, *motoren, gebremst=False, link=None):
        self.motoren, self.gebremst, self.link = motoren, gebremst, link and Path(link)
        self.dazwischen = []                            # Rahmen, die ein anderes Programm dauernd sendet
        self.laeuft = self.kabel = True                 # kabel = False: jemand zieht das USB-Kabel
        self.master = self.slave = self.pfad = None
        self.schreibt = threading.Lock()
        self.rueck = 0.0                                # wann die Leitung zum Rechner wieder frei ist
        self.jetzt = 0.0                                # wann der letzte Rahmen ganz am Bus war, genauer als time.sleep
        self._stecken()
        self.faden = threading.Thread(target=self._laufen, daemon=True)
        self.faden.start()

    def _stecken(self):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.pfad = os.ttyname(self.slave)
        os.write(self.master, b'\x00AT\xff')            # Reste vom Einschalten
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

    def _laufen(self):
        entpacker, hin = usb_board.Unpacker(), 0.0
        while self.laeuft:
            if self.kabel != (self.master is not None):
                self._stecken() if self.kabel else self._ziehen()
                entpacker = usb_board.Unpacker()
            if self.master is None:
                time.sleep(0.01)
            elif select.select([self.master], [], [], 0.02)[0]:
                daten, ab = os.read(self.master, 4096), time.perf_counter()
                for rahmen in entpacker.feed(daten):
                    hin = self._durch(hin, ab)
                    self.jetzt = hin + CAN
                    for motor in self.motoren:
                        self.senden(motor.antwort(rahmen))
            else:
                self.senden(self.dazwischen)

    def _durch(self, frei, ab):
        """Schickt einen Rahmen durch die Leitung, der seit ab wartet. Liefert, wann sie wieder frei ist."""
        frei = max(frei, ab) + usb_board.FRAME_S
        if self.gebremst:
            time.sleep(max(0.0, frei + CAN - time.perf_counter()))
        return frei

    def senden(self, rahmen):
        """Rahmen vom Bus an den Rechner. Ohne Kabel sind sie weg."""
        ab = time.perf_counter()
        for r in rahmen:
            with self.schreibt:
                self.rueck = self._durch(self.rueck, ab)
                if self.master is not None:
                    os.write(self.master, usb_board.pack(r))

    def close(self):
        self.laeuft = False
        self.faden.join(1.0)
        if self.master is not None:
            self._ziehen()
