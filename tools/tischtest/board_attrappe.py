"""Das RobStride-Board ohne Hardware, für die Prüfungen: USB an einem Pseudo-Terminal, CAN zu nachgebildeten Motoren."""
import os
import select
import threading
import tty

from roboterarm_robstride import usb_board


class Board:
    """motoren: alles mit antwort(rahmen), das eine Liste von Rahmen liefert."""

    def __init__(self, *motoren):
        self.motoren, self.laeuft = motoren, True
        self.dazwischen = []                            # Rahmen, die ein anderes Programm dauernd sendet
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.pfad = os.ttyname(self.slave)
        os.write(self.master, b'\x00AT\xff')            # Reste vom Einschalten
        self.faden = threading.Thread(target=self._laufen, daemon=True)
        self.faden.start()

    def _laufen(self):
        entpacker = usb_board.Unpacker()
        while self.laeuft:
            if select.select([self.master], [], [], 0.02)[0]:
                for rahmen in entpacker.feed(os.read(self.master, 4096)):
                    self._senden(r for motor in self.motoren for r in motor.antwort(rahmen))
            else:
                self._senden(self.dazwischen)

    def _senden(self, rahmen):
        for r in rahmen:
            os.write(self.master, usb_board.pack(r))

    def close(self):
        self.laeuft = False
        self.faden.join(1.0)
        os.close(self.master)
        os.close(self.slave)
