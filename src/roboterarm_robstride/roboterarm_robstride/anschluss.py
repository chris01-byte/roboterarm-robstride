"""Serieller Anschluss über pyserial, unter macOS und Linux, und die Suche nach dem richtigen USB-Adapter."""
import errno
import select
import termios
import time

import serial
from serial.tools import list_ports

# USB-Kennung des Chips im Adapter: (Hersteller, Produkt). None: jedes Produkt dieses Herstellers.
# Das RobStride-Board und der Waveshare-Adapter haben denselben Hersteller, WCH.
BOARD_CHIPS = {(0x1A86, 0x7523)}            # CH340: RobStride-Board
SERVO_CHIPS = {(0x1A86, 0x55D3),            # CH343: Waveshare Bus Servo Adapter (A)
               (0x0403, None), (0x2F5D, None)}      # FTDI: U2D2; ROBOTIS: OpenRB-150


class AnschlussFehler(Exception):
    """Mit einer Meldung, die sagt, was zu tun ist."""


def _grund(geraet, fehler):
    if fehler.errno == errno.EACCES:
        return (f'Kein Zugriff auf {geraet}. Unter Linux für jetzt, bis du das Kabel ziehst:\n'
                f'  sudo chmod a+rw {geraet}\n'
                'Oder dauerhaft, danach einmal ab- und wieder anmelden:\n'
                '  sudo usermod -aG dialout $USER')
    if fehler.errno in (errno.EBUSY, errno.EAGAIN):
        return f'{geraet} ist belegt. Schließ das andere Programm.'
    return f'{geraet} lässt sich nicht öffnen ({fehler}). Steckt das Kabel?'


class Anschluss:
    def __init__(self, geraet, baud, schreibfrist=1.0):
        self.geraet = geraet
        try:
            self.seriell = serial.Serial(geraet, baud, timeout=0, write_timeout=schreibfrist, exclusive=True)
        except OSError as fehler:                           # auch SerialException
            raise AnschlussFehler(_grund(geraet, fehler)) from None
        time.sleep(0.2)                                     # der Adapter kann beim Öffnen neu starten
        try:
            self.leeren()
        except (OSError, termios.error) as fehler:          # gleich wieder abgezogen
            self.schliessen()
            raise self._verloren(fehler) from None

    def _verloren(self, fehler):
        return AnschlussFehler(f'Die Verbindung zu {self.geraet} ist abgerissen ({fehler}). Steckt das USB-Kabel?')

    def senden(self, daten):
        try:
            self.seriell.write(daten)
        except OSError as fehler:
            raise self._verloren(fehler) from None

    def lesen(self, frist):
        """Was bis zum Ablauf der Frist (Sekunden) als Erstes ankommt, sonst b''."""
        try:
            if not select.select([self.seriell.fileno()], [], [], max(frist, 0.0))[0]:
                return b''
            return self.seriell.read(4096)
        except OSError as fehler:
            raise self._verloren(fehler) from None

    def wartet(self):
        """Wie viele Bytes noch nicht am Adapter angekommen sind."""
        try:
            return self.seriell.out_waiting
        except OSError as fehler:
            raise self._verloren(fehler) from None

    def leeren(self):
        self.seriell.reset_input_buffer()
        self.seriell.reset_output_buffer()

    def schliessen(self):
        self.seriell.close()


def gefunden():
    """Alle USB-Seriell-Adapter: [(Gerät, Kennung, Name)]. Jeder nur einmal, auch wenn ihn am Mac zwei Treiber anmelden."""
    adapter = {}
    for a in sorted(list_ports.comports(), key=lambda a: a.device):
        if a.vid is not None:
            adapter.setdefault(a.location or a.device, (a.device, (a.vid, a.pid), a.product or 'USB-Seriell'))
    return list(adapter.values())


def suche(chips, was, liste=None, wahl='--anschluss '):
    """Das eine Gerät mit passendem Chip. Sonst eine Meldung, was steckt."""
    liste = gefunden() if liste is None else liste
    passend = [g for g, (vid, pid), _ in liste if (vid, pid) in chips or (vid, None) in chips]
    if len(passend) == 1:
        return passend[0]
    if not liste:
        raise AnschlussFehler(f'{was} nicht gefunden: Am Rechner steckt kein USB-Seriell-Adapter. '
                              'Steck das USB-Kabel ein.')
    stecken = ', '.join(f'{g} ({name})' for g, _, name in liste)
    grund = f'Mehrere Adapter kommen als {was} in Frage' if passend else f'{was} nicht gefunden'
    raise AnschlussFehler(f'{grund}. Am Rechner steckt: {stecken}.\n'
                          f'Wähl den Anschluss selbst, zum Beispiel mit {wahl}{liste[0][0]}')
