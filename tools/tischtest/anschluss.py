"""Serieller Anschluss unter Linux, ohne Zusatzpakete, und die Suche nach dem richtigen USB-Adapter."""
import errno
import fcntl
import os
import select
import termios
import time
from pathlib import Path

# USB-Hersteller des Chips im Adapter
BOARD_CHIPS = {'1a86'}                      # CH340: RobStride-Board
SERVO_CHIPS = {'0403', '2f5d'}              # FTDI: U2D2; ROBOTIS: OpenRB-150


class AnschlussFehler(Exception):
    """Mit einer Meldung, die sagt, was zu tun ist."""


class Anschluss:
    def __init__(self, geraet, baud):
        self.geraet = geraet
        speed = getattr(termios, f'B{baud}', None)
        if speed is None:
            raise AnschlussFehler(f'Dieses System kennt {baud} Baud nicht. Das Programm läuft unter Linux.')
        try:
            self.fd = os.open(geraet, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except PermissionError:
            raise AnschlussFehler(
                f'Kein Zugriff auf {geraet}. Für jetzt, bis du das Kabel ziehst:\n'
                f'  sudo chmod a+rw {geraet}\n'
                'Oder dauerhaft, danach einmal ab- und wieder anmelden:\n'
                '  sudo usermod -aG dialout $USER') from None
        except OSError as fehler:
            raise AnschlussFehler(f'{geraet} ist belegt. Schließ das andere Programm.' if fehler.errno == errno.EBUSY else
                                  f'{geraet} lässt sich nicht öffnen: {fehler.strerror}. Steckt das Kabel?') from None
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)          # kein zweites Programm zur selben Zeit
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            mode = termios.tcgetattr(self.fd)
            mode[0] = mode[1] = mode[3] = 0                 # roh: nichts umwandeln, kein Echo
            mode[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            mode[4] = mode[5] = speed
            mode[6][termios.VMIN] = mode[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, mode)
        except (OSError, termios.error) as fehler:
            os.close(self.fd)
            belegt = fehler.args[0] in (errno.EAGAIN, errno.EBUSY)
            raise AnschlussFehler(f'{geraet} ist belegt. Schließ das andere Programm.' if belegt else
                                  f'{geraet} lässt sich nicht einstellen: {fehler}') from None
        time.sleep(0.2)                                     # der Adapter kann beim Öffnen neu starten
        self.leeren()

    def _verloren(self, fehler):
        return AnschlussFehler(f'Die Verbindung zu {self.geraet} ist abgerissen ({fehler}). Steckt das USB-Kabel?')

    def senden(self, daten):
        try:
            while daten:
                select.select([], [self.fd], [], 1.0)
                daten = daten[os.write(self.fd, daten):]
        except OSError as fehler:
            raise self._verloren(fehler.strerror) from None

    def lesen(self, frist):
        """Was bis zum Ablauf der Frist (Sekunden) als Erstes ankommt, sonst b''."""
        try:
            if not select.select([self.fd], [], [], max(frist, 0.0))[0]:
                return b''
            daten = os.read(self.fd, 4096)
        except OSError as fehler:
            raise self._verloren(fehler.strerror) from None
        if not daten:
            raise self._verloren('kein Gerät mehr')
        return daten

    def leeren(self):
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def schliessen(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


def gefunden(wurzel='/sys/class/tty'):
    """Alle USB-Seriell-Adapter: [(Gerät, Hersteller, Name)]."""
    liste = []
    for eintrag in sorted(Path(wurzel).glob('tty[UA][SC][BM]*')):
        knoten = (eintrag / 'device').resolve()
        for ordner in (knoten, *knoten.parents):
            if (ordner / 'idVendor').is_file():
                name = ordner / 'product'
                liste.append((f'/dev/{eintrag.name}', (ordner / 'idVendor').read_text().strip().lower(),
                              name.read_text().strip() if name.is_file() else 'USB-Seriell'))
                break
    return liste


def suche(chips, was, liste=None):
    """Das eine Gerät mit passendem Chip. Sonst eine Meldung, was steckt."""
    liste = gefunden() if liste is None else liste
    passend = [g for g, chip, _ in liste if chip in chips]
    if len(passend) == 1:
        return passend[0]
    if not liste:
        raise AnschlussFehler(f'{was} nicht gefunden: Am PC steckt kein USB-Seriell-Adapter. '
                              'Steck das USB-Kabel ein und starte neu.')
    stecken = ', '.join(f'{g} ({name})' for g, _, name in liste)
    grund = f'Mehrere Adapter kommen als {was} in Frage' if passend else f'{was} nicht gefunden'
    raise AnschlussFehler(f'{grund}. Am PC steckt: {stecken}.\n'
                          f'Wähl den Anschluss selbst, zum Beispiel mit --anschluss {liste[0][0]}')
