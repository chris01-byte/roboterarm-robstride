"""Haltetest: Hält ein RobStride-Motor seine Stellung, wenn der Bus wegfällt? Gibt den Motor frei, mit höchstens 1 Nm.

    python3 tools/haltetest

Läuft unter macOS und Linux, ohne ROS. Braucht pyserial, in haltetest.pyz steckt es schon. Anleitung: README.md daneben.
"""
import argparse
import os
import subprocess
import sys
from pathlib import Path

HIER = Path(__file__).resolve().parent
for ordner in (HIER, HIER / '../tischtest', HIER / '../../src/roboterarm_robstride'):
    sys.path.insert(0, str(ordner))

try:
    import serial  # noqa: F401
except ImportError:
    sys.exit('Das Paket pyserial fehlt (Ubuntu: sudo apt install python3-serial). In haltetest.pyz steckt es schon drin.')

import halten as h  # noqa: E402
import motor as m  # noqa: E402
from dialog import Dialog, ablage, zeigen  # noqa: E402
from roboterarm_robstride import anschluss as a  # noqa: E402
from roboterarm_robstride import usb_board  # noqa: E402


def wach_bleiben():
    """Ein Mac schaltet nach ein paar Minuten ohne Eingabe den Bildschirm ab und schläft ein. Dann sieht niemand die Ansagen,
    und auch die Uhr des Tests steht."""
    if sys.platform == 'darwin':
        subprocess.Popen(['caffeinate', '-d', '-i', '-w', str(os.getpid())])


def main(argv=None, dialog=None):
    ap = argparse.ArgumentParser(prog='tools/haltetest', description='Hält ein RobStride-Motor ohne Bus? Höchstens 1 Nm.')
    ap.add_argument('--anschluss', help='zum Beispiel /dev/ttyUSB0; sonst sucht das Programm selbst')
    ap.add_argument('--ordner', type=Path, default=Path.home() / 'haltetest', help='Ziel der Dateien')
    ap.add_argument('--lang', action='store_true', help='10 Minuten ohne Kabel statt einer, danach 10 kurze Aussetzer')
    args = ap.parse_args(argv)
    dialog = dialog or Dialog()
    if args.lang:
        wach_bleiben()
    datei, sichern = ablage(args.ordner, 'haltetest')
    mot = ergebnis = None
    try:
        mot = h.Haltemotor(lambda: a.Anschluss(args.anschluss or a.suche(a.BOARD_CHIPS, 'RobStride-Board'), usb_board.BAUD))
        ergebnis = h.ablauf(mot, dialog, sichern, args.lang)
    except (a.AnschlussFehler, h.Abbruch, OSError) as fehler:
        dialog.sagen(f'\n{fehler}')
    except m.KeineAntwort:
        dialog.sagen('\nDer Motor antwortet nicht mehr. Schalte das Netzteil aus und prüf die Stecker.')
    except (KeyboardInterrupt, EOFError):
        dialog.sagen('\nAbgebrochen. Schalte das Netzteil aus.')
    finally:
        if mot:
            mot.anschluss.schliessen()
    if ergebnis is None:
        if datei.exists():
            dialog.sagen(f'Was bis dahin gemessen war, liegt in {datei}')
        return 1
    gut = zeigen(dialog, 'Haltetest', ergebnis['zeilen'])
    dialog.sagen(f'\nGespeichert: {datei}\nSchick Claude diese Datei. Das Netzteil bleibt aus.')
    return 0 if gut else 1


if __name__ == '__main__':
    sys.exit(main())
